/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * test_cubo.c - Unit tests and discrete-round link simulator for libcubo
 */

#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

#include "cubo_core.h"

static double sim_cbrt(double v)
{
	double x = v > 1.0 ? v / 3.0 : 1.0;
	int i;

	if (v <= 0.0)
		return 0.0;
	for (i = 0; i < 20; i++)
		x = (2.0 * x + v / (x * x)) / 3.0;
	return x;
}

_Static_assert(sizeof(struct cubo_minmax) == 24,
	       "cubo_minmax size unexpected");
_Static_assert(sizeof(struct cubo_state) <= 88,
	       "cubo_state must fit within 88-byte Linux icsk_ca_priv");

#define ASSERT_TRUE(cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		exit(1); \
	} \
} while (0)

static void test_minmax_wraparound(void)
{
	struct cubo_minmax m;
	cubo_u32 win = 10U;
	cubo_u32 t = 0xFFFFFFFCU; /* 4 before wrap */

	cubo_minmax_reset(&m, t, 100U);
	ASSERT_TRUE(cubo_minmax_get(&m) == 100U);

	/* Smaller sample at t+3 (wraps past 0) */
	t += 3U;
	ASSERT_TRUE(cubo_minmax_running_max(&m, win, t, 80U) == 100U);

	/* Advance 6 more rounds (total dt = 9 <= 10) */
	t += 6U;
	ASSERT_TRUE(cubo_minmax_running_max(&m, win, t, 75U) == 100U);

	/* Advance 3 more rounds (total dt = 12 > 10), old max 100 expires */
	t += 3U;
	ASSERT_TRUE(cubo_minmax_running_max(&m, win, t, 70U) == 80U);

	/* Advance past 80's window too */
	t += 12U;
	ASSERT_TRUE(cubo_minmax_running_max(&m, win, t, 65U) == 65U);

	printf("[PASS] test_minmax_wraparound\n");
}

struct sim_link {
	cubo_u64 bw_bps;	/* Bottleneck capacity (bytes/sec) */
	cubo_u32 prop_rtt_us;	/* Propagation min RTT (us) */
	cubo_u32 buffer_pkts;	/* Bottleneck queue depth (packets, 0 = policer) */
	cubo_u32 mss;		/* Segment size (bytes) */
	double   random_loss;	/* Independent random drop probability */
};

struct sim_flow {
	struct cubo_state ca;
	struct cubo_params params;
	cubo_u64 now_us;
	cubo_u64 pacing_rate;
	cubo_u32 cwnd;
	cubo_u32 ssthresh;
	cubo_u32 delivered;
	cubo_u32 srtt_us;
	cubo_u8  ca_state;
};

static void sim_flow_init(struct sim_flow *f, const struct sim_link *link)
{
	cubo_params_init_defaults(&f->params);
	f->now_us = 1000000ULL; /* 1s monotonic start */
	f->cwnd = 10U;
	f->ssthresh = CUBO_INFINITE_SSTHRESH;
	f->delivered = 0U;
	f->srtt_us = link->prop_rtt_us;
	f->ca_state = CUBO_CA_OPEN;

	cubo_core_init(&f->ca, f->now_us, f->srtt_us, f->cwnd, link->mss,
		       0ULL, &f->params, &f->pacing_rate);
}

struct sim_round {
	cubo_u32 sent;
	cubo_u32 delivered;
	cubo_u32 lost;
	cubo_u32 rtt_us;
	cubo_u64 interval_us;
};

/*
 * Simulate one round-trip interval against a single-bottleneck fluid queue.
 * Queue occupancy is estimated within each round.
 */
static struct sim_round sim_link_round(const struct sim_link *link,
				       cubo_u64 pacing_rate, cubo_u32 cwnd,
				       cubo_u32 rand_seed_step)
{
	cubo_u64 link_pkts_per_rtt;
	cubo_u64 paced_pkts_per_rtt;
	cubo_u32 send_pkts;
	cubo_u32 delivered_pkts;
	cubo_u32 tail_drops = 0U;
	cubo_u32 rand_drops = 0U;
	cubo_u32 queue_pkts = 0U;
	cubo_u32 rtt_us;
	cubo_u64 interval_us;

	link_pkts_per_rtt = (link->bw_bps * (cubo_u64)link->prop_rtt_us) /
			    ((cubo_u64)USEC_PER_SEC * (cubo_u64)link->mss);
	if (link_pkts_per_rtt < 1ULL)
		link_pkts_per_rtt = 1ULL;

	paced_pkts_per_rtt = (pacing_rate * (cubo_u64)link->prop_rtt_us) /
			     ((cubo_u64)USEC_PER_SEC * (cubo_u64)link->mss);
	if (paced_pkts_per_rtt < 1ULL)
		paced_pkts_per_rtt = 1ULL;

	send_pkts = cwnd;
	if ((cubo_u64)send_pkts > paced_pkts_per_rtt)
		send_pkts = (cubo_u32)paced_pkts_per_rtt;
	if (send_pkts < 2U)
		send_pkts = 2U;

	if ((cubo_u64)send_pkts > link_pkts_per_rtt) {
		cubo_u64 excess = (cubo_u64)send_pkts - link_pkts_per_rtt;
		if (excess > (cubo_u64)link->buffer_pkts) {
			tail_drops = (cubo_u32)(excess - (cubo_u64)link->buffer_pkts);
			queue_pkts = link->buffer_pkts;
		} else {
			queue_pkts = (cubo_u32)excess;
		}
	}

	if (link->random_loss > 0.0) {
		cubo_u32 threshold = (cubo_u32)(link->random_loss * 1000000.0 + 0.5);
		cubo_u32 non_tail = send_pkts > tail_drops ? (send_pkts - tail_drops) : 0U;
		cubo_u32 p;

		for (p = 0U; p < non_tail; p++) {
			cubo_u32 h = (rand_seed_step * 747796405U +
				      p * 2891336453U + 1U);
			h ^= h >> 16;
			h *= 0x7feb352dU;
			h ^= h >> 15;
			if ((h % 1000000U) < threshold)
				rand_drops++;
		}
	}

	delivered_pkts = send_pkts > (tail_drops + rand_drops) ?
		(send_pkts - tail_drops - rand_drops) : 1U;

	rtt_us = link->prop_rtt_us +
		 (cubo_u32)(((cubo_u64)queue_pkts * (cubo_u64)link->mss *
			     (cubo_u64)USEC_PER_SEC) / link->bw_bps);

	interval_us = ((cubo_u64)delivered_pkts * (cubo_u64)link->mss *
		       (cubo_u64)USEC_PER_SEC) / link->bw_bps;
	if (interval_us < (cubo_u64)rtt_us)
		interval_us = (cubo_u64)rtt_us;

	return (struct sim_round) {
		.sent = send_pkts,
		.delivered = delivered_pkts,
		.lost = tail_drops + rand_drops,
		.rtt_us = rtt_us,
		.interval_us = interval_us,
	};
}

static double sim_step_round(struct sim_flow *f, const struct sim_link *link,
			     cubo_u32 rand_seed_step,
			     cubo_u32 *out_lost, cubo_u32 *out_rtt_us)
{
	struct sim_round sample = sim_link_round(link, f->pacing_rate, f->cwnd,
						rand_seed_step);
	cubo_u32 send_pkts = sample.sent;
	cubo_u32 delivered_pkts = sample.delivered;
	cubo_u32 rtt_us = sample.rtt_us;
	cubo_u64 interval_us = sample.interval_us;
	cubo_u32 ack_chunks;
	cubo_u32 chunk_idx;

	f->srtt_us = (f->srtt_us * 7U + rtt_us) / 8U;

	if (sample.lost > 0U) {
		f->ssthresh = cubo_core_ssthresh(&f->ca, &f->params, f->cwnd,
						 link->mss, f->srtt_us,
						 f->ca_state);
		cubo_core_on_state_change(&f->ca, CUBO_CA_RECOVERY, f->cwnd);
		f->ca_state = CUBO_CA_RECOVERY;
	} else if (f->ca_state != CUBO_CA_OPEN) {
		cubo_core_on_state_change(&f->ca, CUBO_CA_OPEN, f->cwnd);
		f->ca_state = CUBO_CA_OPEN;
	}

	{
		cubo_u32 round_prior_deliv = f->delivered;

		ack_chunks = delivered_pkts >= 10U ? 10U : delivered_pkts;
		for (chunk_idx = 0; chunk_idx < ack_chunks; chunk_idx++) {
			cubo_u32 chunk_deliv = delivered_pkts / ack_chunks +
				(chunk_idx < (delivered_pkts % ack_chunks) ? 1U : 0U);
			cubo_u32 chunk_loss = (chunk_idx == 0) ? sample.lost : 0U;
			cubo_u32 inflight = send_pkts > (chunk_idx + 1U) * chunk_deliv ?
				send_pkts - (chunk_idx + 1U) * chunk_deliv : 0U;
			struct cubo_ack_in in;
			struct cubo_ack_out out;

			f->now_us += interval_us / ack_chunks;
			in.now_us = f->now_us;
			in.max_pacing_rate = 0ULL;
			in.current_pacing_rate = f->pacing_rate;
			in.prior_delivered = round_prior_deliv;
			f->delivered += chunk_deliv;
			in.delivered = f->delivered;
			in.rs_delivered = delivered_pkts;
			in.rs_interval_us = (cubo_s32)interval_us;
			in.rs_rtt_us = (cubo_s32)rtt_us;
			in.rs_losses = (cubo_s32)chunk_loss;
			in.acked_sacked = chunk_deliv;
			in.srtt_us = f->srtt_us;
			in.mss = link->mss;
			in.cwnd = f->cwnd;
			in.cwnd_clamp = 1000000U;
			in.ssthresh = f->ssthresh;
			in.packets_in_flight = inflight;
			in.ca_state = f->ca_state;
			in.is_app_limited = 0;
			in.is_cwnd_limited = (send_pkts >= f->cwnd ||
					      f->pacing_rate >= link->bw_bps) ? 1 : 0;
			in.is_rwnd_limited = 0;

			cubo_core_on_ack(&f->ca, &f->params, &in, &out);
			f->cwnd = out.cwnd;
			f->pacing_rate = out.pacing_rate;
		}
	}

	if (out_lost)
		*out_lost = sample.lost;
	if (out_rtt_us)
		*out_rtt_us = rtt_us;

	return ((double)delivered_pkts * (double)link->mss * (double)USEC_PER_SEC) /
	       (double)interval_us;
}

static void test_overlapping_delivery_samples(void)
{
	struct cubo_params params;
	struct cubo_state c;
	struct cubo_ack_in in = {
		.delivered = 110U,
		.prior_delivered = 100U,
		.acked_sacked = 10U,
		.rs_delivered = 100U,
		.rs_interval_us = 10000,
		.rs_rtt_us = 10000,
		.srtt_us = 10000U,
		.mss = 1280U,
		.cwnd = 100U,
	};
	struct cubo_ack_out out;

	cubo_params_init_defaults(&params);
	cubo_core_init(&c, 1000000ULL, in.srtt_us, in.cwnd, in.mss, 0ULL,
		       &params, NULL);
	c.next_rtt_delivered = in.prior_delivered;
	c.phase = CUBO_PHASE_ACTIVE_PROBE;

	in.now_us = 1010000ULL;
	in.rs_losses = 2;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.round_delivered == 10U);

	in.now_us += 1000ULL;
	in.delivered += in.acked_sacked;
	in.rs_losses = 0;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.round_delivered == 20U);
	ASSERT_TRUE(c.round_losses == 2U);
	ASSERT_TRUE(cubo_core_bw_bps(&c) == 12800000ULL);

	/* An ACK can report new deliveries even when its rate sample is invalid. */
	in.now_us += 1000ULL;
	in.delivered += in.acked_sacked;
	in.rs_delivered = 0U;
	in.rs_interval_us = -1;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.round_delivered == 30U);
	ASSERT_TRUE(cubo_core_bw_bps(&c) == 12800000ULL);

	printf("[PASS] test_overlapping_delivery_samples\n");
}

static void test_fast_startup_with_random_loss(void)
{
	/* 100 Mbps, 40 ms RTT -> BDP ~= 342 pkts, 1.5 BDP buffer, 0.5% random loss */
	struct sim_link link = {
		.bw_bps = 12500000ULL,
		.prop_rtt_us = 40000U,
		.buffer_pkts = 500U,
		.mss = 1460U,
		.random_loss = 0.005,
	};
	struct sim_flow f;
	cubo_u32 rtt;
	cubo_u32 fast_reach_rtt = 0U;
	bool saw_active_probe = false;

	sim_flow_init(&f, &link);

	for (rtt = 1U; rtt <= 40U; rtt++) {
		cubo_u32 lost = 0U, rtt_us = 0U;
		double thr = sim_step_round(&f, &link, rtt, &lost, &rtt_us);

		if (fast_reach_rtt == 0U && thr >= (double)link.bw_bps * 0.90)
			fast_reach_rtt = rtt;
		if (f.ca.phase == CUBO_PHASE_ACTIVE_PROBE)
			saw_active_probe = true;
	}

	ASSERT_TRUE(fast_reach_rtt > 0U && fast_reach_rtt <= 8U);
	ASSERT_TRUE(saw_active_probe);
	ASSERT_TRUE(cubo_core_bw_bps(&f.ca) >= (link.bw_bps * 90ULL) / 100ULL);
	printf("[PASS] test_fast_startup_with_random_loss (90%% BW in %u RTTs, phase=%u, bw=%.2f Mbps)\n",
	       fast_reach_rtt, f.ca.phase,
	       (double)cubo_core_bw_bps(&f.ca) * 8.0 / 1e6);
}

static void test_continuous_probe_saturates_bandwidth_expansion(void)
{
	/* Start at 100 Mbps, then expand link 3x to 300 Mbps mid-connection */
	struct sim_link link = {
		.bw_bps = 12500000ULL, /* 100 Mbps */
		.prop_rtt_us = 30000U,
		.buffer_pkts = 1000U,
		.mss = 1460U,
		.random_loss = 0.0,
	};
	struct sim_flow f;
	cubo_u32 rtt;
	cubo_u32 expand_reach_rtts = 0U;
	double post_expand_avg = 0.0;
	int post_cnt = 0;

	sim_flow_init(&f, &link);

	for (rtt = 1U; rtt <= 25U; rtt++)
		(void)sim_step_round(&f, &link, rtt, NULL, NULL);

	ASSERT_TRUE(f.ca.phase == CUBO_PHASE_ACTIVE_PROBE);

	/* Bottleneck capacity triples to 300 Mbps! */
	link.bw_bps = 37500000ULL;
	for (rtt = 26U; rtt <= 100U; rtt++) {
		double thr = sim_step_round(&f, &link, rtt, NULL, NULL);
		if (expand_reach_rtts == 0U && thr >= (double)link.bw_bps * 0.90)
			expand_reach_rtts = rtt - 25U;
		if (rtt >= 60U) {
			post_expand_avg += thr;
			post_cnt++;
		}
	}
	post_expand_avg /= (double)post_cnt;

	ASSERT_TRUE(expand_reach_rtts > 0U && expand_reach_rtts <= 18U);
	ASSERT_TRUE(post_expand_avg >= (double)link.bw_bps * 0.95);
	printf("[PASS] test_continuous_probe_saturates_bandwidth_expansion (90%% of 300M in %u RTTs, avg=%.2f Mbps)\n",
	       expand_reach_rtts, post_expand_avg * 8.0 / 1e6);
}

static void test_wan_expansion(void)
{
	struct sim_link link = {
		.bw_bps = 20ULL * 125000U, .prop_rtt_us = 120000U,
		.buffer_pkts = 500U, .mss = 1460U,
	};
	struct sim_flow f;
	unsigned int reached = 0, peak = 0;

	sim_flow_init(&f, &link);
	for (unsigned int i = 1; i <= 25; i++)
		sim_step_round(&f, &link, i, NULL, NULL);

	link.bw_bps *= 10;
	for (unsigned int i = 1; i <= 60; i++) {
		cubo_u32 rtt;
		double rate = sim_step_round(&f, &link, i + 25, NULL, &rtt);

		if (!reached && rate >= 0.9 * link.bw_bps)
			reached = i;
		if (rtt > peak)
			peak = rtt;
	}
	printf("WAN 20 -> 200 Mbps: 90%% in %u RTTs, peak RTT %u us\n", reached, peak);
	ASSERT_TRUE(reached && reached <= 22U);
	ASSERT_TRUE(peak <= link.prop_rtt_us + 25000U);
}

/* Feed back the paced bytes actually deliverable at a fixed elevated RTT. */
static void test_stable_hold_capacity(unsigned capacity_mbps)
{
	struct cubo_params params;
	struct cubo_state c;
	struct cubo_ack_in in = {
		.now_us = 1000000ULL, .srtt_us = 20000U, .rs_rtt_us = 20000,
		.rs_interval_us = 20000, .mss = 1250U, .cwnd = 1000U,
		.cwnd_clamp = 100000U, .ssthresh = CUBO_INFINITE_SSTHRESH,
	};
	struct cubo_ack_out out;
	cubo_u64 delivery = 450000000ULL / 8U;
	cubo_u64 total = 0U;
	unsigned round;

	cubo_params_init_defaults(&params);
	params.hold_delay_pct = 175U;
	cubo_core_init(&c, in.now_us, 10000U, in.cwnd, in.mss, 0ULL, &params, NULL);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = delivery >> CUBO_BW_SHIFT;
	for (round = 0U; round < 64U; round++) {
		in.now_us += in.srtt_us;
		in.prior_delivered = in.delivered;
		in.rs_delivered = delivery / 62500U;
		in.acked_sacked = in.rs_delivered;
		in.delivered += in.acked_sacked;
		in.packets_in_flight = in.acked_sacked;
		cubo_core_on_ack(&c, &params, &in, &out);
		in.cwnd = out.cwnd;
		delivery = cubo_min(out.pacing_rate, (cubo_u64)capacity_mbps * 125000U);
		if (round >= 48U)
			total += delivery;
	}
	ASSERT_TRUE(total / 16U >= (cubo_u64)capacity_mbps * 124000U);
	ASSERT_TRUE(c.target_rate <= (cubo_u64)capacity_mbps * 125000U * 104U /
				    (100U << CUBO_BW_SHIFT));
	printf("[PASS] stable elevated RTT, %u Mbps capacity: %.2f Mbps delivered\n",
	       capacity_mbps, total / 16.0 / 125000.0);
}

static void test_probe_feedback_and_cwr(void)
{
	struct cubo_params params;
	struct cubo_state c;
	struct cubo_ack_in in = {
		.now_us = 1010000ULL,
		.delivered = 100U,
		.acked_sacked = 100U,
		.rs_delivered = 100U,
		.rs_interval_us = 10000,
		.rs_rtt_us = 10000,
		.srtt_us = 10000U,
		.mss = 1280U,
		.cwnd = 200U,
		.cwnd_clamp = 1000000U,
		.ssthresh = CUBO_INFINITE_SSTHRESH,
	};
	struct cubo_ack_out out;
	cubo_u32 candidate;
	cubo_u32 validated;

	cubo_params_init_defaults(&params);
	cubo_core_init(&c, 1000000ULL, in.srtt_us, in.cwnd, in.mss, 0ULL,
		       &params, NULL);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = 200000U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.flags & CUBO_FLAG_PROBE_ACTIVE);
	ASSERT_TRUE(c.safe_rate == 200000U);
	candidate = c.target_rate;
	ASSERT_TRUE(candidate == 204000U);

	/* A high delivery sample from before the probe cannot validate it. */
	in.now_us += 1000ULL;
	in.delivered++;
	in.prior_delivered = 99U;
	in.rs_delivered = 103U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.flags & CUBO_FLAG_PROBE_ACTIVE);
	ASSERT_TRUE(c.target_rate == candidate);

	in.now_us += 10000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += in.rs_delivered;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));
	validated = c.target_rate;
	ASSERT_TRUE(validated == 204000U);

	in.now_us += 1000ULL;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.flags & CUBO_FLAG_PROBE_ACTIVE);

	ASSERT_TRUE(c.target_rate == validated * 104U / 100U);

	in.now_us += 10000ULL;
	in.prior_delivered = in.delivered;
	in.rs_delivered = 106U;
	in.delivered += in.rs_delivered;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));
	validated = c.target_rate;
	ASSERT_TRUE(validated == 212000U);

	in.now_us += 1000ULL;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.flags & CUBO_FLAG_PROBE_ACTIVE);
	ASSERT_TRUE(c.target_rate == validated * 108U / 100U);

	in.ca_state = CUBO_CA_CWR;
	cubo_core_on_state_change(&c, in.ca_state, in.cwnd);
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));
	ASSERT_TRUE(c.target_rate == validated * (100U - params.cong_loss_pct) / 100U);
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.target_rate == validated * (100U - params.cong_loss_pct) / 100U);

	in.ca_state = CUBO_CA_OPEN;
	cubo_core_on_state_change(&c, in.ca_state, in.cwnd);
	in.now_us += 1000ULL;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.flags & CUBO_FLAG_PROBE_ACTIVE);
	in.now_us += 30000ULL;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));
	ASSERT_TRUE(c.target_rate == validated * (100U - params.cong_loss_pct) / 100U);

	printf("[PASS] test_probe_feedback_and_cwr\n");
}

static void test_differentiated_loss_and_10gbps_rebound(void)
{
	/*
	 * Verify 10 Gbps Google Cloud-like datacenter path (2 ms RTT):
	 * 1) Sudden loss with flat delay reduces target_rate by 2% (9800 Mbps)
	 *    and recovers after a clean observation round;
	 * 2) Sudden loss with elevated delay reduces target_rate gently by 12%
	 *    (~8800 Mbps) instead of CUBIC's 30% cut.
	 */
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u64 init_pace;
	cubo_u32 rate_before, rate_after_flat, rate_after_cong;
	cubo_u32 ss;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, 1000000ULL, 2000U, 2000U, 1460U, 0ULL, &p, &init_pace);

	/* Seed 10 Gbps (1.25 GB/s => ~1712 pkts per 2ms RTT) */
	memset(&in, 0, sizeof(in));
	in.now_us = 1002000ULL;
	in.delivered = 1712U;
	in.prior_delivered = 0U;
	in.rs_delivered = 1712U;
	in.rs_interval_us = 2000;
	in.rs_rtt_us = 2000;
	in.acked_sacked = 64U;
	in.srtt_us = 2000U;
	in.mss = 1460U;
	in.cwnd = 1800U;
	in.cwnd_clamp = 1000000U;
	in.ssthresh = CUBO_INFINITE_SSTHRESH;
	in.packets_in_flight = 1712U;
	in.ca_state = CUBO_CA_OPEN;
	in.is_cwnd_limited = 1;
	cubo_core_on_ack(&c, &p, &in, &out);

	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = cubo_minmax_get(&c.max_bw);
	rate_before = c.target_rate;
	ASSERT_TRUE(cubo_core_bw_bps(&c) >= 1200000000ULL); /* ~10 Gbps */

	/* 1. Sudden loss with flat delay (even with 1ms DC jitter: 2ms -> 3ms <= 2ms + 1.5ms) */
	ss = cubo_core_ssthresh(&c, &p, 1800U, 1460U, 3000U, CUBO_CA_OPEN);
	rate_after_flat = c.target_rate;
	ASSERT_TRUE(rate_after_flat == rate_before);
	ASSERT_TRUE(ss == 1800U);

	/* On >2.5ms RTT paths (e.g. 10ms), flat loss does the 1% dip trial */
	c.min_rtt_us = 10000U;
	c.flags &= ~(cubo_u16)CUBO_FLAG_EPISODE_CUT;
	ss = cubo_core_ssthresh(&c, &p, 1800U, 1460U, 11000U, CUBO_CA_OPEN);
	rate_after_flat = c.target_rate;
	ASSERT_TRUE(rate_after_flat == rate_before * (100U - p.flat_loss_pct) / 100U);
	ASSERT_TRUE(ss == 1800U);
	ASSERT_TRUE((c.flags & CUBO_FLAG_RECOVERING_DIP) != 0);
	c.min_rtt_us = 2000U;

	/* Repeated ssthresh call in same recovery episode must NOT double-cut */
	(void)cubo_core_ssthresh(&c, &p, 1710U, 1460U, 3000U, CUBO_CA_RECOVERY);
	ASSERT_TRUE(c.target_rate == rate_after_flat);

	/* Skip the partial round, then rebound after one complete clean round. */
	cubo_core_on_state_change(&c, CUBO_CA_OPEN, 1750U);
	in.now_us += 2000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 1712U;
	in.acked_sacked = 900U;
	in.srtt_us = 2100U;
	in.rs_rtt_us = 2100;
	in.ca_state = CUBO_CA_OPEN;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.target_rate == rate_after_flat);
	in.now_us += 2000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 1712U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.target_rate >= rate_before);

	/* 2. Sudden loss with elevated queuing delay (srtt = 6ms = 3x min_rtt) -> gentle cut */
	c.flags &= ~(cubo_u16)CUBO_FLAG_EPISODE_CUT;
	rate_before = c.target_rate;
	ss = cubo_core_ssthresh(&c, &p, 2000U, 1460U, 6000U, CUBO_CA_OPEN);
	rate_after_cong = c.target_rate;
	ASSERT_TRUE(rate_after_cong >= (cubo_minmax_get(&c.max_bw) * (99U - p.cong_loss_pct)) / 100U &&
		    rate_after_cong <= (cubo_minmax_get(&c.max_bw) * (101U - p.cong_loss_pct)) / 100U);
	ASSERT_TRUE(ss == (2000U * (100U - p.cong_loss_pct)) / 100U);

	printf("[PASS] test_differentiated_loss_and_10gbps_rebound (10Gbps flat=-2%%+rebound, queued=-12%%)\n");
}

static void test_persistent_flat_loss_cooldown(void)
{
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in = {
		.now_us = 1000000ULL,
		.delivered = 700U,
		.rs_delivered = 700U,
		.acked_sacked = 700U,
		.rs_losses = 300,
		.rs_interval_us = 20000,
		.rs_rtt_us = 20000,
		.srtt_us = 20000U,
		.cwnd = 1000U,
		.cwnd_clamp = 1000000U,
		.mss = 1460U,
		.ca_state = CUBO_CA_RECOVERY,
	};
	struct cubo_ack_out out;
	cubo_u32 rate, deadline;
	unsigned int round;

	cubo_params_init_defaults(&p);
	p.flat_loss_pct = 1U;
	cubo_core_init(&c, in.now_us, in.srtt_us, in.cwnd, in.mss, 0U, &p, NULL);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = 800000U;
	c.next_rtt_delivered = in.delivered;
	c.round_delivered = 700U;
	c.round_losses = 300U;

	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, in.cwnd, in.mss, in.srtt_us,
				      CUBO_CA_OPEN) == in.cwnd);
	ASSERT_TRUE(c.target_rate == 792000U);

	for (round = 0U; round < 2U; round++) {
		in.now_us += 20000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += in.rs_delivered;
		cubo_core_on_ack(&c, &p, &in, &out);
		if (round == 0U)
			ASSERT_TRUE(c.target_rate == 792000U);
	}
	ASSERT_TRUE(c.target_rate >= 800000U);
	rate = c.target_rate;
	ASSERT_TRUE(!(c.flags & CUBO_FLAG_RECOVERING_DIP));
	deadline = (cubo_u32)(in.now_us / 1000ULL) + 1000U;
	ASSERT_TRUE(c.flat_loss_until_ms == deadline);

	cubo_core_on_state_change(&c, CUBO_CA_OPEN, in.cwnd);
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, in.cwnd, in.mss, in.srtt_us,
				      CUBO_CA_OPEN) == in.cwnd);
	ASSERT_TRUE(c.target_rate == rate);
	ASSERT_TRUE(c.flat_loss_until_ms == deadline);

	in.now_us = (cubo_u64)deadline * 1000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += in.rs_delivered;
	cubo_core_on_ack(&c, &p, &in, &out);
	rate = c.target_rate;
	(void)cubo_core_ssthresh(&c, &p, in.cwnd, in.mss, in.srtt_us, CUBO_CA_OPEN);
	ASSERT_TRUE(c.target_rate <= rate);
	ASSERT_TRUE(out.cwnd < in.cwnd_clamp);

	/* Queued congestion overrides a pending flat-loss trial. */
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, in.cwnd, in.mss, 40000U,
				      CUBO_CA_RECOVERY) ==
		    in.cwnd * (100U - p.cong_loss_pct) / 100U);
	ASSERT_TRUE(!(c.flags & CUBO_FLAG_RECOVERING_DIP));

	printf("[PASS] test_persistent_flat_loss_cooldown (30%% loss)\n");
}

static void test_cloud_policer_zero_queue_saturation(void)
{
	/*
	 * Cloud token-bucket policer at 100 Mbps: zero queue buffer (buffer_pkts = 15),
	 * drops excess packets immediately without raising RTT.
	 * cubo's flat-loss trial should hug ~95%+ of the 100 Mbps cap!
	 */
	struct sim_link link = {
		.bw_bps = 12500000ULL, /* 100 Mbps hard policer */
		.prop_rtt_us = 30000U,
		.buffer_pkts = 15U,    /* Tiny token burst (~6% of 256-pkt BDP) */
		.mss = 1460U,
		.random_loss = 0.0,
	};
	struct sim_flow f;
	cubo_u32 rtt;
	double avg_thr = 0.0;
	int cnt = 0;

	sim_flow_init(&f, &link);
	for (rtt = 1U; rtt <= 100U; rtt++) {
		double thr = sim_step_round(&f, &link, rtt, NULL, NULL);
		if (rtt >= 25U) {
			avg_thr += thr;
			cnt++;
		}
	}
	avg_thr /= (double)cnt;

	ASSERT_TRUE(avg_thr >= (double)link.bw_bps * 0.92);
	printf("[PASS] test_cloud_policer_zero_queue_saturation (avg=%.2f Mbps / 100.00 Mbps policer)\n",
	       avg_thr * 8.0 / 1e6);
}

static void test_smart_hold_on_deep_buffer(void)
{
	/* 50 Mbps, 20 ms RTT (BDP ~= 86 pkts), huge 2000-pkt buffer (460 ms max queue!) */
	struct sim_link link = {
		.bw_bps = 6250000ULL,
		.prop_rtt_us = 20000U,
		.buffer_pkts = 2000U,
		.mss = 1460U,
		.random_loss = 0.0,
	};
	struct sim_flow f;
	cubo_u32 rtt;
	cubo_u32 max_rtt_us = 0U;
	double avg_thr = 0.0;
	int cnt = 0;

	sim_flow_init(&f, &link);

	for (rtt = 1U; rtt <= 100U; rtt++) {
		cubo_u32 rtt_us = 0U;
		double thr = sim_step_round(&f, &link, rtt, NULL, &rtt_us);
		if (rtt > 20U) {
			if (rtt_us > max_rtt_us)
				max_rtt_us = rtt_us;
			avg_thr += thr;
			cnt++;
		}
	}
	avg_thr /= (double)cnt;

	/* Full throughput without filling the 460 ms bloat buffer */
	ASSERT_TRUE(avg_thr >= (double)link.bw_bps * 0.95);
	ASSERT_TRUE(max_rtt_us < 100000U);
	printf("[PASS] test_smart_hold_on_deep_buffer (thr=%.2f Mbps, peak_rtt=%.1f ms < 100 ms)\n",
	       avg_thr * 8.0 / 1e6, (double)max_rtt_us / 1000.0);
}

static void test_ref_rtt_and_idle_restart_and_undo(void)
{
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u64 pace = 0ULL;
	cubo_u32 restored;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, 1000000ULL, 20000U, 200U, 1460U, 0ULL, &p, &pace);
	ASSERT_TRUE(pace > 0ULL);

	memset(&in, 0, sizeof(in));
	in.now_us = 1020000ULL;
	in.delivered = 172U;
	in.prior_delivered = 0U;
	in.rs_delivered = 172U;
	in.rs_interval_us = 20000;
	in.rs_rtt_us = 20000;
	in.acked_sacked = 10U;
	in.srtt_us = 20000U;
	in.mss = 1460U;
	in.cwnd = 200U;
	in.cwnd_clamp = 100000U;
	in.ssthresh = CUBO_INFINITE_SSTHRESH;
	in.packets_in_flight = 180U;
	in.ca_state = CUBO_CA_OPEN;
	in.is_cwnd_limited = 1;
	cubo_core_on_ack(&c, &p, &in, &out);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = cubo_minmax_get(&c.max_bw);

	/* Idle restart updates pacing cleanly */
	cubo_core_on_tx_start(&c, &p, 1U, 1460U, 0ULL, out.pacing_rate, &pace);
	ASSERT_TRUE((c.flags & CUBO_FLAG_IDLE_RESTART) != 0);
	in.now_us += 500000ULL;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE((c.flags & CUBO_FLAG_IDLE_RESTART) == 0);

	/* After > probe_rtt_interval_ms with standing queue (srtt=40ms > 25ms), enter REF_RTT */
	in.now_us += ((cubo_u64)p.probe_rtt_interval_ms + 1000ULL) * 1000ULL;
	in.rs_rtt_us = 40000;
	in.srtt_us = 40000U;
	in.cwnd = 260U;
	in.packets_in_flight = 60U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_REF_RTT);
	ASSERT_TRUE(out.cwnd >= 4U && out.cwnd >= cubo_core_bdp_pkts(&c, 1460U) / 2U);

	/* After 200ms dwell, exit REF_RTT and restore saved_cwnd (260) */
	in.now_us += 200000ULL;
	in.rs_rtt_us = 20000;
	in.srtt_us = 20000U;
	in.cwnd = out.cwnd;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE);
	ASSERT_TRUE(out.cwnd >= 260U);

	/* Undo cwnd & spurious loss rate cut */
	c.saved_cwnd = 300U;
	restored = cubo_core_undo_cwnd(&c, 100U, 260U);
	ASSERT_TRUE(restored == 300U);

	in.ca_state = CUBO_CA_LOSS;
	in.cwnd = 2U;
	in.ssthresh = 150U;
	in.acked_sacked = 4U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.cwnd == 6U);

	printf("[PASS] test_ref_rtt_and_idle_restart_and_undo\n");
}

static void test_ref_rtt_abort_and_permanent_rtt_shift(void)
{
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u64 pace = 0ULL;
	cubo_u32 ss;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, 1000000ULL, 20000U, 200U, 1460U, 0ULL, &p, &pace);
	memset(&in, 0, sizeof(in));
	in.now_us = 1020000ULL;
	in.delivered = 172U;
	in.prior_delivered = 0U;
	in.rs_delivered = 172U;
	in.rs_interval_us = 20000;
	in.rs_rtt_us = 20000;
	in.acked_sacked = 10U;
	in.srtt_us = 20000U;
	in.mss = 1460U;
	in.cwnd = 260U;
	in.cwnd_clamp = 100000U;
	in.ssthresh = CUBO_INFINITE_SSTHRESH;
	in.packets_in_flight = 180U;
	in.ca_state = CUBO_CA_OPEN;
	in.is_cwnd_limited = 1;
	cubo_core_on_ack(&c, &p, &in, &out);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = cubo_minmax_get(&c.max_bw);

	/* 1. Enter REF_RTT then suffer loss -> must abort without restoring 260 */
	in.now_us += ((cubo_u64)p.probe_rtt_interval_ms + 1000ULL) * 1000ULL;
	in.rs_rtt_us = 40000;
	in.srtt_us = 40000U;
	in.cwnd = 260U;
	in.packets_in_flight = 60U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_REF_RTT);

	in.cwnd = out.cwnd;
	ss = cubo_core_ssthresh(&c, &p, in.cwnd, in.mss, in.srtt_us, CUBO_CA_OPEN);
	cubo_core_on_state_change(&c, CUBO_CA_RECOVERY, in.cwnd);
	ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE);

	in.now_us += 40000ULL;
	in.ssthresh = ss;
	in.ca_state = CUBO_CA_RECOVERY;
	in.rs_losses = 2;
	in.acked_sacked = 40U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.cwnd <= in.cwnd);

	cubo_core_on_state_change(&c, CUBO_CA_OPEN, out.cwnd);

	/* 2. Permanent route shift from 20ms to 40ms updates min_rtt after drained dwell */
	in.now_us += ((cubo_u64)p.probe_rtt_interval_ms + 1000ULL) * 1000ULL;
	in.ca_state = CUBO_CA_OPEN;
	in.rs_losses = 0;
	in.rs_rtt_us = 65000;
	in.srtt_us = 42000U;
	in.cwnd = 240U;
	in.packets_in_flight = 180U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_REF_RTT);

	in.now_us += 40000ULL;
	in.cwnd = out.cwnd;
	in.packets_in_flight = 60U;
	in.rs_rtt_us = 40000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE((c.flags & CUBO_FLAG_REF_RTT_DRAINED) != 0);

	in.now_us += 200000ULL;
	in.cwnd = out.cwnd;
	in.rs_rtt_us = 41000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE);
	ASSERT_TRUE(c.min_rtt_us == 40000U);

	printf("[PASS] test_ref_rtt_abort_and_permanent_rtt_shift\n");
}

static void test_bottleneck_shrink_shallow_and_deep(void)
{
	const struct {
		cubo_u32 rtt_us;
		cubo_u32 buf_pkts;
		const char *label;
	} cases[2] = {
		{ 30000U, 40U, "shallow" },
		{ 30000U, 500U, "deep" },
	};
	size_t idx;

	for (idx = 0; idx < 2; idx++) {
		struct sim_link link = {
			.bw_bps = 12500000ULL, /* 100 Mbps */
			.prop_rtt_us = cases[idx].rtt_us,
			.buffer_pkts = cases[idx].buf_pkts,
			.mss = 1460U,
			.random_loss = 0.0,
		};
		struct sim_flow f;
		cubo_u32 rtt;
		cubo_u32 extra_loss_rtts = 0U;
		cubo_u32 settle_rtts = 999U;
		double steady_avg = 0.0;
		int steady_cnt = 0;

		sim_flow_init(&f, &link);

		for (rtt = 1U; rtt <= 24U; rtt++)
			(void)sim_step_round(&f, &link, rtt, NULL, NULL);
		ASSERT_TRUE(f.ca.phase == CUBO_PHASE_ACTIVE_PROBE);

		/* Sudden 5x capacity drop: 100 Mbps -> 20 Mbps */
		link.bw_bps = 2500000ULL;
		for (rtt = 25U; rtt <= 65U; rtt++) {
			cubo_u32 lost = 0U, rtt_us = 0U;
			double thr = sim_step_round(&f, &link, rtt, &lost, &rtt_us);

			if (rtt > 25U && lost > 0U)
				extra_loss_rtts++;
			if (settle_rtts == 999U && f.pacing_rate <= 2750000ULL)
				settle_rtts = rtt - 25U;
			if (rtt >= 45U) {
				steady_avg += thr;
				steady_cnt++;
			}
		}
		steady_avg /= (double)steady_cnt;

		ASSERT_TRUE(settle_rtts <= 4U);
		ASSERT_TRUE(extra_loss_rtts <= 1U);
		ASSERT_TRUE(steady_avg >= (double)link.bw_bps * 0.94);
		printf("[PASS] test_bottleneck_shrink (%s: settle=%u RTTs, extra_loss_rtts=%u, avg=%.2f Mbps)\n",
		       cases[idx].label, settle_rtts, extra_loss_rtts,
		       steady_avg * 8.0 / 1e6);
	}
}

static void test_lossy_wan_throughput(void)
{
	const struct {
		cubo_u64 bw_bps;
		cubo_u32 rtt_us;
		cubo_u32 buf_pkts;
		double   loss;
		const char *label;
	} cases[2] = {
		{ 12500000ULL, 80000U, 1000U, 0.01, "100M/80ms/1%" },
		{ 37500000ULL, 50000U, 1500U, 0.003, "300M/50ms/0.3%" },
	};
	size_t idx;

	for (idx = 0; idx < 2; idx++) {
		struct sim_link link = {
			.bw_bps = cases[idx].bw_bps,
			.prop_rtt_us = cases[idx].rtt_us,
			.buffer_pkts = cases[idx].buf_pkts,
			.mss = 1460U,
			.random_loss = cases[idx].loss,
		};
		struct sim_flow f;
		cubo_u32 rtt;
		double steady_avg = 0.0;
		int steady_cnt = 0;

		sim_flow_init(&f, &link);
		for (rtt = 1U; rtt <= 120U; rtt++) {
			double thr = sim_step_round(&f, &link, rtt, NULL, NULL);
			if (rtt >= 40U) {
				steady_avg += thr;
				steady_cnt++;
			}
		}
		steady_avg /= (double)steady_cnt;

		ASSERT_TRUE(steady_avg >= (double)link.bw_bps * 0.90);
		printf("[PASS] test_lossy_wan_throughput (%s avg=%.2f Mbps / %.2f Mbps)\n",
		       cases[idx].label, steady_avg * 8.0 / 1e6,
		       (double)link.bw_bps * 8.0 / 1e6);
	}
}

static void test_rto_tail_loss_self_healing(void)
{
	struct sim_link link = {
		.bw_bps = 12500000ULL, /* 100 Mbps */
		.prop_rtt_us = 78000U,
		.buffer_pkts = 600U,
		.mss = 1440U,
		.random_loss = 0.12,
	};
	struct sim_flow f;
	cubo_u32 rtt;
	double post_rto_avg = 0.0;
	int post_cnt = 0;

	sim_flow_init(&f, &link);

	for (rtt = 1U; rtt <= 80U; rtt++) {
		if (rtt >= 20U && (rtt % 8U) == 0U) {
			struct cubo_ack_in in;
			struct cubo_ack_out out;

			f.ssthresh = cubo_core_ssthresh(&f.ca, &f.params, f.cwnd,
							link.mss, f.srtt_us,
							CUBO_CA_LOSS);
			cubo_core_on_state_change(&f.ca, CUBO_CA_LOSS, f.cwnd);
			f.cwnd = 1U;

			cubo_core_on_state_change(&f.ca, CUBO_CA_OPEN, 2U);
			f.ca_state = CUBO_CA_OPEN;

			memset(&in, 0, sizeof(in));
			f.now_us += link.prop_rtt_us;
			in.now_us = f.now_us;
			in.current_pacing_rate = f.pacing_rate;
			in.prior_delivered = f.delivered;
			f.delivered += 1U;
			in.delivered = f.delivered;
			in.rs_delivered = 1U;
			in.rs_interval_us = (cubo_s32)link.prop_rtt_us;
			in.rs_rtt_us = (cubo_s32)link.prop_rtt_us;
			in.acked_sacked = 1U;
			in.srtt_us = f.srtt_us;
			in.mss = link.mss;
			in.cwnd = 2U;
			in.ssthresh = f.ssthresh;
			in.cwnd_clamp = 1000000U;
			in.ca_state = CUBO_CA_OPEN;
			in.is_app_limited = 1;

			cubo_core_on_ack(&f.ca, &f.params, &in, &out);
			f.cwnd = out.cwnd;
			f.pacing_rate = out.pacing_rate;

			ASSERT_TRUE(f.cwnd >= CUBO_MIN_CWND);
			ASSERT_TRUE(f.cwnd >= (cubo_core_bdp_pkts(&f.ca, link.mss) * 80U) / 100U);
		}

		{
			double thr = sim_step_round(&f, &link, rtt, NULL, NULL);
			ASSERT_TRUE(f.cwnd >= CUBO_MIN_CWND);
			if (rtt >= 30U) {
				post_rto_avg += thr;
				post_cnt++;
			}
		}
	}

	post_rto_avg /= (double)post_cnt;
	ASSERT_TRUE(post_rto_avg >= (double)link.bw_bps * 0.78);
	printf("[PASS] test_rto_tail_loss_self_healing (12%% loss + periodic RTO avg=%.2f Mbps / 100.00 Mbps)\n",
	       post_rto_avg * 8.0 / 1e6);
}

static void test_sparse_startup(void)
{
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in = {
		.now_us = 1000000ULL, .srtt_us = 120000U,
		.rs_interval_us = 120000, .rs_rtt_us = 120000,
		.rs_delivered = 1U, .acked_sacked = 1U,
		.cwnd = 10U, .mss = 1460U, .ssthresh = CUBO_INFINITE_SSTHRESH,
	};
	struct cubo_ack_out out;
	cubo_u64 initial;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, in.now_us, in.srtt_us, in.cwnd, in.mss, 0U, &p, &initial);
	in.current_pacing_rate = initial;
	for (unsigned int i = 0; i < 10; i++) {
		in.now_us += 240000U;
		in.prior_delivered = in.delivered++;
		cubo_core_on_ack(&c, &p, &in, &out);
		in.cwnd = out.cwnd;
		in.current_pacing_rate = out.pacing_rate;
	}
	ASSERT_TRUE(c.phase == CUBO_PHASE_FAST_START);
	ASSERT_TRUE(out.pacing_rate >= initial);
	ASSERT_TRUE(c.fast_base_bw == 0U);

	in.is_cwnd_limited = 1;
	in.packets_in_flight = in.cwnd - 1U;
	in.now_us += in.srtt_us;
	in.prior_delivered = in.delivered++;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.fast_base_bw > 0U);
}

static void test_startup_handshake_and_pacing_ramp(void)
{
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u64 init_pace = 0ULL;
	cubo_u64 tx_pace = 0ULL;
	cubo_u32 ss;
	cubo_u32 cwnd = 10U;
	cubo_u32 i;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, 1000000ULL, 60000U, cwnd, 1460U, 0ULL, &p, &init_pace);
	ASSERT_TRUE(init_pace > 0ULL);

	memset(&in, 0, sizeof(in));
	in.now_us = 1060000ULL;
	in.delivered = 1U;
	in.prior_delivered = 0U;
	in.rs_delivered = 1U;
	in.rs_interval_us = 60000;
	in.rs_rtt_us = 60000;
	in.acked_sacked = 1U;
	in.srtt_us = 60000U;
	in.mss = 1460U;
	in.cwnd = cwnd;
	in.cwnd_clamp = 100000U;
	in.ssthresh = CUBO_INFINITE_SSTHRESH;
	in.packets_in_flight = 0U;
	in.ca_state = CUBO_CA_OPEN;
	in.is_app_limited = 1;
	in.is_cwnd_limited = 0;
	in.current_pacing_rate = init_pace;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.pacing_rate >= init_pace);

	cubo_core_on_tx_start(&c, &p, 1U, 1460U, 0ULL, out.pacing_rate, &tx_pace);
	ASSERT_TRUE(tx_pace >= init_pace);

	cwnd = out.cwnd;
	for (i = 0U; i < 8U; i++) {
		in.now_us += 2000ULL;
		in.prior_delivered = 1U;
		in.delivered += 1U;
		in.rs_delivered = i + 1U;
		in.rs_interval_us = 60000 + (cubo_s32)(i * 2000U);
		in.acked_sacked = 1U;
		in.cwnd = cwnd;
		in.packets_in_flight = 9U - i;
		in.is_app_limited = (i < 2U) ? 1 : 0;
		in.is_cwnd_limited = 0;
		in.current_pacing_rate = out.pacing_rate;
		cubo_core_on_ack(&c, &p, &in, &out);
		cwnd = out.cwnd;
	}
	ASSERT_TRUE(cwnd >= 16U);

	ss = cubo_core_ssthresh(&c, &p, cwnd, 1460U, 60000U, CUBO_CA_OPEN);
	ASSERT_TRUE(ss >= cwnd);

	printf("[PASS] test_startup_handshake_and_pacing_ramp (cwnd=%u)\n", cwnd);
}

static void test_competes_with_cubic_flow(void)
{
	/*
	 * Two flows sharing a 100 Mbps, 40 ms RTT, 500-pkt buffer bottleneck:
	 * Flow A = cubo, Flow B = RFC 9438 loss-based CUBIC.
	 */
	const cubo_u64 cap_bps = 12500000ULL; /* 100 Mbps */
	const cubo_u32 prop_rtt_us = 40000U;
	const cubo_u32 mss = 1460U;
	const cubo_u64 bdp_pkts = (cap_bps * prop_rtt_us) / ((cubo_u64)USEC_PER_SEC * mss);
	const cubo_u32 buf_pkts = 500U;

	struct cubo_state ca;
	struct cubo_params params;
	cubo_u64 pace = 0ULL;
	cubo_u32 cubo_cwnd = 10U, cubo_ssthresh = CUBO_INFINITE_SSTHRESH;
	cubo_u32 cubo_deliv = 0U, cubo_srtt = prop_rtt_us;
	cubo_u8  cubo_state = CUBO_CA_OPEN;

	double cubic_cwnd = 10.0;
	double cubic_wmax = 10.0;
	double cubic_k = 0.0;
	double cubic_ssthresh = 1e9;
	double cubic_epoch_s = 0.0;

	cubo_u64 now_us = 1000000ULL;
	cubo_u32 prev_rtt_us = prop_rtt_us;
	double cubo_thr_sum = 0.0;
	double cubic_thr_sum = 0.0;
	int steady_n = 0;
	cubo_u32 rtt;

	cubo_params_init_defaults(&params);
	cubo_core_init(&ca, now_us, prop_rtt_us, cubo_cwnd, mss, 0ULL, &params, &pace);

	for (rtt = 1U; rtt <= 120U; rtt++) {
		cubo_u64 paced_pkts = (pace * (cubo_u64)prev_rtt_us) /
				      ((cubo_u64)USEC_PER_SEC * mss);
		double a_send = (double)(cubo_cwnd < paced_pkts ? cubo_cwnd : (cubo_u32)paced_pkts);
		double b_send = cubic_cwnd;
		double total_send;
		double queue_pkts = 0.0;
		double drop_frac = 0.0;
		cubo_u32 rtt_us;
		cubo_u64 interval_us;
		cubo_u32 a_deliv, a_loss;
		double a_thr, b_thr;

		if (a_send < 2.0) a_send = 2.0;
		if (b_send < 2.0) b_send = 2.0;
		total_send = a_send + b_send;

		if (total_send > (double)bdp_pkts) {
			double excess = total_send - (double)bdp_pkts;
			if (excess > (double)buf_pkts) {
				drop_frac = (excess - (double)buf_pkts) / total_send;
				queue_pkts = (double)buf_pkts;
			} else {
				queue_pkts = excess;
			}
		}

		rtt_us = prop_rtt_us +
			 (cubo_u32)((queue_pkts * mss * (double)USEC_PER_SEC) / (double)cap_bps);
		interval_us = (cubo_u64)rtt_us;
		cubo_srtt = (cubo_srtt * 7U + rtt_us) / 8U;

		a_loss = (cubo_u32)(a_send * drop_frac + 0.5);
		a_deliv = (cubo_u32)(a_send > a_loss ? a_send - a_loss : 1.0);

		{
			double b_loss = b_send * drop_frac;
			double dt_s = (double)rtt_us / 1e6;
			if (b_loss >= 0.5) {
				if (cubic_cwnd < cubic_wmax)
					cubic_wmax = cubic_cwnd * 0.85;
				else
					cubic_wmax = cubic_cwnd;
				cubic_ssthresh = cubic_cwnd * 0.7;
				if (cubic_ssthresh < 2.0) cubic_ssthresh = 2.0;
				cubic_cwnd = cubic_ssthresh;
				cubic_epoch_s = 0.0;
				if (cubic_wmax > cubic_cwnd) {
					double v = (cubic_wmax - cubic_cwnd) * 0.75;
					cubic_k = sim_cbrt(v);
				} else {
					cubic_k = 0.0;
				}
			} else if (cubic_cwnd < cubic_ssthresh) {
				cubic_cwnd += b_send;
			} else {
				double t_minus_k;
				double target;
				cubic_epoch_s += dt_s;
				t_minus_k = cubic_epoch_s - cubic_k;
				target = 0.4 * t_minus_k * t_minus_k * t_minus_k + cubic_wmax;
				if (target > cubic_cwnd)
					cubic_cwnd += (target - cubic_cwnd) / 2.0;
				else
					cubic_cwnd += 0.01;
			}
		}

		if (a_loss > 0U) {
			cubo_ssthresh = cubo_core_ssthresh(&ca, &params, cubo_cwnd,
							   mss, cubo_srtt, cubo_state);
			cubo_core_on_state_change(&ca, CUBO_CA_RECOVERY, cubo_cwnd);
			cubo_state = CUBO_CA_RECOVERY;
		} else if (cubo_state != CUBO_CA_OPEN) {
			cubo_core_on_state_change(&ca, CUBO_CA_OPEN, cubo_cwnd);
			cubo_state = CUBO_CA_OPEN;
		}

		{
			struct cubo_ack_in in;
			struct cubo_ack_out out;
			cubo_u32 cap_deliv = a_deliv > 0U ? a_deliv : 1U;

			now_us += interval_us;
			in.now_us = now_us;
			in.max_pacing_rate = 0ULL;
			in.current_pacing_rate = pace;
			in.prior_delivered = cubo_deliv;
			cubo_deliv += cap_deliv;
			in.delivered = cubo_deliv;
			in.rs_delivered = cap_deliv;
			in.rs_interval_us = (cubo_s32)interval_us;
			in.rs_rtt_us = (cubo_s32)rtt_us;
			in.rs_losses = (cubo_s32)a_loss;
			in.acked_sacked = cap_deliv;
			in.srtt_us = cubo_srtt;
			in.mss = mss;
			in.cwnd = cubo_cwnd;
			in.cwnd_clamp = 1000000U;
			in.ssthresh = cubo_ssthresh;
			in.packets_in_flight = cap_deliv / 2U;
			in.ca_state = cubo_state;
			in.is_app_limited = 0;
			in.is_cwnd_limited = 1;
			in.is_rwnd_limited = 0;

			cubo_core_on_ack(&ca, &params, &in, &out);
			cubo_cwnd = out.cwnd;
			pace = out.pacing_rate;

			a_thr = ((double)cap_deliv * mss * 8.0) / ((double)interval_us);
			b_thr = ((b_send * (1.0 - drop_frac)) * mss * 8.0) / ((double)interval_us);
			prev_rtt_us = rtt_us;
		}

		if (rtt >= 60U) {
			cubo_thr_sum += a_thr;
			cubic_thr_sum += b_thr;
			steady_n++;
		}
	}

	cubo_thr_sum /= (double)steady_n;
	cubic_thr_sum /= (double)steady_n;
	ASSERT_TRUE(cubo_thr_sum > cubic_thr_sum);
	ASSERT_TRUE(cubo_thr_sum >= 58.0);
	printf("[PASS] test_competes_with_cubic_flow (cubo=%.2f Mbps vs neighbor CUBIC=%.2f Mbps)\n",
	       cubo_thr_sum, cubic_thr_sum);
}

static void test_bbr_v1_probe_bw_policer(void)
{
	/*
	 * Compare steady-state pacing against the BBRv1 ProbeBW gain cycle.
	 * A hard policer drops probe excess, so no queue carries that excess
	 * into the drain round. The model starts with a full bandwidth
	 * estimate and omits STARTUP, ProbeRTT and policer detection.
	 */
	static const cubo_u32 gain_pct[] = { 125U, 75U, 100U, 100U,
					     100U, 100U, 100U, 100U };
	struct sim_link link = {
		.bw_bps = 12500000ULL,
		.prop_rtt_us = 40000U,
		.buffer_pkts = 0U,
		.mss = 1250U,
	};
	const cubo_u32 cycle_rounds = sizeof(gain_pct) / sizeof(gain_pct[0]);
	const cubo_u32 sample_rounds = 10U * cycle_rounds;
	struct sim_flow cubo;
	struct cubo_minmax bbr_bw;
	cubo_u32 round;
	cubo_u32 cubo_low = 0U, bbr_low = 0U;
	cubo_u32 cubo_lost = 0U, bbr_lost = 0U;
	cubo_u8 max_backoff = 0U;
	double cubo_total = 0.0, bbr_total = 0.0;

	sim_flow_init(&cubo, &link);
	for (round = 1U; round <= 80U; round++)
		(void)sim_step_round(&cubo, &link, round, NULL, NULL);
	ASSERT_TRUE(cubo.ca.phase == CUBO_PHASE_ACTIVE_PROBE);

	cubo_minmax_reset(&bbr_bw, 0U, (cubo_u32)link.bw_bps);
	for (round = 0U; round < sample_rounds; round++) {
		cubo_u32 bw = cubo_minmax_get(&bbr_bw);
		cubo_u64 pacing_rate = (cubo_u64)bw *
			gain_pct[round % cycle_rounds] / 100U;
		cubo_u32 cwnd = (cubo_u32)(2ULL * bw * link.prop_rtt_us /
			((cubo_u64)USEC_PER_SEC * link.mss));
		struct sim_round bbr = sim_link_round(&link, pacing_rate, cwnd, round);
		double bbr_rate = (double)bbr.delivered * link.mss *
			USEC_PER_SEC / (double)bbr.interval_us;
		cubo_u32 lost;
		double cubo_rate = sim_step_round(&cubo, &link, round, &lost, NULL);

		cubo_minmax_running_max(&bbr_bw, 10U, round + 1U, (cubo_u32)bbr_rate);
		cubo_total += cubo_rate;
		bbr_total += bbr_rate;
		cubo_lost += lost;
		max_backoff = cubo_max(max_backoff, (cubo_u8)cubo.ca.plateau_backoff);
		bbr_lost += bbr.lost;
		cubo_low += cubo_rate < (double)link.bw_bps * 0.90;
		bbr_low += bbr_rate < (double)link.bw_bps * 0.90;
	}

	ASSERT_TRUE(bbr_low == sample_rounds / cycle_rounds);
	ASSERT_TRUE(bbr_lost == 1000U);
	ASSERT_TRUE(cubo_low == 0U);
	ASSERT_TRUE(cubo_lost <= 320U);
	ASSERT_TRUE(max_backoff >= 2U);
	ASSERT_TRUE(cubo_total / sample_rounds >= (double)link.bw_bps * 0.95);
	printf("[PASS] test_bbr_v1_probe_bw_policer "
	       "(avg Mbps: Cubo %.2f, BBRv1 model %.2f; "
	       "rounds below 90%%: %u vs %u; dropped packets: %u vs %u)\n",
	       cubo_total * 8.0 / (1e6 * sample_rounds),
	       bbr_total * 8.0 / (1e6 * sample_rounds),
	       cubo_low, bbr_low, cubo_lost, bbr_lost);

	/* The plateau hold must expire and discover newly available capacity. */
	link.bw_bps *= 2U;
	for (round = 1U; round <= 60U; round++) {
		double rate = sim_step_round(&cubo, &link, round, NULL, NULL);

		if (rate >= (double)link.bw_bps * 0.90)
			break;
	}
	ASSERT_TRUE(round <= 20U);
	ASSERT_TRUE(cubo.ca.plateau_backoff == 0U);
	printf("[PASS] plateau re-probe reached 90%% of 200 Mbps in %u RTTs\n", round);
}

static void test_low_rtt_policer(void)
{
	struct sim_link link = {
		.bw_bps = 125000000ULL,
		.prop_rtt_us = 870U,
		.mss = 1250U,
	};
	const cubo_u32 rounds = 80U;
	struct sim_flow flow;
	cubo_u32 lost = 0U;
	cubo_u32 round;
	double total = 0.0;
	cubo_u32 rate = (cubo_u32)(link.bw_bps >> CUBO_BW_SHIFT);

	sim_flow_init(&flow, &link);
	/* Start on a lossy probe that has already overshot the bottleneck. */
	flow.ca.phase = CUBO_PHASE_ACTIVE_PROBE;
	flow.ca.target_rate = rate * 125U / 100U;
	flow.ca.flags |= CUBO_FLAG_HAS_FLAT_LOSS | CUBO_FLAG_EPISODE_CUT;
	flow.ca.probe_rounds = 3U;
	flow.ca_state = CUBO_CA_RECOVERY;
	flow.cwnd = 200U;
	flow.ssthresh = flow.cwnd;
	flow.pacing_rate = (cubo_u64)flow.ca.target_rate << CUBO_BW_SHIFT;
	cubo_minmax_reset(&flow.ca.max_bw, 0U, rate);

	for (round = 1U; round <= rounds; round++) {
		cubo_u32 dropped;
		double delivery = sim_step_round(&flow, &link, round, &dropped, NULL);

		if (round <= 3U) {
			ASSERT_TRUE(flow.cwnd < 200U);
			ASSERT_TRUE(flow.pacing_rate == link.bw_bps);
			ASSERT_TRUE(!(flow.ca.flags & CUBO_FLAG_PROBE_ACTIVE));
		}
		lost += dropped;
		total += delivery;
	}
	ASSERT_TRUE(total / rounds >= (double)link.bw_bps * 0.99);
	ASSERT_TRUE(lost <= 100U);
	printf("[PASS] low RTT policer: %.2f Mbps, %u drops\n", total * 8.0 / (1e6 * rounds), lost);

	/* At this BDP, +1% can round down to the old packet count. */
	link.bw_bps *= 2U;
	for (round = 1U; round <= 1300U; round++) {
		double delivery = sim_step_round(&flow, &link, round, NULL, NULL);

		if (delivery >= (double)link.bw_bps * 0.90)
			break;
	}
	ASSERT_TRUE(round <= 1300U);
	printf("[PASS] low RTT policer re-probe reached 90%% in %u RTTs\n", round);
}

static void test_state_invariants_and_union_isolation(void)
{
	struct cubo_params params;
	struct cubo_state c;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u32 pre_dip;
	cubo_u32 first_deadline;

	cubo_params_init_defaults(&params);
	params.flat_loss_pct = 2U;

	/*
	 * 1. Plateau tracking during a flat-loss dip trial must NOT corrupt
	 *    pre_dip_rate or flat_loss_baseline, and consecutive lossy rounds
	 *    during RECOVERING_DIP must be able to lock onto a policer plateau.
	 */
	cubo_core_init(&c, 1000000ULL, 20000U, 200U, 1250U, 0ULL, &params, NULL);
	memset(&in, 0, sizeof(in));
	in.now_us = 1020000ULL;
	in.delivered = 200U;
	in.prior_delivered = 0U;
	in.rs_delivered = 200U;
	in.rs_interval_us = 20000;
	in.rs_rtt_us = 20000;
	in.acked_sacked = 200U;
	in.srtt_us = 20000U;
	in.mss = 1250U;
	in.cwnd = 220U;
	in.cwnd_clamp = 100000U;
	in.ssthresh = CUBO_INFINITE_SSTHRESH;
	in.packets_in_flight = 200U;
	in.ca_state = CUBO_CA_OPEN;
	in.is_cwnd_limited = 1;
	cubo_core_on_ack(&c, &params, &in, &out);

	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = (cubo_u32)((12500000ULL * 108ULL / 100ULL) >> CUBO_BW_SHIFT);
	c.round_delivered = 200U;
	c.round_losses = 10U;
	c.round_bw_hi = (cubo_u32)(12500000ULL >> CUBO_BW_SHIFT);
	c.next_rtt_delivered = in.delivered;

	(void)cubo_core_ssthresh(&c, &params, in.cwnd, in.mss, in.srtt_us,
				 CUBO_CA_OPEN);
	cubo_core_on_state_change(&c, CUBO_CA_RECOVERY, in.cwnd);
	ASSERT_TRUE((c.flags & CUBO_FLAG_RECOVERING_DIP) != 0);
	pre_dip = c.pre_dip_rate;
	ASSERT_TRUE(pre_dip > (cubo_u32)(12500000ULL >> CUBO_BW_SHIFT));

	/* Complete round 1 (SKIP_PARTIAL -> MEASURE) with >103% pacing: */
	in.now_us += 20000ULL;
	in.current_pacing_rate = 12500000ULL * 105ULL / 100ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 200U;
	in.rs_losses = 8;
	in.ca_state = CUBO_CA_RECOVERY;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.plateau_rounds == 1U);
	ASSERT_TRUE(c.pre_dip_rate == pre_dip);
	ASSERT_TRUE(c.flat_loss_baseline > 0U);

	/* Round 2 clean delivery rebounds to intact pre_dip_rate (not plateau_rate) */
	cubo_core_on_state_change(&c, CUBO_CA_OPEN, in.cwnd);
	in.now_us += 20000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 200U;
	in.rs_losses = 0;
	in.ca_state = CUBO_CA_OPEN;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.target_rate >= pre_dip);

	/*
	 * 2. Short-RTT loss hold must NOT saturate short_loss_backoff on multi-ACK
	 *    recovery within a single loss episode.
	 */
	cubo_core_init(&c, 1000000ULL, 1000U, 100U, 1250U, 0ULL, &params, NULL);
	in.now_us = 1001000ULL;
	in.srtt_us = 1000U;
	in.rs_rtt_us = 1000;
	in.rs_interval_us = 1000;
	in.rs_delivered = 100U;
	in.acked_sacked = 10U;
	in.prior_delivered = 0U;
	in.delivered = 100U;
	in.rs_losses = 0;
	cubo_core_on_ack(&c, &params, &in, &out);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = cubo_minmax_get(&c.max_bw);
	c.next_rtt_delivered = in.delivered + 100U;

	cubo_core_on_state_change(&c, CUBO_CA_RECOVERY, in.cwnd);
	in.ca_state = CUBO_CA_RECOVERY;
	in.rs_losses = 2;
	in.now_us += 100ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 10U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.short_loss_backoff == 1U);
	first_deadline = c.flat_loss_until_ms;

	/* Subsequent ACKs in the same recovery episode must keep backoff at 1 */
	in.rs_losses = 0;
	in.now_us += 200ULL;
	in.delivered += 10U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.short_loss_backoff == 1U);
	ASSERT_TRUE(c.flat_loss_until_ms == first_deadline);

	/*
	 * 3. Loss during REF_RTT must abort REF_RTT immediately in ssthresh
	 *    before comparing against REF_RTT's drained cwnd, and undo_cwnd
	 *    after RTO must not resurrect a stale pre-shrink saved_cwnd.
	 */
	c.phase = CUBO_PHASE_REF_RTT;
	c.saved_cwnd = 300U;
	c.ca_state_prev = CUBO_CA_OPEN;
	(void)cubo_core_ssthresh(&c, &params, 80U, 1250U, 1000U, CUBO_CA_OPEN);
	ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE);
	ASSERT_TRUE((c.flags & CUBO_FLAG_REF_RTT_ABORTED) != 0);

	cubo_core_on_state_change(&c, CUBO_CA_LOSS, 90U);
	ASSERT_TRUE(c.saved_cwnd == 90U);
	ASSERT_TRUE(cubo_core_undo_cwnd(&c, 10U, 85U) == 90U);

	printf("[PASS] test_state_invariants_and_union_isolation\n");
}

static void test_bug_regressions_ecn_undo_wrap_and_union(void)
{
	struct cubo_params params;
	struct cubo_state c;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u32 ss;

	cubo_params_init_defaults(&params);

	/*
	 * 1. Direct ECN -> CWR without calling ssthresh() (ssthresh == INFINITE):
	 *    - In FAST_START: must exit exponential ramp immediately;
	 *    - In ACTIVE_PROBE: must gently bound cwnd instead of inflating to 2^31.
	 */
	cubo_core_init(&c, 1000000ULL, 10000U, 100U, 1460U, 0ULL, &params, NULL);
	memset(&in, 0, sizeof(in));
	in.now_us = 1010000ULL;
	in.delivered = 100U;
	in.prior_delivered = 0U;
	in.rs_delivered = 100U;
	in.rs_interval_us = 10000;
	in.rs_rtt_us = 10000;
	in.acked_sacked = 20U;
	in.srtt_us = 10000U;
	in.mss = 1460U;
	in.cwnd = 100U;
	in.cwnd_clamp = 100000U;
	in.ssthresh = CUBO_INFINITE_SSTHRESH;
	in.packets_in_flight = 100U;
	in.ca_state = CUBO_CA_OPEN;
	in.is_cwnd_limited = 1;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_FAST_START);

	cubo_core_on_state_change(&c, CUBO_CA_CWR, 120U);
	in.now_us += 10000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 100U;
	in.cwnd = 120U;
	in.srtt_us = 16000U;
	in.rs_rtt_us = 16000;
	in.ca_state = CUBO_CA_CWR;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE);
	ASSERT_TRUE(out.cwnd < 120U);

	/* Transition CWR -> RECOVERY in same episode must NOT double-cut cwnd */
	ss = cubo_core_ssthresh(&c, &params, out.cwnd, 1460U, 16000U, CUBO_CA_CWR);
	ASSERT_TRUE(ss == (120U * (100U - params.cong_loss_pct)) / 100U);
	cubo_core_on_state_change(&c, CUBO_CA_OPEN, ss);

	/*
	 * 2. Bottleneck contraction must cap saved_cwnd so a subsequent spurious
	 *    undo_cwnd cannot resurrect a giant pre-collapse window.
	 */
	c.saved_cwnd = 2000U;
	c.stall_rounds = 2U;
	in.ca_state = CUBO_CA_OPEN;
	in.now_us += 10000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 15U;
	in.rs_delivered = 15U;
	in.acked_sacked = 15U;
	in.cwnd = 200U;
	in.packets_in_flight = 150U;
	in.srtt_us = 20000U;
	in.rs_rtt_us = 20000;
	cubo_core_on_ack(&c, &params, &in, &out);
	/* Trigger next round boundary to finalize contraction reset */
	in.now_us += 10000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 15U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.saved_cwnd < 100U);
	ASSERT_TRUE(cubo_core_undo_cwnd(&c, 20U, 25U) <= 50U);

	/*
	 * 3. Union isolation: clearing flat_loss_state while in REF_RTT must NOT
	 *    overwrite ref_rtt_done_ms!
	 */
	c.phase = CUBO_PHASE_REF_RTT;
	c.flat_loss_state = 3U; /* CUBO_FLAT_LOSS_COOLDOWN */
	c.ref_rtt_done_ms = 555555U;
	in.now_us = 500000ULL * 1000ULL;
	in.srtt_us = 25000U;
	in.rs_rtt_us = 25000;
	in.packets_in_flight = 100U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.flat_loss_state == 0U);
	ASSERT_TRUE(c.ref_rtt_done_ms == 555555U);

	/*
	 * 4. 25-day uptime wraparound (> 0x80000000 ms): un-armed probe_done_ms
	 *    must allow immediate probing despite signed bit wraparound.
	 */
	cubo_core_init(&c, 0x90000000ULL * 1000ULL, 10000U, 100U, 1460U, 0ULL,
		       &params, NULL);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = 100000U;
	in.now_us = 0x90000010ULL * 1000ULL;
	in.srtt_us = 10000U;
	in.rs_rtt_us = 10000;
	in.rs_interval_us = 10000;
	in.rs_delivered = 80U;
	in.acked_sacked = 10U;
	in.prior_delivered = 0U;
	in.delivered = 80U;
	in.packets_in_flight = 80U;
	in.ca_state = CUBO_CA_OPEN;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_ACTIVE) != 0);

	printf("[PASS] test_bug_regressions_ecn_undo_wrap_and_union\n");
}

static void test_timely_rtt_calibration_and_cruise_lock(void)
{
	struct cubo_params params;
	struct cubo_state c;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u32 r;

	cubo_params_init_defaults(&params);

	/*
	 * 1. Timely upward route-shift calibration WITHOUT waiting 15 seconds
	 *    and WITHOUT entering 0.75x REF_RTT throughput drop:
	 *    Path shifts cleanly from 20ms to 36ms at normal BDP flight.
	 *    Within ~3s (well before 15s), cubo calibrates min_rtt to 36ms!
	 */
	cubo_core_init(&c, 1000000ULL, 20000U, 175U, 1460U, 0ULL, &params, NULL);
	memset(&in, 0, sizeof(in));
	in.now_us = 1020000ULL;
	in.delivered = 172U;
	in.prior_delivered = 0U;
	in.rs_delivered = 172U;
	in.rs_interval_us = 20000;
	in.rs_rtt_us = 20000;
	in.acked_sacked = 172U;
	in.srtt_us = 20000U;
	in.mss = 1460U;
	in.cwnd = 180U;
	in.cwnd_clamp = 100000U;
	in.ssthresh = CUBO_INFINITE_SSTHRESH;
	in.packets_in_flight = 170U;
	in.ca_state = CUBO_CA_OPEN;
	in.is_cwnd_limited = 1;
	cubo_core_on_ack(&c, &params, &in, &out);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.target_rate = cubo_minmax_get(&c.max_bw);

	/* Advance 2.6 seconds (< 15s!) with steady 36ms route shift, normal BDP flight */
	in.now_us += 2600000ULL;
	for (r = 0U; r < 6U; r++) {
		in.now_us += 36000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += 172U;
		in.rs_delivered = 172U;
		in.rs_interval_us = 20000;
		in.rs_rtt_us = 36000;
		in.srtt_us = 36000U;
		in.packets_in_flight = 310U; /* ~1.0 BDP at new 36ms path */
		in.cwnd = out.cwnd;
		cubo_core_on_ack(&c, &params, &in, &out);
		ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE); /* Never entered REF_RTT! */
	}
	ASSERT_TRUE(c.min_rtt_us == 36000U);

	/*
	 * 2. Knee-seeking cruise_lock: when probing into a full buffer raises RTT
	 *    without increasing delivered rate, cubo engages cruise_lock, stops
	 *    blind probing while maintaining 100% bottleneck rate, and wakes up
	 *    immediately as soon as queue drains flat (capacity expansion)!
	 */
	cubo_core_init(&c, 2000000ULL, 20000U, 180U, 1460U, 0ULL, &params, NULL);
	in.now_us = 2020000ULL;
	in.prior_delivered = 0U;
	in.delivered = 172U;
	in.rs_delivered = 172U;
	in.rs_interval_us = 20000;
	in.rs_rtt_us = 20000;
	in.acked_sacked = 172U;
	in.srtt_us = 20000U;
	in.cwnd = 190U;
	in.packets_in_flight = 172U;
	cubo_core_on_ack(&c, &params, &in, &out);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.probe_rounds = 3U;
	c.target_rate = cubo_minmax_get(&c.max_bw);

	in.now_us += 20000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 172U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_ACTIVE) != 0);

	/* Probe hits buffer knee: RTT rises to 28ms, delivery unchanged -> locks knee! */
	in.now_us += 28000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 172U;
	in.rs_rtt_us = 28000;
	in.srtt_us = 27000U;
	in.packets_in_flight = 220U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.cruise_lock == 1U);
	ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_ACTIVE) == 0U);
	ASSERT_TRUE(c.target_rate == cubo_minmax_get(&c.max_bw));

	/* Stays locked (no blind upward probes) while standing queue lingers (> 1.25x min_rtt = 25ms) */
	for (r = 0U; r < 5U; r++) {
		in.now_us += 27000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += 172U;
		in.rs_rtt_us = 27000;
		in.srtt_us = 27000U;
		in.packets_in_flight = 185U;
		cubo_core_on_ack(&c, &params, &in, &out);
		ASSERT_TRUE(c.cruise_lock == 1U);
		ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_ACTIVE) == 0U);
		ASSERT_TRUE(out.pacing_rate >= cubo_core_bw_bps(&c) * 95ULL / 100ULL);
	}

	/* Queue underflows flat (link expanded!) -> wakes up immediately on the next ACK! */
	in.now_us += 20000ULL;
	in.prior_delivered = in.delivered;
	in.delivered += 172U;
	in.rs_rtt_us = 20000;
	in.srtt_us = 20500U;
	in.packets_in_flight = 170U;
	cubo_core_on_ack(&c, &params, &in, &out);
	ASSERT_TRUE(c.cruise_lock == 0U);
	ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_ACTIVE) != 0);

	printf("[PASS] test_timely_rtt_calibration_and_cruise_lock\n");
}

static void test_wan_recovery(unsigned seed)
{
	const double loss[] = { 0.0, 0.01, 0.03, 0.05 };
	unsigned i;

	for (i = 0; i < sizeof(loss) / sizeof(loss[0]); i++) {
		struct sim_link link = { 18750000ULL, 150000U, 250U, 1460U, loss[i] };
		struct sim_flow f;
		unsigned n, recovered = 0, peak = 0, clamps = 0;
		double avg = 0;

		sim_flow_init(&f, &link);
		for (n = 1; n <= 100; n++) {
			cubo_u32 rtt;
			double rate;

			link.bw_bps = n > 30 && n <= 40 ? 3750000ULL : 18750000ULL;
			rate = sim_step_round(&f, &link, n + seed, NULL, &rtt);
			if (n > 40 && !recovered && rate >= 0.85 * link.bw_bps)
				recovered = n - 40;
			if (f.cwnd == 1000000U)
				clamps++;
			if (n > 70) {
				avg += rate / 30.0;
				if (rtt > peak)
					peak = rtt;
			}
		}
		printf("WAN seed=%u %.0f%%: %.2f Mbps, recovery=%u rounds, peak queue=%u us, clamps=%u\n",
		       seed, loss[i] * 100, avg / 125000, recovered, peak - link.prop_rtt_us, clamps);
		ASSERT_TRUE(recovered && recovered <= 30U);
		ASSERT_TRUE(avg >= 0.90 * link.bw_bps);
		ASSERT_TRUE(peak - link.prop_rtt_us <= 20000U);
		ASSERT_TRUE(clamps == 0U);
	}
}

int main(void)
{
	for (unsigned seed = 0; seed < 1000; seed += 100)
		test_wan_recovery(seed);
	test_minmax_wraparound();
	test_overlapping_delivery_samples();
	test_fast_startup_with_random_loss();
	test_continuous_probe_saturates_bandwidth_expansion();
	test_wan_expansion();
	test_stable_hold_capacity(450U);
	test_stable_hold_capacity(500U);
	test_probe_feedback_and_cwr();
	test_differentiated_loss_and_10gbps_rebound();
	test_persistent_flat_loss_cooldown();
	test_cloud_policer_zero_queue_saturation();
	test_smart_hold_on_deep_buffer();
	test_ref_rtt_and_idle_restart_and_undo();
	test_ref_rtt_abort_and_permanent_rtt_shift();
	test_bottleneck_shrink_shallow_and_deep();
	test_lossy_wan_throughput();
	test_rto_tail_loss_self_healing();
	test_sparse_startup();
	test_startup_handshake_and_pacing_ramp();
	test_competes_with_cubic_flow();
	test_bbr_v1_probe_bw_policer();
	test_low_rtt_policer();
	test_state_invariants_and_union_isolation();
	test_bug_regressions_ecn_undo_wrap_and_union();
	test_timely_rtt_calibration_and_cruise_lock();
	printf("All libcubo tests passed!\n");
	return 0;
}
