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

static void test_small_startup_flight(void)
{
	struct cubo_params p;
	struct cubo_ack_out out;
	struct cubo_ack_in in = {
		.now_us = 1060000, .srtt_us = 60000, .rs_rtt_us = 60000,
		.rs_interval_us = 60000, .mss = 1200, .rs_delivered = 60,
		.acked_sacked = 60, .delivered = 60, .cwnd = 120,
		.packets_in_flight = 60, .is_cwnd_limited = 1,
		.current_pacing_rate = 3600000,
	};
	struct cubo_state start, c;

	cubo_params_init_defaults(&p);
	cubo_core_init(&start, 1000000, in.srtt_us, in.cwnd, in.mss, 0, &p, NULL);
	/* The last flight grew from 30 to 60 deliveries, but lost two packets. */
	start.fast_base_bw = 600000 >> CUBO_BW_SHIFT;
	start.round_bw_hi = 1200000 >> CUBO_BW_SHIFT;
	cubo_minmax_reset(&start.max_bw, 0, start.round_bw_hi);
	start.round_delivered = 60;
	start.round_losses = 2;
	start.samples = 30;
	c = start;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_FAST_START && out.pacing_rate == 1800000);

	/* A plateau ends the grace period, even if there was no second loss. */
	in.prior_delivered = in.delivered;
	in.delivered += 60;
	in.now_us += 60000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase != CUBO_PHASE_FAST_START);

	c = start;
	c.round_losses = 3;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase != CUBO_PHASE_FAST_START);
	c = start;
	c.elevated = c.samples;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase != CUBO_PHASE_FAST_START);
	puts("[PASS] test_small_startup_flight");
}

static void test_sparse_loss_refill(void)
{
	struct cubo_params p;
	struct cubo_state base, c;
	struct cubo_ack_out out;
	struct cubo_ack_in in = {
		.now_us = 1060000, .srtt_us = 60000, .rs_rtt_us = 60000,
		.rs_interval_us = 60000, .mss = 1200, .rs_delivered = 500,
		.acked_sacked = 10, .delivered = 510, .cwnd = 450, .ssthresh = 450,
		.packets_in_flight = 440, .ca_state = CUBO_CA_RECOVERY, .rs_losses = 1,
	};

	cubo_params_init_defaults(&p);
	cubo_core_init(&base, 1000000, in.srtt_us, in.cwnd, in.mss, 0, &p, NULL);
	base.phase = CUBO_PHASE_ACTIVE_PROBE;
	base.next_rtt_delivered = 500;
	base.lossy = 1;
	cubo_minmax_reset(&base.max_bw, 0, 10000000 >> CUBO_BW_SHIFT);
	c = base;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.pacing_rate == 12500000 && out.cwnd == 750);

	c = base;
	c.policer = 1;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.pacing_rate == 10000000 && out.cwnd == 450);
	c = base;
	in.rs_losses = 6;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.pacing_rate == 10000000 && out.cwnd == 450);
	c = base;
	in.rs_losses = 1;
	in.srtt_us = 72000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.pacing_rate == 10000000 && out.cwnd == 450);
	/* Persistent 10% delay shift permits a bounded refill. */
	c = base;
	in.srtt_us = in.rs_rtt_us = 66000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.pacing_rate == 11015625 && out.cwnd == 750);

	c = base;
	c.lossy = 2;
	in.rs_rtt_us = 69001;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.pacing_rate == 10000000 && out.cwnd == 450);
	puts("[PASS] test_sparse_loss_refill");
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
	ASSERT_TRUE(reached && reached <= 16U);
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
		bbr_lost += bbr.lost;
		cubo_low += cubo_rate < (double)link.bw_bps * 0.90;
		bbr_low += bbr_rate < (double)link.bw_bps * 0.90;
	}

	ASSERT_TRUE(bbr_low == sample_rounds / cycle_rounds);
	ASSERT_TRUE(bbr_lost == 1000U);
	ASSERT_TRUE(cubo_low == 0U);
	ASSERT_TRUE(cubo_lost <= 320U);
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

static void test_ecn_undo_and_wrap(void)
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
	ASSERT_TRUE(ss == (120U * (100U - 10U)) / 100U);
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

	/* Late uptime must not prevent the first probe. */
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

	printf("[PASS] test_ecn_undo_and_wrap\n");
}

static void test_probe_watermark_and_jitter(void)
{
	struct cubo_params p;
	struct cubo_state c;
	struct cubo_ack_out out;
	struct cubo_ack_in in = {
		.now_us = 1000000, .srtt_us = 100000, .rs_rtt_us = 100000,
		.rs_interval_us = 100000, .mss = 1200, .rs_delivered = 100,
		.delivered = 100, .acked_sacked = 10, .cwnd = 250,
		.cwnd_clamp = 500, .packets_in_flight = 90,
	};

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, in.now_us, in.srtt_us, in.cwnd, in.mss, 0, &p, NULL);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.flags & CUBO_FLAG_PROBE_ACTIVE);
	ASSERT_TRUE(out.pacing_rate == 1200000ULL * 333 / 256);

	/* A delayed ACK can carry a high rate from before the probe. */
	in.now_us += 50000;
	in.rs_rtt_us = 128000;
	in.rs_delivered = 130;
	in.delivered += 10;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_ACTIVE) && !(c.flags & CUBO_PROBE_OK));
	ASSERT_TRUE(c.min_rtt_us == 100000);
	in.now_us += 50000;
	in.prior_delivered = 100;
	in.delivered += 10;
	in.rs_rtt_us = 100000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.step == 1 && !(c.flags & CUBO_FLAG_PROBE_ACTIVE));

	/* Fresh low-RTT delivery allows the next probe without a full RTT of cruise. */
	in.now_us += 1000;
	in.prior_delivered = in.delivered;
	in.delivered += 10;
	in.max_pacing_rate = 1600000;
	in.cwnd_clamp = 80;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(cubo_core_pacing_gain_q8(&c, &p, in.srtt_us) == 358);
	ASSERT_TRUE(c.probe_delivered == in.delivered && !(c.flags & CUBO_PROBE_OK));
	ASSERT_TRUE(out.pacing_rate == in.max_pacing_rate && out.cwnd == 80);
	in.rs_losses = 1;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(!c.step && !(c.flags & CUBO_FLAG_PROBE_ACTIVE));
	puts("[PASS] test_probe_watermark_and_jitter");
}

static void test_rtt_refresh_and_timeout(void)
{
	struct cubo_params p;
	struct cubo_state c;
	struct cubo_ack_out out;
	struct cubo_ack_in in = {
		.now_us = 1000000, .srtt_us = 100000, .rs_rtt_us = 120000,
		.mss = 1200, .cwnd = 180, .cwnd_clamp = 500,
		.acked_sacked = 1, .packets_in_flight = 1,
	};
	cubo_u64 pace;
	unsigned i;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, in.now_us, in.srtt_us, in.cwnd, in.mss, 0, &p, NULL);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	cubo_minmax_reset(&c.max_bw, 0, 18750);
	for (i = 0; i < 3; i++) {
		cubo_core_on_tx_start(&c, &p, 1, in.mss, 0, 0, &pace);
		ASSERT_TRUE(pace == 1200000);
		in.now_us += 300000;
		in.prior_delivered = in.delivered++;
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(c.min_rtt_us == 100000);
		in.now_us += 120000;
		in.prior_delivered = in.delivered++;
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(c.min_rtt_us == (i == 2 ? 120000U : 100000U));
	}
	in.now_us += 15000000;
	in.packets_in_flight = 160;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE((c.flags & CUBO_SKIM) && out.cwnd > 4);
	in.now_us += 120000;
	cubo_core_on_ack(&c, &p, &in, &out);
	in.now_us += 15000000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_REF_RTT && out.cwnd == 4);
	in.cwnd = out.cwnd;
	in.now_us += 400000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE && out.cwnd >= 180);
	ASSERT_TRUE(c.min_rtt_us == 120000);
	in.rs_rtt_us = 99000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.min_rtt_us == 99000);
	puts("[PASS] test_rtt_refresh_and_timeout");
}

static void test_ecn_drain_pacing(void)
{
	struct cubo_params p;
	struct cubo_state c;
	struct cubo_ack_out out;
	struct cubo_ack_in in = {
		.now_us = 1100000ULL, .srtt_us = 10000, .rs_rtt_us = 10000,
		.mss = 1250, .cwnd = 32, .cwnd_clamp = 100000,
		.ssthresh = CUBO_INFINITE_SSTHRESH, .is_cwnd_limited = 1,
		.acked_sacked = 2, .packets_in_flight = 30, .ca_state = CUBO_CA_CWR,
	};
	cubo_u64 drain_rate;
	cubo_u32 cap;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, 1000000ULL, 10000, 32, in.mss, 0, &p, NULL);
	cubo_core_on_state_change(&c, CUBO_CA_CWR, in.cwnd);

	/* The previous phase is older than two RTTs. Drain starts on this ACK. */
	in.delivered = in.rs_delivered = 2;
	in.rs_interval_us = 10000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_DRAIN);
	ASSERT_TRUE(out.cwnd == 28);
	cap = cubo_minmax_get(&c.max_bw) * 9U / 10U;
	drain_rate = out.pacing_rate;
	ASSERT_TRUE(cap && c.target_rate == cap);
	ASSERT_TRUE(drain_rate > 1 && drain_rate < ((cubo_u64)cap << CUBO_BW_SHIFT));

	/* More ACKs from that flight must not compound the drain gain. */
	for (unsigned i = 0; i < 4; i++) {
		in.now_us += 200;
		in.delivered += 2;
		in.rs_delivered += 2;
		in.rs_interval_us += 200;
		in.packets_in_flight -= 2;
		in.cwnd = out.cwnd;
		in.current_pacing_rate = out.pacing_rate;
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(c.phase == CUBO_PHASE_DRAIN);
		ASSERT_TRUE(c.target_rate == cap && out.pacing_rate == drain_rate);
		ASSERT_TRUE(out.cwnd == 28);
	}

	in.now_us += 200;
	in.delivered += 2;
	in.packets_in_flight = 2;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE);
	ASSERT_TRUE(out.pacing_rate > drain_rate);

	/* A CE without a delivery sample must not collapse pacing to 1 B/s. */
	cubo_core_init(&c, 2000000ULL, 10000, 32, in.mss, 0, &p, NULL);
	in.now_us = 2100000ULL;
	in.cwnd = 32;
	in.packets_in_flight = 30;
	in.current_pacing_rate = 4000000;
	in.rs_interval_us = -1;
	in.delivered = 2;
	in.rs_delivered = 0;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_DRAIN && !c.target_rate);
	ASSERT_TRUE(out.pacing_rate == in.current_pacing_rate);
	in.now_us += 1000;
	in.delivered = in.rs_delivered = 4;
	in.rs_interval_us = 10000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.target_rate && out.pacing_rate > 1);

	/* With excess flight, the timeout is relative to the CE, not init. */
	in.now_us = 2119999ULL;
	in.delivered += 2;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_DRAIN);
	in.now_us++;
	in.delivered += 2;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.phase == CUBO_PHASE_ACTIVE_PROBE);
	puts("[PASS] test_ecn_drain_pacing");
}

static void test_rtt_shift_under_random_loss(void)
{
	/* 1. Closed-loop 100 Mbps path shifts 101ms -> 121ms under 1% random loss. */
	for (unsigned seed = 0; seed < 10U; seed++) {
		struct sim_link link = {
			.bw_bps = 12500000ULL,
			.prop_rtt_us = 101000U,
			.buffer_pkts = 1000U,
			.mss = 1460U,
			.random_loss = 0.01,
		};
		struct sim_flow f;
		double mid_avg = 0.0, late_avg = 0.0;
		cubo_u32 max_rtt = 0U;

		sim_flow_init(&f, &link);
		for (unsigned r = 1; r <= 360U; r++) {
			cubo_u32 rtt_us = 0U;
			double thr;

			if (r == 30U)
				link.prop_rtt_us = 121000U;
			thr = sim_step_round(&f, &link, r + seed * 1000U, NULL, &rtt_us);
			if (r >= 60U && r < 260U)
				mid_avg += thr / 200.0;
			if (r >= 260U) {
				late_avg += thr / 101.0;
				if (rtt_us > max_rtt)
					max_rtt = rtt_us;
			}
		}
		ASSERT_TRUE(f.ca.min_rtt_us >= 121000U && f.ca.min_rtt_us <= 124000U);
		ASSERT_TRUE(mid_avg >= (double)link.bw_bps * 0.90);
		ASSERT_TRUE(late_avg >= (double)link.bw_bps * 0.92);
		ASSERT_TRUE(max_rtt <= link.prop_rtt_us + 35000U);
	}

	/* 2. Severe congestion (>=2% loss / CWR) must still block upward shift and recovery probe. */
	{
		struct cubo_params p;
		struct cubo_state c;
		struct cubo_ack_out out;
		struct cubo_ack_in in = {
			.now_us = 1200000ULL, .srtt_us = 121000U, .rs_rtt_us = 121000,
			.rs_interval_us = 121000, .mss = 1200U, .rs_delivered = 500U,
			.acked_sacked = 10U, .delivered = 510U, .cwnd = 800U, .ssthresh = 800U,
			.packets_in_flight = 700U, .ca_state = CUBO_CA_RECOVERY,
		};

		cubo_params_init_defaults(&p);
		cubo_core_init(&c, 1000000ULL, 101000U, 800U, 1200U, 0ULL, &p, NULL);
		c.phase = CUBO_PHASE_ACTIVE_PROBE;
		c.queued = 2U;
		c.candidates = 2U;
		c.candidate_us = 121000U;
		c.next_rtt_delivered = 510U;
		c.flags |= CUBO_WAIT | CUBO_MEASURE;
		c.measure_delivered = 400U;
		c.round_delivered = 100U;
		c.round_losses = 3U; /* >= 2% severe loss */
		cubo_minmax_reset(&c.max_bw, 0U, 10000000U >> CUBO_BW_SHIFT);

		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(c.min_rtt_us == 101000U);
		ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));
		ASSERT_TRUE(!(c.flags & CUBO_MEASURE) || c.candidates == 0U);
	}
	puts("[PASS] test_rtt_shift_under_random_loss");
}

static void test_recovery_probe_duration(void)
{
	struct cubo_params p;
	struct cubo_state c, next;
	struct cubo_ack_out out;
	struct cubo_ack_in in = {
		.now_us = 1100000, .srtt_us = 120000, .rs_rtt_us = 125000,
		.rs_interval_us = 100000, .mss = 1250, .rs_delivered = 800,
		.acked_sacked = 2, .delivered = 802, .cwnd = 800, .ssthresh = 800,
		.packets_in_flight = 798, .ca_state = CUBO_CA_RECOVERY,
	};
	unsigned int i;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, 1000000, 100000, in.cwnd, in.mss, 0, &p, NULL);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	c.flags |= CUBO_WAIT;
	c.wait_rounds = 1;
	c.queued = 1;
	c.next_rtt_delivered = 800;
	cubo_minmax_reset(&c.max_bw, 0, 12500000 >> CUBO_BW_SHIFT);
	for (i = 0; i < 100; i++) {
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(c.flags & CUBO_FLAG_PROBE_ACTIVE);
		ASSERT_TRUE(out.pacing_rate == ((12500000ULL >> CUBO_BW_SHIFT)
					       << CUBO_BW_SHIFT) * 294 / 256);
		in.cwnd = out.cwnd;
		in.delivered += 2;
		in.now_us += 1000;
	}
	for (i = 0; i < 8; i++) {
		struct cubo_ack_in ack = in;

		next = c;
		if (i)
			ack.now_us--;
		switch (i) {
		case 1: ack.rs_losses = 1; break;
		case 2: ack.ca_state = CUBO_CA_CWR; break;
		case 3: ack.ca_state = CUBO_CA_LOSS; break;
		case 4: ack.is_app_limited = true; break;
		case 5: ack.is_rwnd_limited = true; break;
		case 6: ack.ca_state = CUBO_CA_OPEN; break;
		case 7: next.flags |= CUBO_FLAG_IDLE_RESTART; break;
		}
		cubo_core_on_ack(&next, &p, &ack, &out);
		ASSERT_TRUE(!(next.flags & CUBO_FLAG_PROBE_ACTIVE));
	}
	puts("[PASS] test_recovery_probe_duration");
}

static void test_no_slowdown_under_recovery_and_rtt_shift(void)
{
	struct cubo_params p;
	struct cubo_state c;
	struct cubo_ack_out out;

	cubo_params_init_defaults(&p);

	/*
	 * 1. Stale saved_cwnd in continuous recovery must not collapse cwnd,
	 *    while CWR and active contraction must still cut without a BDP floor.
	 */
	cubo_core_init(&c, 1000000ULL, 100000U, 20U, 1460U, 0ULL, &p, NULL);
	c.phase = CUBO_PHASE_ACTIVE_PROBE;
	cubo_minmax_reset(&c.max_bw, 0U, 12500000U >> CUBO_BW_SHIFT);
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, 20U, 1460U, 100000U, CUBO_CA_RECOVERY) == 20U);
	ASSERT_TRUE(!(c.flags & CUBO_FLAG_EPISODE_CUT));
	/* After cwnd grows to 1200 in recovery, a delayed RTT shift must cut from 1200, not 20. */
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, 1200U, 1460U, 121000U, CUBO_CA_RECOVERY) == 1080U);
	/* Same episode does not double-cut, and non-contracting recovery respects BDP floor. */
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, 1080U, 1460U, 121000U, CUBO_CA_RECOVERY) == 1080U);
	c.flags &= ~CUBO_FLAG_EPISODE_CUT;
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, 900U, 1460U, 121000U, CUBO_CA_RECOVERY) == 900U);
	/* Must-backoff boundary: ECN/CWR and active contraction still cut by 10%. */
	c.flags &= ~CUBO_FLAG_EPISODE_CUT;
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, 900U, 1460U, 121000U, CUBO_CA_CWR) == 810U);
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, 810U, 1460U, 121000U, CUBO_CA_CWR) == 810U);
	c.flags &= ~CUBO_FLAG_EPISODE_CUT;
	c.shrink_bw = 6000000U >> CUBO_BW_SHIFT;
	ASSERT_TRUE(cubo_core_ssthresh(&c, &p, 900U, 1460U, 121000U, CUBO_CA_RECOVERY) == 810U);

	/*
	 * 2. Self-throttled CUBO_RESTRICTED echo must not trigger ping-pong
	 *    contraction, whereas two genuine unthrottled low rounds still shrink.
	 */
	{
		struct cubo_ack_in in = {
			.now_us = 1100000ULL, .srtt_us = 121000U, .rs_rtt_us = 121000,
			.rs_interval_us = 100000, .mss = 1250U, .rs_delivered = 400U,
			.acked_sacked = 400U, .delivered = 400U, .prior_delivered = 0U,
			.cwnd = 1200U, .cwnd_clamp = 100000U, .ssthresh = CUBO_INFINITE_SSTHRESH,
			.packets_in_flight = 800U, .ca_state = CUBO_CA_OPEN, .is_cwnd_limited = 1,
		};

		cubo_core_init(&c, 1000000ULL, 100000U, 1200U, in.mss, 0ULL, &p, NULL);
		c.phase = CUBO_PHASE_ACTIVE_PROBE;
		c.queued = 2U;
		cubo_minmax_reset(&c.max_bw, 0U, 10000000U >> CUBO_BW_SHIFT);

		/* Round 1: brief dip to 50% (5M vs 10M) arms shrink_bw & CUBO_RESTRICTED. */
		cubo_core_on_ack(&c, &p, &in, &out);
		in.now_us += 100000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += 800U;
		in.rs_delivered = 800U;
		in.acked_sacked = 800U;
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE((c.flags & CUBO_RESTRICTED) && c.rate_capped == 2U);

		/* Round 2: in-flight full-rate round (10M) arrives and clears restriction. */
		in.now_us += 100000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += 400U;
		in.rs_delivered = 400U;
		in.acked_sacked = 400U;
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(!(c.flags & CUBO_RESTRICTED) && !c.shrink_bw);

		/* Round 3: 1-RTT delayed echo of our own 5M throttle arrives; must not re-lock! */
		in.now_us += 100000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += 800U;
		in.rs_delivered = 800U;
		in.acked_sacked = 800U;
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(!(c.flags & CUBO_RESTRICTED) && !c.shrink_bw);
		ASSERT_TRUE(cubo_core_bw_bps(&c) == 10000000ULL);

		/* Must-backoff boundary: two genuine unthrottled 5M rounds still shrink max_bw. */
		in.now_us += 100000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += 400U;
		in.rs_delivered = 400U;
		in.acked_sacked = 400U;
		cubo_core_on_ack(&c, &p, &in, &out); /* finishes 800-pkt round, rate_capped -> 0 */
		in.now_us += 100000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += 400U;
		cubo_core_on_ack(&c, &p, &in, &out); /* finishes 1st low round -> shrink_bw */
		ASSERT_TRUE(c.shrink_bw != 0U);
		in.now_us += 100000ULL;
		in.prior_delivered = in.delivered;
		in.delivered += 400U;
		cubo_core_on_ack(&c, &p, &in, &out); /* finishes 2nd low round -> resets max_bw */
		ASSERT_TRUE(!c.shrink_bw && !(c.flags & CUBO_RESTRICTED));
		ASSERT_TRUE(cubo_core_bw_bps(&c) <= 5100000ULL);
	}

	/*
	 * 3. Must-backoff boundaries for recovery_probe: deep queue (> 1.5x min_rtt)
	 *    and policer paths must not trigger recovery_probe.
	 */
	{
		struct cubo_ack_in in = {
			.now_us = 1500000ULL, .srtt_us = 160000U, .rs_rtt_us = 160000,
			.rs_interval_us = 100000, .mss = 1250U, .rs_delivered = 700U,
			.acked_sacked = 10U, .delivered = 710U, .cwnd = 1000U, .ssthresh = 1000U,
			.packets_in_flight = 900U, .ca_state = CUBO_CA_RECOVERY,
		};

		cubo_core_init(&c, 1000000ULL, 100000U, 1000U, in.mss, 0ULL, &p, NULL);
		c.phase = CUBO_PHASE_ACTIVE_PROBE;
		c.flags |= CUBO_WAIT;
		c.wait_rounds = 1U;
		c.queued = 2U;
		c.next_rtt_delivered = 710U;
		cubo_minmax_reset(&c.max_bw, 0U, 12500000U >> CUBO_BW_SHIFT);
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));

		in.srtt_us = 120000U;
		in.rs_rtt_us = 120000;
		c.policer = 1U;
		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));
	}

	/*
	 * 4. Long-run closed-loop check: +12% (dead zone) and +24% elevated RTT
	 *    under 1% and 2% random loss with periodic dips (keeping min_rtt=50ms)
	 *    must sustain >= 94% utilization without decaying over time.
	 */
	{
		const struct {
			cubo_u32 elevated_us;
			double   loss;
		} cases[3] = {
			{ 6000U, 0.01 },
			{ 12000U, 0.01 },
			{ 12000U, 0.02 },
		};
		for (unsigned idx = 0; idx < 3U; idx++) {
			struct sim_link link = {
				.bw_bps = 12500000ULL,
				.prop_rtt_us = 50000U,
				.buffer_pkts = 500U,
				.mss = 1460U,
				.random_loss = cases[idx].loss,
			};
			struct sim_flow f;
			double early_avg = 0.0, late_avg = 0.0;

			sim_flow_init(&f, &link);
			for (unsigned r = 1; r <= 400U; r++) {
				double thr;

				link.prop_rtt_us = (r >= 30U && (r % 50U) != 0U) ?
					(50000U + cases[idx].elevated_us) : 50000U;
				thr = sim_step_round(&f, &link, r + idx * 500U, NULL, NULL);
				if (r >= 100U && r < 200U)
					early_avg += thr / 100.0;
				if (r >= 300U)
					late_avg += thr / 101.0;
			}
			ASSERT_TRUE(early_avg >= (double)link.bw_bps * 0.94);
			ASSERT_TRUE(late_avg >= (double)link.bw_bps * 0.94);
			ASSERT_TRUE(late_avg >= early_avg * 0.96);
		}
	}

	puts("[PASS] test_no_slowdown_under_recovery_and_rtt_shift");
}

/*
 * Packet-level event-driven Linux TCP simulator:
 * eliminates round-simulator blind spots (stateless queue, inflight reset to 0,
 * and zero-cost retransmissions) by modeling a persistent FIFO bottleneck,
 * continuous in-flight pacing, retransmissions consuming pacing budget, and
 * Linux tcp_rate.c interval_us = max(snd_us, ack_us).
 */
struct pkt_sim_slot {
	cubo_u32 seq;
	cubo_u64 tx_us;
	cubo_u64 first_tx_us;
	cubo_u32 prior_delivered;
	cubo_u64 prior_deliv_us;
	cubo_u64 ack_us;
	cubo_u8  lost;
	cubo_u8  retrans;
	cubo_u8  acked;
};

#define PKT_SIM_RING_SZ 32768U
static struct pkt_sim_slot pkt_sim_ring[PKT_SIM_RING_SZ];

static cubo_u32 pkt_sim_hash(cubo_u32 a, cubo_u32 b)
{
	cubo_u32 h = a * 747796405U + b * 2891336453U + 1U;

	h ^= h >> 16;
	h *= 0x7feb352dU;
	h ^= h >> 15;
	return h;
}

static void run_packet_level_case(const char *label, cubo_u64 bw_bps,
				  cubo_u32 prop_rtt_us, cubo_u32 extra_rtt_us,
				  double busy_s, double quiet_s,
				  double shift_at_s, cubo_u32 buf_pkts,
				  double loss_p, double duration_s,
				  double min_steady_frac, double min_ratio_last_first,
				  cubo_u32 max_srtt_us, cubo_u32 expect_min_rtt_lo,
				  cubo_u32 expect_min_rtt_hi)
{
	struct cubo_state ca;
	struct cubo_params params;
	const cubo_u32 mss = 1460U;
	cubo_u64 start_us = 1000000ULL;
	cubo_u64 now_us = start_us;
	cubo_u64 end_us = start_us + (cubo_u64)(duration_s * 1e6);
	cubo_u64 shift_us = start_us + (cubo_u64)(shift_at_s * 1e6);
	cubo_u64 period_us = (cubo_u64)((busy_s + quiet_s) * 1e6);
	cubo_u64 quiet_us = (cubo_u64)(quiet_s * 1e6);
	cubo_u64 pace = 0ULL;
	cubo_u32 cwnd = 10U;
	cubo_u32 ssthresh = CUBO_INFINITE_SSTHRESH;
	cubo_u32 srtt_us = prop_rtt_us;
	cubo_u32 peak_srtt_us = prop_rtt_us;
	cubo_u8 ca_state = CUBO_CA_OPEN;

	cubo_u32 next_seq = 1U, head_seq = 1U, high_seq = 0U;
	cubo_u32 delivered = 0U, inflight = 0U, retrans_needed = 0U;
	cubo_u64 delivered_mstamp = now_us, first_tx_mstamp = now_us;
	cubo_u64 next_tx_us = now_us, bottleneck_free_us = now_us;
	double pkt_ser_us = (double)mss * 1e6 / (double)bw_bps;
	cubo_u64 max_q_us = (cubo_u64)((double)buf_pkts * pkt_ser_us);

	cubo_u64 seg_bytes[5] = { 0 };
	cubo_u64 seg_dur = (end_us - start_us) / 5ULL;
	double seg_mbps[5];
	double cap_mbps = (double)bw_bps * 8.0 / 1e6;
	double min_steady = 1e9;
	int i;

	cubo_params_init_defaults(&params);
	cubo_core_init(&ca, now_us, srtt_us, cwnd, mss, 0ULL, &params, &pace);

	while (now_us < end_us) {
		cubo_u64 next_ack_us = ~0ULL;
		cubo_u32 s;

		for (s = head_seq; s < next_seq && s - head_seq <= 4096U; s++) {
			struct pkt_sim_slot *pk = &pkt_sim_ring[s & (PKT_SIM_RING_SZ - 1U)];

			if (!pk->acked && pk->ack_us < next_ack_us)
				next_ack_us = pk->ack_us;
		}

		if (inflight < cwnd && (next_seq - head_seq) < (PKT_SIM_RING_SZ - 16U) &&
		    next_tx_us <= next_ack_us) {
			struct pkt_sim_slot *pk = &pkt_sim_ring[next_seq & (PKT_SIM_RING_SZ - 1U)];
			cubo_u32 cur_prop = prop_rtt_us;
			cubo_u64 gap;

			now_us = next_tx_us;
			if (inflight == 0U) {
				first_tx_mstamp = now_us;
				delivered_mstamp = now_us;
			}
			pk->seq = next_seq;
			pk->tx_us = now_us;
			pk->first_tx_us = first_tx_mstamp;
			pk->prior_delivered = delivered;
			pk->prior_deliv_us = delivered_mstamp;
			pk->acked = 0;
			pk->lost = 0;
			pk->retrans = retrans_needed > 0U ? 1 : 0;
			if (retrans_needed > 0U)
				retrans_needed--;

			if (period_us > 0ULL) {
				cubo_u64 phase_t = (now_us - start_us) % period_us;
				if (phase_t >= quiet_us)
					cur_prop += extra_rtt_us;
			} else if (now_us >= shift_us) {
				cur_prop += extra_rtt_us;
			}

			if (bottleneck_free_us < now_us)
				bottleneck_free_us = now_us;
			if (bottleneck_free_us - now_us > max_q_us) {
				pk->lost = 1;
				pk->ack_us = now_us + srtt_us + (cubo_u64)(3.0 * pkt_ser_us);
			} else {
				bottleneck_free_us += (cubo_u64)(pkt_ser_us + 0.5);
				if (loss_p > 0.0 &&
				    (pkt_sim_hash(next_seq, 777U) % 1000000U) <
				    (cubo_u32)(loss_p * 1000000.0 + 0.5)) {
					pk->lost = 1;
					pk->ack_us = bottleneck_free_us + cur_prop +
						(cubo_u64)(3.0 * pkt_ser_us);
				} else {
					pk->ack_us = bottleneck_free_us + cur_prop;
				}
			}

			next_seq++;
			inflight++;
			gap = (cubo_u64)((double)mss * 1e6 / (double)(pace > 0ULL ? pace : 1ULL));
			next_tx_us = now_us + (gap > 0ULL ? gap : 1ULL);
		} else if (next_ack_us != ~0ULL) {
			cubo_u32 acked_cnt = 0U, lost_cnt = 0U;
			cubo_u32 last_prior_deliv = delivered;
			cubo_u64 last_prior_us = delivered_mstamp;
			cubo_u64 last_tx_us = next_ack_us, last_first_tx_us = next_ack_us;
			cubo_s32 sample_rtt = -1;
			cubo_u64 cutoff = next_ack_us + (cubo_u64)pkt_ser_us;
			struct cubo_ack_in in;
			struct cubo_ack_out out;

			now_us = next_ack_us;
			for (s = head_seq; s < next_seq && s - head_seq <= 4096U; s++) {
				struct pkt_sim_slot *pk = &pkt_sim_ring[s & (PKT_SIM_RING_SZ - 1U)];

				if (pk->acked || pk->ack_us > cutoff)
					continue;
				if (pk->ack_us > now_us)
					now_us = pk->ack_us;
				pk->acked = 1;
				if (inflight > 0U)
					inflight--;
				if (pk->lost) {
					lost_cnt++;
					retrans_needed++;
				} else {
					acked_cnt++;
					delivered++;
					delivered_mstamp = now_us;
					first_tx_mstamp = pk->tx_us;
					last_prior_deliv = pk->prior_delivered;
					last_prior_us = pk->prior_deliv_us;
					last_tx_us = pk->tx_us;
					last_first_tx_us = pk->first_tx_us;
					if (!pk->retrans) {
						int b = (int)((now_us - start_us) / seg_dur);
						sample_rtt = (cubo_s32)(now_us - pk->tx_us);
						if (b >= 0 && b < 5)
							seg_bytes[b] += mss;
					}
				}
			}
			while (head_seq < next_seq &&
			       pkt_sim_ring[head_seq & (PKT_SIM_RING_SZ - 1U)].acked)
				head_seq++;

			if (sample_rtt > 0) {
				srtt_us = (srtt_us * 7U + (cubo_u32)sample_rtt) / 8U;
				if (now_us >= start_us + seg_dur && srtt_us > peak_srtt_us)
					peak_srtt_us = srtt_us;
			}

			if (lost_cnt > 0U) {
				if (ca_state != CUBO_CA_RECOVERY) {
					ssthresh = cubo_core_ssthresh(&ca, &params, cwnd,
								      mss, srtt_us, ca_state);
					cubo_core_on_state_change(&ca, CUBO_CA_RECOVERY, cwnd);
					ca_state = CUBO_CA_RECOVERY;
					high_seq = next_seq;
				}
			} else if (ca_state == CUBO_CA_RECOVERY && head_seq >= high_seq) {
				cubo_core_on_state_change(&ca, CUBO_CA_OPEN, cwnd);
				ca_state = CUBO_CA_OPEN;
			}

			memset(&in, 0, sizeof(in));
			in.now_us = now_us;
			in.current_pacing_rate = pace;
			in.delivered = delivered;
			in.prior_delivered = last_prior_deliv;
			if (acked_cnt > 0U) {
				cubo_u64 ack_us = now_us - last_prior_us;
				cubo_u64 snd_us = last_tx_us >= last_first_tx_us ?
					(last_tx_us - last_first_tx_us) : 0ULL;
				cubo_u64 iv = snd_us > ack_us ? snd_us : ack_us;

				in.rs_delivered = delivered - last_prior_deliv;
				in.rs_interval_us = iv > 0ULL ? (cubo_s32)iv : -1;
			} else {
				in.rs_interval_us = -1;
			}
			in.rs_rtt_us = sample_rtt;
			in.rs_losses = (cubo_s32)lost_cnt;
			in.acked_sacked = acked_cnt;
			in.srtt_us = srtt_us;
			in.mss = mss;
			in.cwnd = cwnd;
			in.cwnd_clamp = 1000000U;
			in.ssthresh = ssthresh;
			in.packets_in_flight = inflight;
			in.ca_state = ca_state;
			in.is_cwnd_limited = (inflight + acked_cnt >= cwnd) ? 1 : 0;

			cubo_core_on_ack(&ca, &params, &in, &out);
			cwnd = out.cwnd;
			pace = out.pacing_rate;
			if (next_tx_us < now_us)
				next_tx_us = now_us;
		} else {
			break;
		}
	}

	for (i = 0; i < 5; i++) {
		seg_mbps[i] = (double)seg_bytes[i] * 8.0 / (double)seg_dur;
		if (i >= 1 && seg_mbps[i] < min_steady)
			min_steady = seg_mbps[i];
	}

	printf("[PASS] pkt_sim %s (seg=%.1f/%.1f/%.1f/%.1f/%.1f Mbps, peak_srtt=%.1f ms, min_rtt=%.1f ms)\n",
	       label, seg_mbps[0], seg_mbps[1], seg_mbps[2], seg_mbps[3], seg_mbps[4],
	       (double)peak_srtt_us / 1000.0, (double)ca.min_rtt_us / 1000.0);

	ASSERT_TRUE(min_steady >= cap_mbps * min_steady_frac);
	ASSERT_TRUE(seg_mbps[4] >= seg_mbps[1] * min_ratio_last_first);
	ASSERT_TRUE(peak_srtt_us <= max_srtt_us);
	if (expect_min_rtt_lo > 0U)
		ASSERT_TRUE(ca.min_rtt_us >= expect_min_rtt_lo &&
			    ca.min_rtt_us <= expect_min_rtt_hi);
}

static void test_packet_level_no_slowdown(void)
{
	/* Busy/quiet RTT wave (25s +12ms / 1s dip to 50ms) across 0%, 1%, 2% loss over 60s. */
	run_packet_level_case("50ms+12ms_wave/0%", 12500000ULL, 50000U, 12000U,
			      25.0, 1.0, 0.0, 500U, 0.0, 60.0,
			      0.94, 0.96, 130000U, 0U, 0U);
	run_packet_level_case("50ms+12ms_wave/1%", 12500000ULL, 50000U, 12000U,
			      25.0, 1.0, 0.0, 500U, 0.01, 60.0,
			      0.92, 0.95, 130000U, 0U, 0U);
	run_packet_level_case("50ms+12ms_wave/2%", 12500000ULL, 50000U, 12000U,
			      25.0, 1.0, 0.0, 500U, 0.02, 60.0,
			      0.88, 0.94, 130000U, 0U, 0U);
	/* Permanent 100ms -> 125ms path RTT shift at t=5s under 1% random loss over 60s. */
	run_packet_level_case("100->125ms_shift/1%", 12500000ULL, 100000U, 25000U,
			      0.0, 0.0, 5.0, 500U, 0.01, 60.0,
			      0.87, 0.96, 165000U, 124000U, 128000U);
}

static void test_recovery_policy_grid_invariants(void)
{
	/*
	 * Scan (rtt_ratio, congestion_mode) in continuous-inflight RECOVERY to
	 * ensure zero dead zones in sparse loss (100%..145% RTT) and strict
	 * backoff on deep queues (>150% RTT), >=2% loss, CWR, LOSS, policer,
	 * and active contraction.
	 */
	static const cubo_u32 allow_pct[] = {
		100U, 104U, 108U, 110U, 112U, 114U, 116U, 120U, 125U, 135U, 145U
	};
	static const cubo_u32 deep_pct[] = { 155U, 175U, 200U, 300U };
	static const cubo_u32 backoff_pct[] = { 106U, 112U, 125U };
	struct cubo_params p;
	const cubo_u64 bw_bps = 10000000ULL;
	const cubo_u32 bw_64 = (cubo_u32)(bw_bps >> CUBO_BW_SHIFT);
	const cubo_u32 min_rtt = 100000U;
	size_t i;

	cubo_params_init_defaults(&p);

	/* 1. Sparse loss (< 2%) across 100%..145% RTT must never stall at <= 1.0x. */
	for (i = 0; i < sizeof(allow_pct) / sizeof(allow_pct[0]); i++) {
		cubo_u32 rtt = min_rtt * allow_pct[i] / 100U;
		struct cubo_state c;
		struct cubo_ack_out out;
		struct cubo_ack_in in = {
			.now_us = 1500000ULL, .srtt_us = rtt, .rs_rtt_us = (cubo_s32)rtt,
			.rs_interval_us = (cubo_s32)min_rtt, .mss = 1250U,
			.rs_delivered = 784U, /* 9.8 MB/s = 98% of bw */
			.acked_sacked = 10U, .delivered = 810U,
			.cwnd = 1000U, .ssthresh = 1000U,
			.packets_in_flight = 960U, /* 1.2x BDP continuous flight */
			.ca_state = CUBO_CA_RECOVERY,
		};

		cubo_core_init(&c, 1000000ULL, min_rtt, 1000U, in.mss, 0ULL, &p, NULL);
		c.phase = CUBO_PHASE_ACTIVE_PROBE;
		c.flags |= CUBO_WAIT;
		c.wait_rounds = 4U;
		c.next_rtt_delivered = 810U;
		c.lossy = allow_pct[i] <= 115U ? 2U : 0U;
		c.queued = allow_pct[i] > 115U ? 2U : 0U;
		c.round_delivered = 400U;
		c.round_losses = 4U; /* 1% sparse loss */
		cubo_minmax_reset(&c.max_bw, 0U, bw_64);

		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(out.pacing_rate > ((cubo_u64)bw_64 << CUBO_BW_SHIFT));
	}

	/* 2. Deep queue (> 150% min_rtt) must block speculative recovery_probe. */
	for (i = 0; i < sizeof(deep_pct) / sizeof(deep_pct[0]); i++) {
		cubo_u32 rtt = min_rtt * deep_pct[i] / 100U;
		struct cubo_state c;
		struct cubo_ack_out out;
		struct cubo_ack_in in = {
			.now_us = 1500000ULL, .srtt_us = rtt, .rs_rtt_us = (cubo_s32)rtt,
			.rs_interval_us = (cubo_s32)min_rtt, .mss = 1250U,
			.rs_delivered = 784U, .acked_sacked = 10U, .delivered = 810U,
			.cwnd = 1000U, .ssthresh = 1000U, .packets_in_flight = 960U,
			.ca_state = CUBO_CA_RECOVERY,
		};

		cubo_core_init(&c, 1000000ULL, min_rtt, 1000U, in.mss, 0ULL, &p, NULL);
		c.phase = CUBO_PHASE_ACTIVE_PROBE;
		c.flags |= CUBO_WAIT;
		c.wait_rounds = 1U;
		c.next_rtt_delivered = 810U;
		c.queued = 2U;
		c.round_delivered = 400U;
		c.round_losses = 4U;
		cubo_minmax_reset(&c.max_bw, 0U, bw_64);

		cubo_core_on_ack(&c, &p, &in, &out);
		ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));
		ASSERT_TRUE(out.pacing_rate <= ((cubo_u64)bw_64 << CUBO_BW_SHIFT));
	}

	/* 3. Severe loss (>=2%), CWR, LOSS, policer (>5% RTT), shrink_bw must back off. */
	for (i = 0; i < sizeof(backoff_pct) / sizeof(backoff_pct[0]); i++) {
		cubo_u32 rtt = min_rtt * backoff_pct[i] / 100U;
		unsigned mode;

		for (mode = 0U; mode < 5U; mode++) {
			struct cubo_state c;
			struct cubo_ack_out out;
			struct cubo_ack_in in = {
				.now_us = 1500000ULL, .srtt_us = rtt, .rs_rtt_us = (cubo_s32)rtt,
				.rs_interval_us = (cubo_s32)min_rtt, .mss = 1250U,
				.rs_delivered = 784U, .acked_sacked = 10U, .delivered = 810U,
				.cwnd = 1000U, .ssthresh = 1000U, .packets_in_flight = 960U,
				.ca_state = CUBO_CA_RECOVERY,
			};

			cubo_core_init(&c, 1000000ULL, min_rtt, 1000U, in.mss, 0ULL, &p, NULL);
			c.phase = CUBO_PHASE_ACTIVE_PROBE;
			c.flags |= CUBO_WAIT;
			c.wait_rounds = 1U;
			c.next_rtt_delivered = 810U;
			c.queued = backoff_pct[i] > 115U ? 2U : 0U;
			c.lossy = backoff_pct[i] <= 115U ? 1U : 0U;
			c.round_delivered = 400U;
			c.round_losses = 4U;
			cubo_minmax_reset(&c.max_bw, 0U, bw_64);

			switch (mode) {
			case 0U: c.round_losses = 10U; break; /* 2.5% >= 2% severe loss */
			case 1U: in.ca_state = CUBO_CA_CWR; break;
			case 2U: in.ca_state = CUBO_CA_LOSS; break;
			case 3U: c.policer = 1U; break;
			case 4U: c.shrink_bw = bw_64 / 2U; break;
			}

			cubo_core_on_ack(&c, &p, &in, &out);
			ASSERT_TRUE(!(c.flags & CUBO_FLAG_PROBE_ACTIVE));
			ASSERT_TRUE(out.pacing_rate <= ((cubo_u64)bw_64 << CUBO_BW_SHIFT));
		}
	}

	puts("[PASS] test_recovery_policy_grid_invariants");
}

int main(void)
{
	for (unsigned seed = 0; seed < 1000; seed += 100)
		test_wan_recovery(seed);
	test_probe_watermark_and_jitter();
	test_rtt_refresh_and_timeout();
	test_ecn_drain_pacing();
	test_ecn_undo_and_wrap();
	test_minmax_wraparound();
	test_overlapping_delivery_samples();
	test_fast_startup_with_random_loss();
	test_small_startup_flight();
	test_sparse_loss_refill();
	test_recovery_probe_duration();
	test_continuous_probe_saturates_bandwidth_expansion();
	test_wan_expansion();
	test_stable_hold_capacity(450U);
	test_stable_hold_capacity(500U);
	test_cloud_policer_zero_queue_saturation();
	test_smart_hold_on_deep_buffer();
	test_bottleneck_shrink_shallow_and_deep();
	test_lossy_wan_throughput();
	test_rto_tail_loss_self_healing();
	test_sparse_startup();
	test_startup_handshake_and_pacing_ramp();
	test_competes_with_cubic_flow();
	test_bbr_v1_probe_bw_policer();
	test_low_rtt_policer();
	test_rtt_shift_under_random_loss();
	test_no_slowdown_under_recovery_and_rtt_shift();
	test_packet_level_no_slowdown();
	test_recovery_policy_grid_invariants();
	printf("All libcubo tests passed!\n");
	return 0;
}
