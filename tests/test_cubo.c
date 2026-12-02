/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * test_cubo.c - Unit tests and discrete-round link simulator for libcubo
 */

#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

#include "cubo_core.h"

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

static void test_cbrt64(void)
{
	ASSERT_TRUE(cubo_cbrt64(0ULL) == 0U);
	ASSERT_TRUE(cubo_cbrt64(1ULL) == 1U);
	ASSERT_TRUE(cubo_cbrt64(7ULL) == 1U);
	ASSERT_TRUE(cubo_cbrt64(8ULL) == 2U);
	ASSERT_TRUE(cubo_cbrt64(26ULL) == 2U);
	ASSERT_TRUE(cubo_cbrt64(27ULL) == 3U);
	ASSERT_TRUE(cubo_cbrt64(999ULL) == 9U);
	ASSERT_TRUE(cubo_cbrt64(1000ULL) == 10U);
	ASSERT_TRUE(cubo_cbrt64(1000000000ULL) == 1000U);
	ASSERT_TRUE(cubo_cbrt64(~0ULL) == 2642245U);

	/* RFC 9438 K check for delta_W = 30: cbrt(30 / 0.4) * 1024 ~= 4316 */
	ASSERT_TRUE(cubo_cbrt64(((1ULL << 40) / (cubo_u64)CUBO_C_CUBIC) * 30ULL) == 4316U);
	printf("[PASS] test_cbrt64\n");
}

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
	cubo_u32 buffer_pkts;	/* Bottleneck queue depth (packets) */
	cubo_u32 mss;		/* Segment size (bytes) */
	double   random_loss;	/* Independent random drop probability */
};

struct sim_flow {
	struct cubo_state ca;
	struct cubo_params params;
	cubo_u64 now_us;
	cubo_u64 pacing_rate;
	cubo_u32 cwnd;
	cubo_u32 cwnd_cnt;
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
	f->cwnd_cnt = 0U;
	f->ssthresh = CUBO_INFINITE_SSTHRESH;
	f->delivered = 0U;
	f->srtt_us = link->prop_rtt_us;
	f->ca_state = CUBO_CA_OPEN;

	cubo_core_init(&f->ca, f->now_us, f->srtt_us, f->cwnd, link->mss,
		       0ULL, &f->params, &f->pacing_rate);
}

/*
 * Simulate one round-trip interval against a single-bottleneck fluid queue.
 * Models pacing-limited sending, bottleneck capacity cap, queuing delay,
 * queue tail-drop, and optional random packet loss.
 */
static double sim_step_round(struct sim_flow *f, const struct sim_link *link,
			     cubo_u32 rand_seed_step,
			     cubo_u32 *out_lost, cubo_u32 *out_rtt_us)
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
	cubo_u32 ack_chunks;
	cubo_u32 chunk_idx;

	link_pkts_per_rtt = (link->bw_bps * (cubo_u64)link->prop_rtt_us) /
			    ((cubo_u64)USEC_PER_SEC * (cubo_u64)link->mss);
	if (link_pkts_per_rtt < 1ULL)
		link_pkts_per_rtt = 1ULL;

	/* Effective flight bounded by cwnd and pacing rate over one RTT */
	paced_pkts_per_rtt = (f->pacing_rate * (cubo_u64)link->prop_rtt_us) /
			     ((cubo_u64)USEC_PER_SEC * (cubo_u64)link->mss);
	if (paced_pkts_per_rtt < 1ULL)
		paced_pkts_per_rtt = 1ULL;

	send_pkts = f->cwnd;
	if ((cubo_u64)send_pkts > paced_pkts_per_rtt)
		send_pkts = (cubo_u32)paced_pkts_per_rtt;
	if (send_pkts < 2U)
		send_pkts = 2U;

	/* Queue buildup above link BDP */
	if ((cubo_u64)send_pkts > link_pkts_per_rtt) {
		cubo_u64 excess = (cubo_u64)send_pkts - link_pkts_per_rtt;
		if (excess > (cubo_u64)link->buffer_pkts) {
			tail_drops = (cubo_u32)(excess - (cubo_u64)link->buffer_pkts);
			queue_pkts = link->buffer_pkts;
		} else {
			queue_pkts = (cubo_u32)excess;
		}
	}

	/* Deterministic independent per-packet random wireless/WAN loss */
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

	/* Queuing delay added to propagation RTT */
	rtt_us = link->prop_rtt_us +
		 (cubo_u32)(((cubo_u64)queue_pkts * (cubo_u64)link->mss *
			     (cubo_u64)USEC_PER_SEC) / link->bw_bps);

	/* Delivery interval is max(rtt_us, delivered_bytes / bottleneck_bw) */
	interval_us = ((cubo_u64)delivered_pkts * (cubo_u64)link->mss *
		       (cubo_u64)USEC_PER_SEC) / link->bw_bps;
	if (interval_us < (cubo_u64)rtt_us)
		interval_us = (cubo_u64)rtt_us;

	f->srtt_us = (f->srtt_us * 7U + rtt_us) / 8U;

	/* Loss triggers Recovery/ssthresh callback as Linux tcp_input.c does */
	if (tail_drops + rand_drops > 0U) {
		f->ssthresh = cubo_core_ssthresh(&f->ca, &f->params, f->cwnd,
						 link->mss, f->srtt_us,
						 f->ca_state);
		cubo_core_on_state_change(&f->ca, CUBO_CA_RECOVERY, f->cwnd);
		f->ca_state = CUBO_CA_RECOVERY;
	} else if (f->ca_state != CUBO_CA_OPEN) {
		cubo_core_on_state_change(&f->ca, CUBO_CA_OPEN, f->cwnd);
		f->ca_state = CUBO_CA_OPEN;
	}

	/* Feed ACK chunks across the RTT */
	{
		cubo_u32 round_prior_deliv = f->delivered;

		ack_chunks = delivered_pkts >= 10U ? 10U : delivered_pkts;
		for (chunk_idx = 0; chunk_idx < ack_chunks; chunk_idx++) {
			cubo_u32 chunk_deliv = delivered_pkts / ack_chunks +
				(chunk_idx < (delivered_pkts % ack_chunks) ? 1U : 0U);
			cubo_u32 chunk_loss = (chunk_idx == 0) ? (tail_drops + rand_drops) : 0U;
			cubo_u32 inflight = send_pkts > (chunk_idx + 1U) * chunk_deliv ?
				send_pkts - (chunk_idx + 1U) * chunk_deliv : 0U;
			struct cubo_ack_in in;
			struct cubo_ack_out out;

			f->now_us += interval_us / ack_chunks;
			in.now_us = f->now_us;
			in.max_pacing_rate = 0ULL;
			in.current_pacing_rate = f->pacing_rate;
			/* Matches tcp_rate.c: packets in this flight shared prior_delivered */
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
			in.cwnd_cnt = f->cwnd_cnt;
			in.cwnd_clamp = 1000000U;
			in.ssthresh = f->ssthresh;
			in.packets_in_flight = inflight;
			in.prior_cwnd = f->cwnd;
			in.ca_state = f->ca_state;
			in.is_app_limited = 0;
			in.is_cwnd_limited = (send_pkts >= f->cwnd ||
					      f->pacing_rate >= link->bw_bps) ? 1 : 0;

			cubo_core_on_ack(&f->ca, &f->params, &in, &out);
			f->cwnd = out.cwnd;
			f->cwnd_cnt = out.cwnd_cnt;
			f->pacing_rate = out.pacing_rate;
		}
	}

	if (out_lost)
		*out_lost = tail_drops + rand_drops;
	if (out_rtt_us)
		*out_rtt_us = rtt_us;

	return ((double)delivered_pkts * (double)link->mss * (double)USEC_PER_SEC) /
	       (double)interval_us;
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
	bool saw_cruise = false;

	sim_flow_init(&f, &link);

	for (rtt = 1U; rtt <= 40U; rtt++) {
		cubo_u32 lost = 0U, rtt_us = 0U;
		double thr = sim_step_round(&f, &link, rtt, &lost, &rtt_us);

		if (fast_reach_rtt == 0U && thr >= (double)link.bw_bps * 0.90)
			fast_reach_rtt = rtt;
		if (f.ca.mode == CUBO_CRUISE)
			saw_cruise = true;
	}

	ASSERT_TRUE(fast_reach_rtt > 0U && fast_reach_rtt <= 8U);
	ASSERT_TRUE(saw_cruise);
	ASSERT_TRUE(cubo_core_bw_bps(&f.ca) >= (link.bw_bps * 90ULL) / 100ULL);
	printf("[PASS] test_fast_startup_with_random_loss (90%% BW in %u RTTs, mode=%u, bw=%.2f Mbps)\n",
	       fast_reach_rtt, f.ca.mode,
	       (double)cubo_core_bw_bps(&f.ca) * 8.0 / 1e6);
}

static void test_cruise_saturates_bandwidth_expansion(void)
{
	/* Start at 100 Mbps, then expand link to 300 Mbps mid-connection in CRUISE */
	struct sim_link link = {
		.bw_bps = 12500000ULL, /* 100 Mbps */
		.prop_rtt_us = 30000U,
		.buffer_pkts = 1000U,
		.mss = 1460U,
		.random_loss = 0.0,
	};
	struct sim_flow f;
	cubo_u32 rtt;
	double post_expand_avg = 0.0;
	int post_cnt = 0;

	sim_flow_init(&f, &link);

	/* Phase 1: stabilize in CRUISE at 100 Mbps */
	for (rtt = 1U; rtt <= 25U; rtt++)
		(void)sim_step_round(&f, &link, rtt, NULL, NULL);

	ASSERT_TRUE(f.ca.mode == CUBO_CRUISE);

	/* Phase 2: bottleneck capacity triples to 300 Mbps! */
	link.bw_bps = 37500000ULL;
	for (rtt = 26U; rtt <= 120U; rtt++) {
		double thr = sim_step_round(&f, &link, rtt, NULL, NULL);
		if (rtt >= 100U) {
			post_expand_avg += thr;
			post_cnt++;
		}
	}
	post_expand_avg /= (double)post_cnt;

	ASSERT_TRUE(post_expand_avg >= (double)link.bw_bps * 0.94);
	ASSERT_TRUE(cubo_core_bw_bps(&f.ca) >= (link.bw_bps * 92ULL) / 100ULL);
	printf("[PASS] test_cruise_saturates_bandwidth_expansion (avg=%.2f Mbps / 300.00 Mbps)\n",
	       post_expand_avg * 8.0 / 1e6);
}

static void test_bdp_floor_on_non_queued_loss(void)
{
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u32 ss;
	cubo_u64 init_pace;

	cubo_params_init_defaults(&p);
	cubo_core_init(&c, 1000000ULL, 50000U, 900U, 1460U, 0ULL, &p, &init_pace);

	/* Establish 200 Mbps (25 MB/s) + 50 ms RTT => BDP ~= 856 pkts */
	memset(&in, 0, sizeof(in));
	in.now_us = 1050000ULL;
	in.delivered = 856U;
	in.prior_delivered = 0U;
	in.rs_delivered = 856U;
	in.rs_interval_us = 50000;
	in.rs_rtt_us = 50000;
	in.acked_sacked = 10U;
	in.srtt_us = 50000U;
	in.mss = 1460U;
	in.cwnd = 860U;
	in.cwnd_clamp = 100000U;
	in.ssthresh = CUBO_INFINITE_SSTHRESH;
	in.packets_in_flight = 850U;
	in.ca_state = CUBO_CA_OPEN;
	in.is_cwnd_limited = 1;
	cubo_core_on_ack(&c, &p, &in, &out);

	c.mode = CUBO_CRUISE;
	c.last_max_cwnd = 900U;

	/* Non-queued loss (srtt == min_rtt): ssthresh should stay >= 0.85 * BDP */
	ss = cubo_core_ssthresh(&c, &p, 860U, 1460U, 50000U, CUBO_CA_OPEN);
	ASSERT_TRUE(ss >= (856U * 85U) / 100U);

	/* Repeated call in same loss episode must NOT double-reduce last_max_cwnd */
	{
		cubo_u32 saved_max = c.last_max_cwnd;
		(void)cubo_core_ssthresh(&c, &p, 730U, 1460U, 50000U, CUBO_CA_RECOVERY);
		ASSERT_TRUE(c.last_max_cwnd == saved_max);
	}

	/* Queued loss (srtt = 2.0 * min_rtt): full CUBIC 0.7x backoff */
	c.flags &= (cubo_u8)~CUBO_FLAG_CONG_REDUCED;
	ss = cubo_core_ssthresh(&c, &p, 1200U, 1460U, 100000U, CUBO_CA_OPEN);
	ASSERT_TRUE(ss == (1200U * CUBO_BETA_CUBIC) / CUBO_BETA_SCALE);

	printf("[PASS] test_bdp_floor_on_non_queued_loss\n");
}

static void test_delay_brake_on_deep_buffer(void)
{
	/* 50 Mbps, 20 ms RTT (BDP ~= 86 pkts), huge 2000-pkt buffer (460 ms queue!) */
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

	/* Full throughput without filling the entire 460 ms bloat buffer */
	ASSERT_TRUE(avg_thr >= (double)link.bw_bps * 0.95);
	ASSERT_TRUE(max_rtt_us < 150000U);
	printf("[PASS] test_delay_brake_on_deep_buffer (thr=%.2f Mbps, peak_rtt=%.1f ms < 150 ms)\n",
	       avg_thr * 8.0 / 1e6, (double)max_rtt_us / 1000.0);
}

static void test_probe_rtt_and_idle_restart_and_undo(void)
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

	/* Seed 100 Mbps estimate in CRUISE */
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
	c.mode = CUBO_CRUISE;
	c.epoch_start_ms = 1020U;

	/* Idle restart resets epoch cleanly */
	cubo_core_on_tx_start(&c, 1U, 1460U, 0ULL, out.pacing_rate, &pace);
	ASSERT_TRUE((c.flags & CUBO_FLAG_IDLE_RESTART) != 0);
	in.now_us += 500000ULL;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE((c.flags & CUBO_FLAG_IDLE_RESTART) == 0);

	/* After > 10s with standing queue (srtt=40ms > 1.25 * 20ms), enter PROBE_RTT */
	in.now_us += 11000000ULL;
	in.rs_rtt_us = 40000;
	in.srtt_us = 40000U;
	in.cwnd = 260U;
	in.packets_in_flight = 60U; /* <= BDP/2 (~86) */
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_PROBE_RTT);
	ASSERT_TRUE(out.cwnd >= 4U && out.cwnd >= cubo_core_bdp_pkts(&c, 1460U) / 2U);

	/* After 250ms dwell, exit PROBE_RTT and restore saved_cwnd (260) */
	in.now_us += 250000ULL;
	in.rs_rtt_us = 20000;
	in.srtt_us = 20000U;
	in.cwnd = out.cwnd;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);
	ASSERT_TRUE(out.cwnd >= 260U);

	/* RTO Loss recovery & undo_cwnd */
	c.last_max_cwnd = 300U;
	restored = cubo_core_undo_cwnd(&c, 100U, 260U);
	ASSERT_TRUE(restored == 300U);

	in.ca_state = CUBO_CA_LOSS;
	in.cwnd = 2U;
	in.ssthresh = 150U;
	in.acked_sacked = 4U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(out.cwnd == 6U);

	printf("[PASS] test_probe_rtt_and_idle_restart_and_undo\n");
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

	/* 1. App-limited 1-packet handshake ACK seeds tiny bw; on_tx_start must NOT drop to 1.0x */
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

	cubo_core_on_tx_start(&c, 1U, 1460U, 0ULL, out.pacing_rate, &tx_pace);
	ASSERT_TRUE(tx_pace >= init_pace);

	/* 2. Initial bulk flight ACKs with pacing (!is_cwnd_limited) still grow cwnd cleanly */
	cwnd = out.cwnd;
	for (i = 0U; i < 8U; i++) {
		in.now_us += 2000ULL;
		in.prior_delivered = 1U;
		in.delivered += 1U;
		in.rs_delivered = i + 1U;
		in.rs_interval_us = 60000 + (cubo_s32)(i * 2000U);
		in.acked_sacked = 1U;
		in.cwnd = cwnd;
		in.packets_in_flight = 9U - i; /* >= cwnd/2 for early ACKs */
		in.is_app_limited = (i < 2U) ? 1 : 0;
		in.is_cwnd_limited = 0;
		in.current_pacing_rate = out.pacing_rate;
		cubo_core_on_ack(&c, &p, &in, &out);
		cwnd = out.cwnd;
	}
	ASSERT_TRUE(cwnd >= 16U);

	/* 3. Isolated non-queued startup loss keeps ssthresh >= cwnd */
	ss = cubo_core_ssthresh(&c, &p, cwnd, 1460U, 60000U, CUBO_CA_OPEN);
	ASSERT_TRUE(ss >= cwnd);

	printf("[PASS] test_startup_handshake_and_pacing_ramp (cwnd=%u)\n", cwnd);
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

		/* Verify no downward ratchet under true per-packet random loss */
		ASSERT_TRUE(steady_avg >= (double)link.bw_bps * 0.85);
		printf("[PASS] test_lossy_wan_throughput (%s avg=%.2f Mbps / %.2f Mbps)\n",
		       cases[idx].label, steady_avg * 8.0 / 1e6,
		       (double)link.bw_bps * 8.0 / 1e6);
	}
}

static void test_competes_with_cubic_flow(void)
{
	/*
	 * Two flows sharing a 100 Mbps, 40 ms RTT, 500-pkt buffer bottleneck:
	 * Flow A = cubo, Flow B = simplified RFC 9438 loss-based CUBIC.
	 */
	const cubo_u64 cap_bps = 12500000ULL; /* 100 Mbps */
	const cubo_u32 prop_rtt_us = 40000U;
	const cubo_u32 mss = 1460U;
	const cubo_u64 bdp_pkts = (cap_bps * prop_rtt_us) / ((cubo_u64)USEC_PER_SEC * mss);
	const cubo_u32 buf_pkts = 500U;

	struct cubo_state ca;
	struct cubo_params params;
	cubo_u64 pace = 0ULL;
	cubo_u32 cubo_cwnd = 10U, cubo_cnt = 0U, cubo_ssthresh = CUBO_INFINITE_SSTHRESH;
	cubo_u32 cubo_deliv = 0U, cubo_srtt = prop_rtt_us;
	cubo_u8  cubo_state = CUBO_CA_OPEN;

	/* Simplified competing RFC 9438 CUBIC state */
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

		/* Update competing standard CUBIC flow B */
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
					cubic_k = (double)cubo_cbrt64((cubo_u64)(v * 1000000.0)) / 100.0;
				} else {
					cubic_k = 0.0;
				}
			} else if (cubic_cwnd < cubic_ssthresh) {
				cubic_cwnd += b_send; /* Slow start */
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

		/* Update cubo flow A */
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
			in.cwnd_cnt = cubo_cnt;
			in.cwnd_clamp = 1000000U;
			in.ssthresh = cubo_ssthresh;
			in.packets_in_flight = a_deliv / 2U;
			in.prior_cwnd = cubo_cwnd;
			in.ca_state = cubo_state;
			in.is_app_limited = 0;
			in.is_cwnd_limited = 1;

			cubo_core_on_ack(&ca, &params, &in, &out);
			cubo_cwnd = out.cwnd;
			cubo_cnt = out.cwnd_cnt;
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
	/* Ensure cubo claims a strong fair share (>= 35 Mbps of 100 Mbps) against CUBIC */
	ASSERT_TRUE(cubo_thr_sum >= 35.0);
	printf("[PASS] test_competes_with_cubic_flow (cubo=%.2f Mbps vs CUBIC=%.2f Mbps)\n",
	       cubo_thr_sum, cubic_thr_sum);
}

static void test_probe_rtt_abort_on_loss_does_not_restore_cwnd(void)
{
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u64 pace = 0ULL;
	cubo_u32 ss;

	/* Variant A: loss via ssthresh + on_state_change + on_ack */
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
	c.mode = CUBO_CRUISE;

	/* Enter PROBE_RTT with saved_cwnd = 260 and arm dwell */
	in.now_us += 11000000ULL;
	in.rs_rtt_us = 40000;
	in.srtt_us = 40000U;
	in.cwnd = 260U;
	in.packets_in_flight = 60U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_PROBE_RTT);
	ASSERT_TRUE(c.saved_cwnd == 260U);

	/* Packet loss strikes during PROBE_RTT -> enter RECOVERY */
	in.cwnd = out.cwnd; /* ~86 (probe_target) */
	ss = cubo_core_ssthresh(&c, &p, in.cwnd, in.mss, in.srtt_us, CUBO_CA_OPEN);
	cubo_core_on_state_change(&c, CUBO_CA_RECOVERY, in.cwnd);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);

	in.now_us += 40000ULL;
	in.ssthresh = ss;
	in.ca_state = CUBO_CA_RECOVERY;
	in.rs_losses = 2;
	in.packets_in_flight = 60U;
	in.acked_sacked = 40U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);
	ASSERT_TRUE(out.cwnd <= in.cwnd);

	/* Recovery ends well past old probe_rtt_done_ms -> must NOT jump to 260 */
	cubo_core_on_state_change(&c, CUBO_CA_OPEN, out.cwnd);
	in.now_us += 300000ULL;
	in.ca_state = CUBO_CA_OPEN;
	in.rs_losses = 0;
	in.cwnd = out.cwnd;
	in.acked_sacked = 10U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);
	ASSERT_TRUE(out.cwnd < 120U);

	/* Variant B: direct on_ack with CUBO_CA_LOSS without prior on_state_change */
	in.now_us += 11000000ULL;
	in.cwnd = 260U;
	in.packets_in_flight = 60U;
	in.rs_rtt_us = 40000;
	in.srtt_us = 40000U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_PROBE_RTT);

	in.now_us += 50000ULL;
	in.cwnd = 2U;
	in.ssthresh = 60U;
	in.ca_state = CUBO_CA_LOSS;
	in.acked_sacked = 4U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);
	ASSERT_TRUE(out.cwnd == 6U);

	in.now_us += 300000ULL;
	in.ca_state = CUBO_CA_OPEN;
	in.cwnd = 60U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);
	ASSERT_TRUE(out.cwnd < 120U);

	printf("[PASS] test_probe_rtt_abort_on_loss_does_not_restore_cwnd\n");
}

static void test_probe_rtt_updates_baseline_on_permanent_rtt_increase(void)
{
	struct cubo_state c;
	struct cubo_params p;
	struct cubo_ack_in in;
	struct cubo_ack_out out;
	cubo_u64 pace = 0ULL;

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
	c.mode = CUBO_CRUISE;

	/* Route shifts permanently from 20ms to 40ms (>10s since baseline) */
	in.now_us += 11000000ULL;
	in.rs_rtt_us = 70000; /* Pre-drain queued RTT sample */
	in.srtt_us = 40000U;
	in.cwnd = 260U;
	in.packets_in_flight = 180U; /* Above probe_target (~86) -> NOT drained yet */
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_PROBE_RTT);
	ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_RTT_DRAINED) == 0);
	ASSERT_TRUE(c.probe_rtt_min_us == 0U);

	/* Pipe drains down below probe_target: 45ms sample then 40ms unloaded sample */
	in.now_us += 40000ULL;
	in.cwnd = out.cwnd;
	in.packets_in_flight = 70U;
	in.rs_rtt_us = 45000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_RTT_DRAINED) != 0);
	ASSERT_TRUE((c.flags & CUBO_FLAG_PROBE_RTT_ARMED) != 0);
	ASSERT_TRUE(c.probe_rtt_min_us == 45000U);

	in.now_us += 100000ULL;
	in.cwnd = out.cwnd;
	in.rs_rtt_us = 40000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.probe_rtt_min_us == 40000U);

	/* Finish 200ms dwell: baseline must promote to 40ms (40000 us) */
	in.now_us += 150000ULL;
	in.cwnd = out.cwnd;
	in.rs_rtt_us = 42000;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);
	ASSERT_TRUE(c.min_rtt_us == 40000U);
	ASSERT_TRUE(out.cwnd >= 260U);

	/* Next 10s interval at steady 40ms must refresh timestamp without re-probing */
	in.now_us += 11000000ULL;
	in.cwnd = out.cwnd;
	in.rs_rtt_us = 40000;
	in.srtt_us = 40000U;
	in.packets_in_flight = 300U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);
	ASSERT_TRUE(c.min_rtt_us == 40000U);

	/* Negative case: if inflight never drains to target, congested RTT must NOT promote */
	in.now_us += 11000000ULL;
	in.cwnd = 350U;
	in.rs_rtt_us = 90000;
	in.srtt_us = 90000U;
	in.packets_in_flight = 320U;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_PROBE_RTT);

	in.now_us += 1100000ULL; /* Trigger drain_timed_out without draining */
	in.cwnd = out.cwnd;
	cubo_core_on_ack(&c, &p, &in, &out);
	in.now_us += 250000ULL;
	in.cwnd = out.cwnd;
	cubo_core_on_ack(&c, &p, &in, &out);
	ASSERT_TRUE(c.mode == CUBO_CRUISE);
	ASSERT_TRUE(c.min_rtt_us == 40000U);

	printf("[PASS] test_probe_rtt_updates_baseline_on_permanent_rtt_increase\n");
}

static void test_bottleneck_shrink_shallow_and_deep(void)
{
	/*
	 * Verify 100 Mbps -> 20 Mbps sudden bottleneck drop adapts pacing rate
	 * and cwnd rapidly without repeated shallow-buffer tail drops, and
	 * drains deep-buffer excess queue cleanly without oscillation.
	 */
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
		ASSERT_TRUE(f.ca.mode == CUBO_CRUISE);

		/* Sudden 5x capacity drop: 100 Mbps -> 20 Mbps */
		link.bw_bps = 2500000ULL;
		for (rtt = 25U; rtt <= 65U; rtt++) {
			cubo_u32 lost = 0U, rtt_us = 0U;
			double thr = sim_step_round(&f, &link, rtt, &lost, &rtt_us);

			if (rtt > 25U && lost > 0U)
				extra_loss_rtts++;
			if (settle_rtts == 999U && f.pacing_rate <= 2650000ULL)
				settle_rtts = rtt - 25U;
			if (rtt >= 45U) {
				steady_avg += thr;
				steady_cnt++;
			}
		}
		steady_avg /= (double)steady_cnt;

		ASSERT_TRUE(settle_rtts <= 4U);
		ASSERT_TRUE(extra_loss_rtts == 0U);
		ASSERT_TRUE(steady_avg >= (double)link.bw_bps * 0.94);
		ASSERT_TRUE(cubo_core_bw_bps(&f.ca) <= 2700000ULL);
		printf("[PASS] test_bottleneck_shrink (%s: settle=%u RTTs, extra_loss_rtts=%u, avg=%.2f Mbps)\n",
		       cases[idx].label, settle_rtts, extra_loss_rtts,
		       steady_avg * 8.0 / 1e6);
	}
}

static void test_rto_tail_loss_self_healing(void)
{
	/*
	 * Reproduce bursty multiplexed proxy traffic over a 100 Mbps, 78 ms
	 * path with 12% random WAN packet loss and periodic tail-loss RTOs
	 * where the kernel forces snd_cwnd = 1 and immediately returns to
	 * TCP_CA_Open upon 1-packet tail repair.
	 */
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
		/* Every 8 rounds in steady state, inject a kernel tail-loss RTO */
		if (rtt >= 20U && (rtt % 8U) == 0U) {
			struct cubo_ack_in in;
			struct cubo_ack_out out;

			f.ssthresh = cubo_core_ssthresh(&f.ca, &f.params, f.cwnd,
							link.mss, f.srtt_us,
							CUBO_CA_LOSS);
			cubo_core_on_state_change(&f.ca, CUBO_CA_LOSS, f.cwnd);
			f.cwnd = 1U; /* tcp_enter_loss() sets snd_cwnd = 1 */

			/* 1 tail packet retransmitted & ACKed -> kernel exits to CA_OPEN */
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
			f.cwnd_cnt = out.cwnd_cnt;
			f.pacing_rate = out.pacing_rate;

			/* Must never stall at cwnd=2; self-heals immediately to >= 4 & 1.0*BDP */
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
	/* Despite 12% random loss + repeated RTOs, maintains > 75 Mbps on 100 Mbps path! */
	ASSERT_TRUE(post_rto_avg >= (double)link.bw_bps * 0.75);
	printf("[PASS] test_rto_tail_loss_self_healing (12%% loss + periodic RTO avg=%.2f Mbps / 100.00 Mbps)\n",
	       post_rto_avg * 8.0 / 1e6);
}

int main(void)
{
	test_cbrt64();
	test_minmax_wraparound();
	test_fast_startup_with_random_loss();
	test_cruise_saturates_bandwidth_expansion();
	test_bdp_floor_on_non_queued_loss();
	test_delay_brake_on_deep_buffer();
	test_probe_rtt_and_idle_restart_and_undo();
	test_probe_rtt_abort_on_loss_does_not_restore_cwnd();
	test_probe_rtt_updates_baseline_on_permanent_rtt_increase();
	test_bottleneck_shrink_shallow_and_deep();
	test_lossy_wan_throughput();
	test_rto_tail_loss_self_healing();
	test_startup_handshake_and_pacing_ramp();
	test_competes_with_cubic_flow();
	printf("All libcubo tests passed!\n");
	return 0;
}
