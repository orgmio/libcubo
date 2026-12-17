/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * cubo_core.h - Core fixed-point engine for the cubo congestion control
 *
 * cubo uses a native rate-and-delay-driven control loop:
 *   1. Fast exponential pipe opening until delivery stops scaling or
 *      queue-backed congestion appears;
 *   2. Continuous active bandwidth probing whenever data is flowing and
 *      standing queue delay remains healthy, with smart steady-pressure hold
 *      when delay rises without throughput gain;
 *   3. Differentiated loss response:
 *      - Non-queued loss (random wireless/WAN drop or policer): -1% to -2% trial
 *        with a temporary cooldown if loss persists;
 *      - Queue-backed congestion loss: gentle -14% backoff instead of 30% cut.
 */
#ifndef CUBO_CORE_H
#define CUBO_CORE_H

#include "cubo_compat.h"

/* Fixed-point gain scaling: 256 == 1.00x */
#define CUBO_GAIN_SHIFT		8
#define CUBO_GAIN_UNIT		(1U << CUBO_GAIN_SHIFT)

/* Rate unit: 64 bytes/sec per unit (15625 == 1,000,000 / 64) */
#define CUBO_BW_SHIFT		6
#define CUBO_BW_USEC_NUM	15625ULL

/* Default algorithm gains & ratios (in 1/256 fixed-point units) */
#define CUBO_FAST_GAIN		709U	/* ~2.77x fast pipe opening */
#define CUBO_PROBE_GAIN		340U	/* ~1.33x continuous active probing */
#define CUBO_HOLD_GAIN		256U	/* 1.00x smart steady-pressure hold */
#define CUBO_SKIM_DRAIN_GAIN	246U	/* ~0.961x iso-throughput queue skim & RTT check */
#define CUBO_GENTLE_RELIEF_GAIN	244U	/* ~0.953x subtle relief on bloated queue */
#define CUBO_REF_RTT_GAIN	192U	/* 0.75x lightweight min_rtt refresh */

/* Default algorithm thresholds */
#define CUBO_DEFAULT_PLATEAU_ROUNDS	2U
#define CUBO_MAX_PLATEAU_ROUNDS		31U
#define CUBO_BW_WIN_ROUNDS		8U
#define CUBO_FAST_FLAT_ROUNDS		2U
#define CUBO_REF_RTT_INTERVAL_MS	15000U
#define CUBO_REF_RTT_DURATION_MS	120U
#define CUBO_TIMELY_RTT_CHECK_MS	2500U	/* Event-driven micro-skim RTT check */
#define CUBO_DEFAULT_HOLD_DELAY_PCT	225U	/* 2.25x min_rtt throughput-first steady hold */
#define CUBO_DEFAULT_FLAT_LOSS_PCT	2U	/* 2% trial dip on flat-delay loss */
#define CUBO_LOSS_OBSERVE_US		3000000ULL /* 3s loss observation window */
#define CUBO_DEFAULT_CONG_LOSS_PCT	10U	/* 10% gentle backoff on queued congestion */
#define CUBO_LOW_QUEUE_FLOOR_US		1500U	/* 1.5 ms jitter guard on low-RTT LAN/DC */
#define CUBO_MIN_CWND			4U	/* >= 4 pkts preserves 3-SACK fast recovery */
#define CUBO_INFINITE_SSTHRESH		0x7fffffffU

/* TCP CA states matching Linux enum tcp_ca_state */
enum cubo_ca_state {
	CUBO_CA_OPEN		= 0,
	CUBO_CA_DISORDER	= 1,
	CUBO_CA_CWR		= 2,
	CUBO_CA_RECOVERY	= 3,
	CUBO_CA_LOSS		= 4,
};

enum cubo_phase {
	CUBO_PHASE_FAST_START	= 0,	/* Rapid exponential pipe opening */
	CUBO_PHASE_ACTIVE_PROBE	= 1,	/* Continuous active probing + smart hold */
	CUBO_PHASE_REF_RTT	= 2,	/* Lightweight min_rtt baseline refresh */
};

enum cubo_flags {
	CUBO_FLAG_HAS_RTT		= 1U << 0,
	CUBO_FLAG_ROUND_START		= 1U << 1,
	CUBO_FLAG_IDLE_RESTART		= 1U << 2,
	CUBO_FLAG_EPISODE_CUT		= 1U << 3,
	CUBO_FLAG_RECOVERING_DIP	= 1U << 4,	/* Measuring a flat-loss rate reduction */
	CUBO_FLAG_REF_RTT_ARMED		= 1U << 5,
	CUBO_FLAG_REF_RTT_DRAINED	= 1U << 6,
	CUBO_FLAG_REF_RTT_ABORTED	= 1U << 7,
	CUBO_FLAG_HAS_FLAT_LOSS		= 1U << 8,
	CUBO_FLAG_CONTESTING		= 1U << 9,	/* Competing flow detected: fill pipe! */
	CUBO_FLAG_RTT_VERIFIED		= 1U << 10,	/* Completed at least one clean/REF_RTT check */
	CUBO_FLAG_PROBE_ACTIVE		= 1U << 11,
	CUBO_FLAG_PROBE_WAIT		= 1U << 14, /* probe_done_ms holds a valid cooldown deadline */
	CUBO_FLAG_HOLD_PROBE		= 1U << 15, /* Bits 12-13 encode the probe step (0..2) */
};

struct cubo_minmax_sample {
	cubo_u32 t;
	cubo_u32 v;
};

struct cubo_minmax {
	struct cubo_minmax_sample s[3];
};

/*
 * Per-socket congestion control state.
 * Strictly <= 88 bytes to fit inside struct inet_connection_sock.icsk_ca_priv
 * across Linux 4.15 through Linux 7.x+.
 */
struct cubo_state {
	struct cubo_minmax max_bw;	/* Windowed max delivery rate (64 B/s) */
	cubo_u32 target_rate;		/* Active probing rate state (64 B/s) */
	cubo_u32 round_bw_hi;		/* Peak delivery rate in current round (64 B/s) */
	union {
		cubo_u32 fast_base_bw;	/* FAST_START growth baseline (64 B/s) */
		cubo_u32 probe_delivered;	/* Delivery watermark at probe start */
		cubo_u32 pre_dip_rate;	/* Rate before a flat-loss trial (64 B/s) */
	};

	cubo_u32 min_rtt_us;		/* Propagation baseline RTT (us) */
	cubo_u32 min_rtt_stamp_ms;	/* Timestamp when min_rtt was refreshed */
	union {
		cubo_u32 last_rtt_us;	/* Latest RTT sample in active probing (us) */
		cubo_u32 ref_rtt_min_us;/* Lowest drained RTT seen in REF_RTT (us) */
	};
	cubo_u32 prev_srtt_us;		/* Previous smoothed RTT (us) */

	cubo_u32 next_rtt_delivered;	/* Delivered marker for packet-timed round */
	cubo_u32 round_cnt;		/* Packet-timed RTT round counter */
	cubo_u32 saved_cwnd;		/* Saved cwnd across recovery / REF_RTT */
	union {
		cubo_u32 ref_rtt_done_ms;	/* Dwell deadline for REF_RTT */
		cubo_u32 flat_loss_until_ms;	/* Deadline during cooldown or plateau hold */
		cubo_u32 probe_done_ms;		/* Probe deadline or next eligible start */
	};
	union {
		cubo_u32 safe_rate;	/* Pacing rate before an active probe (64 B/s) */
		cubo_u32 flat_loss_baseline; /* Pre-trial loss fraction in basis points */
		cubo_u32 plateau_pacing_rate; /* First pacing rate in a plateau run */
	};
	cubo_u32 plateau_rate;		/* First delivery rate in a plateau run (64 B/s) */

	cubo_u16 extra_acked_pkts;	/* Recent ACK aggregation allowance (pkts) */
	cubo_u16 round_delivered;	/* Packets delivered in current round */
	cubo_u16 round_losses;		/* Packets lost in current round */
	cubo_u16 flags;			/* enum cubo_flags */

	cubo_u8  phase : 2;		/* enum cubo_phase */
	cubo_u8  ca_state_prev : 3;	/* Previous enum cubo_ca_state */
	cubo_u8  probe_rounds : 2;	/* Rounds spent in ACTIVE_PROBE, up to 3 */
	cubo_u8  cruise_lock : 1;	/* Buffer-full knee lock: pause blind probing */

	cubo_u8  clean_rounds : 4;	/* Consecutive low-loss rounds, up to 15 */
	cubo_u8  stall_rounds : 2;	/* Rounds without BW growth / shrunk BW (0..3) */
	cubo_u8  skim_active : 1;	/* Iso-throughput queue skim / timely RTT check */
	cubo_u8  skim_rounds : 1;	/* Skim progress counter (0..1+) */

	cubo_u8  flat_loss_state : 3;	/* enum cubo_flat_loss_state in cubo_core.c */
	cubo_u8  plateau_rounds : 5;	/* Consecutive matching lossy rounds */

	cubo_u8  plateau_backoff : 2;	/* Consecutive failed plateau re-probes */
	cubo_u8  short_loss_backoff : 2;/* Backoff before short-RTT loss re-probes */
	cubo_u8  short_loss_clean : 2;	/* Round progress during short-RTT loss hold */
	cubo_u8  route_shift_rounds : 2;/* Consecutive stable elevated-floor rounds (0..3) */
};

/* Tunable parameters (populated from kernel module_param or defaults) */
struct cubo_params {
	cubo_u32 startup_gain;		/* Fast-start gain in 1/256 units (default 709) */
	cubo_u32 probe_gain;		/* Active probe gain in 1/256 units (default 340) */
	cubo_u32 flat_loss_pct;		/* Non-queued loss drop % (default 1%) */
	cubo_u32 cong_loss_pct;		/* Queued congestion loss drop % (default 10%) */
	cubo_u32 hold_delay_pct;	/* Smart steady-hold RTT threshold % (default 225%) */
	cubo_u32 probe_rtt_interval_ms;	/* min_rtt expiration interval (ms) */
	cubo_u32 probe_rtt_duration_ms;	/* REF_RTT dwell duration (ms) */
	cubo_u32 plateau_rounds;	/* Matching lossy rounds before holding */
};

/* Input snapshot from TCP stack on each ACK event */
struct cubo_ack_in {
	cubo_u64 now_us;		/* Current monotonic timestamp (us) */
	cubo_u64 max_pacing_rate;	/* Socket max pacing rate cap (B/s) */
	cubo_u64 current_pacing_rate;	/* Current socket pacing rate (B/s) */

	cubo_u32 delivered;		/* Total packets delivered (tp->delivered) */
	cubo_u32 prior_delivered;	/* rs->prior_delivered */
	cubo_u32 rs_delivered;		/* rs->delivered (delta pkts) */
	cubo_s32 rs_interval_us;	/* rs->interval_us */
	cubo_s32 rs_rtt_us;		/* rs->rtt_us (-1 if invalid) */
	cubo_s32 rs_losses;		/* rs->losses */
	cubo_u32 acked_sacked;		/* Newly acked/sacked segments */
	cubo_u32 srtt_us;		/* Smoothed RTT in microseconds (tp->srtt_us >> 3) */
	cubo_u32 mss;			/* Current MSS in bytes */
	cubo_u32 cwnd;			/* Current snd_cwnd (segments) */
	cubo_u32 cwnd_clamp;		/* Max allowed cwnd */
	cubo_u32 ssthresh;		/* Current snd_ssthresh */
	cubo_u32 packets_in_flight;	/* tcp_packets_in_flight(tp) */

	cubo_u8  ca_state;		/* enum cubo_ca_state */
	cubo_u8  is_app_limited;	/* rs->is_app_limited */
	cubo_u8  is_cwnd_limited;	/* tcp_is_cwnd_limited(sk) */
	cubo_u8  is_rwnd_limited;	/* receiver window limited */
};

/* Output decisions to apply back onto struct sock / struct tcp_sock */
struct cubo_ack_out {
	cubo_u64 pacing_rate;		/* New sk_pacing_rate (B/s) */
	cubo_u32 cwnd;			/* New snd_cwnd (segments) */
};

static inline void cubo_params_init_defaults(struct cubo_params *p)
{
	p->startup_gain = CUBO_FAST_GAIN;
	p->probe_gain = CUBO_PROBE_GAIN;
	p->plateau_rounds = CUBO_DEFAULT_PLATEAU_ROUNDS;
	p->flat_loss_pct = CUBO_DEFAULT_FLAT_LOSS_PCT;
	p->cong_loss_pct = CUBO_DEFAULT_CONG_LOSS_PCT;
	p->hold_delay_pct = CUBO_DEFAULT_HOLD_DELAY_PCT;
	p->probe_rtt_interval_ms = CUBO_REF_RTT_INTERVAL_MS;
	p->probe_rtt_duration_ms = CUBO_REF_RTT_DURATION_MS;
}

/* Windowed max filter helpers exposed for unit testing */
cubo_u32 cubo_minmax_get(const struct cubo_minmax *m);
cubo_u32 cubo_minmax_reset(struct cubo_minmax *m, cubo_u32 t, cubo_u32 meas);
cubo_u32 cubo_minmax_running_max(struct cubo_minmax *m, cubo_u32 win,
				 cubo_u32 t, cubo_u32 meas);

/* Core congestion control entry points */
void cubo_core_init(struct cubo_state *c, cubo_u64 now_us, cubo_u32 srtt_us,
		    cubo_u32 cwnd, cubo_u32 mss, cubo_u64 max_pacing_rate,
		    const struct cubo_params *params,
		    cubo_u64 *init_pacing_rate_out);

void cubo_core_on_ack(struct cubo_state *c, const struct cubo_params *params,
		      const struct cubo_ack_in *in, struct cubo_ack_out *out);

cubo_u32 cubo_core_ssthresh(struct cubo_state *c, const struct cubo_params *params,
			    cubo_u32 cwnd, cubo_u32 mss, cubo_u32 srtt_us,
			    cubo_u8 ca_state);

void cubo_core_on_state_change(struct cubo_state *c, cubo_u8 new_state,
			       cubo_u32 cwnd);

void cubo_core_on_tx_start(struct cubo_state *c, const struct cubo_params *params,
			   cubo_u8 is_app_limited, cubo_u32 mss,
			   cubo_u64 max_pacing_rate,
			   cubo_u64 current_pacing_rate,
			   cubo_u64 *pacing_rate_out);

cubo_u32 cubo_core_undo_cwnd(struct cubo_state *c, cubo_u32 cwnd,
			     cubo_u32 prior_cwnd);

/* Telemetry helpers */
cubo_u64 cubo_core_bw_bps(const struct cubo_state *c);
cubo_u32 cubo_core_bdp_pkts(const struct cubo_state *c, cubo_u32 mss);
cubo_u32 cubo_core_pacing_gain_q8(const struct cubo_state *c,
				  const struct cubo_params *params,
				  cubo_u32 srtt_us);
cubo_u32 cubo_core_cwnd_gain_q8(const struct cubo_state *c,
				const struct cubo_params *params);

#endif /* CUBO_CORE_H */
