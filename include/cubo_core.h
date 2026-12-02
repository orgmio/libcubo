/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * cubo_core.h - Core fixed-point state machine for the cubo congestion control
 *
 * cubo combines BBR-style fast startup & pacing with CUBIC-style steady-state
 * bandwidth saturation, avoiding the classic trade-off between slow CUBIC
 * ramp-up and BBR steady-state under-utilization.
 */
#ifndef CUBO_CORE_H
#define CUBO_CORE_H

#include "cubo_compat.h"

/* Fixed-point gain scaling: 256 == 1.00x */
#define CUBO_GAIN_SHIFT		8
#define CUBO_GAIN_UNIT		(1U << CUBO_GAIN_SHIFT)

/* Bandwidth unit: 64 bytes/sec per unit (15625 == 1,000,000 / 64) */
#define CUBO_BW_SHIFT		6
#define CUBO_BW_USEC_NUM	15625ULL

/* CUBIC constants in 1024-scaled fixed point (RFC 9438) */
#define CUBO_BETA_SCALE		1024U
#define CUBO_BETA_CUBIC		717U	/* 717/1024 ~= 0.7002 */
#define CUBO_C_CUBIC		410U	/* 410/1024 ~= 0.4004 */
#define CUBO_HZ_SHIFT		10	/* 1024 ticks/sec for cubic curve */
#define CUBO_HZ			(1U << CUBO_HZ_SHIFT)

/* Default pacing/startup gains (in 1/256 units) */
#define CUBO_STARTUP_GAIN	739U	/* 2/ln(2) ~= 2.885x */
#define CUBO_DRAIN_GAIN		128U	/* 0.50x to drain startup queue fast */
#define CUBO_PROBE_GAIN		272U	/* 1.0625x smooth probe headroom */
#define CUBO_STEADY_GAIN	256U	/* 1.00x when queue is forming */
#define CUBO_PROBE_RTT_GAIN	192U	/* 0.75x gentle RTT probe */
#define CUBO_RECOVERY_GAIN	230U	/* ~0.90x pacing relief during queue loss */

/* Default algorithm thresholds */
#define CUBO_BW_WIN_ROUNDS		10U
#define CUBO_FULL_BW_ROUNDS		3U
#define CUBO_PROBE_RTT_INTERVAL_MS	10000U
#define CUBO_PROBE_RTT_DURATION_MS	200U
#define CUBO_DEFAULT_DELAY_BRAKE_PCT	250U	/* 2.5x min_rtt soft brake */
#define CUBO_DELAY_BRAKE_MIN_QUEUE_US	40000U	/* 40 ms standing queue guard */
#define CUBO_MAX_DRAIN_ROUNDS		2U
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

enum cubo_mode {
	CUBO_STARTUP	= 0,	/* BBR-like exponential pipe opening */
	CUBO_DRAIN	= 1,	/* Drain excess startup queue to ~1 BDP */
	CUBO_CRUISE	= 2,	/* Paced CUBIC probing + BDP floor */
	CUBO_PROBE_RTT	= 3,	/* Lightweight periodic min_rtt refresh */
};

enum cubo_flags {
	CUBO_FLAG_HAS_RTT		= 1U << 0,
	CUBO_FLAG_FULL_BW_REACHED	= 1U << 1,
	CUBO_FLAG_ROUND_START		= 1U << 2,
	CUBO_FLAG_IDLE_RESTART		= 1U << 3,
	CUBO_FLAG_PROBE_RTT_ARMED	= 1U << 4,
	CUBO_FLAG_CONG_REDUCED		= 1U << 5,
	CUBO_FLAG_PROBE_RTT_DRAINED	= 1U << 6,
	CUBO_FLAG_PROBE_RTT_ABORTED	= 1U << 7,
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
 * Kept strictly <= 88 bytes to fit inside struct inet_connection_sock.icsk_ca_priv
 * across Linux 4.15 through Linux 7.x+.
 */
struct cubo_state {
	struct cubo_minmax bw;		/* Windowed max delivery rate (64 B/s) */
	cubo_u32 min_rtt_us;		/* Min observed RTT (us) */
	cubo_u32 min_rtt_stamp_ms;	/* Timestamp when min_rtt was updated */
	cubo_u32 next_rtt_delivered;	/* Delivered count at end of round */
	cubo_u32 round_cnt;		/* Packet-timed round counter */
	union {
		cubo_u32 full_bw;	/* STARTUP plateau baseline (64 B/s) */
		cubo_u32 round_bw_hi;	/* Post-STARTUP per-round peak BW */
	};

	cubo_u32 last_max_cwnd;		/* CUBIC W_max (segments) */
	cubo_u32 bic_origin_point;	/* CUBIC curve origin (segments) */
	cubo_u32 bic_K;			/* CUBIC inflection time K (1/1024 s) */
	cubo_u32 epoch_start_ms;	/* CUBIC epoch start (ms, 0 = unset) */
	cubo_u32 saved_cwnd;		/* Saved cwnd across PROBE_RTT/Recovery */
	cubo_u32 tcp_cwnd;		/* Reno-friendly fallback window */
	cubo_u32 ack_cnt;		/* ACK counter for TCP-friendliness */
	union {
		cubo_u32 probe_rtt_min_us;	/* Lowest RTT during PROBE_RTT */
		cubo_u32 last_rtt_us;		/* Latest RTT sample in CRUISE */
	};
	union {
		cubo_u32 probe_rtt_done_ms;	/* Exit time for PROBE_RTT/DRAIN */
		cubo_u32 prev_srtt_us;		/* Previous srtt_us in CRUISE */
	};

	cubo_u16 round_delivered;	/* Packets delivered in current round */
	cubo_u16 round_losses;		/* Packets lost in current round */

	cubo_u8  mode;			/* enum cubo_mode */
	union {
		cubo_u8 full_bw_cnt;	/* STARTUP rounds without >=25% growth */
		cubo_u8 bw_drop_cnt;	/* CRUISE rounds with <75% bw vs filter */
	};
	cubo_u8  flags;			/* enum cubo_flags */
	cubo_u8  ca_state_prev;		/* Last seen enum cubo_ca_state */
};

/* Tunable parameters (populated from kernel module_param or defaults) */
struct cubo_params {
	cubo_u32 startup_gain;		/* Pacing/cwnd gain in STARTUP (Q8) */
	cubo_u32 probe_gain;		/* Pacing headroom in CRUISE open (Q8) */
	cubo_u32 delay_brake_pct;	/* Queueing soft-brake % of min_rtt (0=off) */
	cubo_u32 probe_rtt_interval_ms;	/* min_rtt expiration interval (ms) */
	cubo_u32 probe_rtt_duration_ms;	/* PROBE_RTT dwell duration (ms) */
	cubo_u8  tcp_friendliness;	/* 1 = enable RFC 9438 Reno floor */
	cubo_u8  fast_convergence;	/* 1 = enable RFC 9438 fast convergence */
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
	cubo_u32 cwnd_cnt;		/* Current snd_cwnd_cnt */
	cubo_u32 cwnd_clamp;		/* Max allowed cwnd */
	cubo_u32 ssthresh;		/* Current snd_ssthresh */
	cubo_u32 packets_in_flight;	/* tcp_packets_in_flight(tp) */
	cubo_u32 prior_cwnd;		/* tp->prior_cwnd */

	cubo_u8  ca_state;		/* enum cubo_ca_state */
	cubo_u8  is_app_limited;	/* rs->is_app_limited */
	cubo_u8  is_cwnd_limited;	/* tcp_is_cwnd_limited(sk) */
};

/* Output decisions to apply back onto struct sock / struct tcp_sock */
struct cubo_ack_out {
	cubo_u64 pacing_rate;		/* New sk_pacing_rate (B/s) */
	cubo_u32 cwnd;			/* New snd_cwnd (segments) */
	cubo_u32 cwnd_cnt;		/* New snd_cwnd_cnt */
};

static inline void cubo_params_init_defaults(struct cubo_params *p)
{
	p->startup_gain = CUBO_STARTUP_GAIN;
	p->probe_gain = CUBO_PROBE_GAIN;
	p->delay_brake_pct = CUBO_DEFAULT_DELAY_BRAKE_PCT;
	p->probe_rtt_interval_ms = CUBO_PROBE_RTT_INTERVAL_MS;
	p->probe_rtt_duration_ms = CUBO_PROBE_RTT_DURATION_MS;
	p->tcp_friendliness = 1;
	p->fast_convergence = 1;
}

/* Windowed max filter & math helpers exposed for unit testing */
cubo_u32 cubo_minmax_get(const struct cubo_minmax *m);
cubo_u32 cubo_minmax_reset(struct cubo_minmax *m, cubo_u32 t, cubo_u32 meas);
cubo_u32 cubo_minmax_running_max(struct cubo_minmax *m, cubo_u32 win,
				 cubo_u32 t, cubo_u32 meas);
cubo_u32 cubo_cbrt64(cubo_u64 x);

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

void cubo_core_on_tx_start(struct cubo_state *c, cubo_u8 is_app_limited,
			   cubo_u32 mss, cubo_u64 max_pacing_rate,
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
