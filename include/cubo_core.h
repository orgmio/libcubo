/* SPDX-License-Identifier: GPL-2.0-only */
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
#define CUBO_START_CWND_MAX 709U /* Keep the flight target near 2.77 BDP. */
#define CUBO_FAST_GAIN		768U	/* 3x fast pipe opening */
#define CUBO_PROBE_GAIN 384U /* ceiling for 1.30, 1.40, 1.50 */
#define CUBO_BW_WIN_ROUNDS 10U
#define CUBO_REF_RTT_INTERVAL_MS 15000U
#define CUBO_REF_RTT_DURATION_MS 200U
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
	CUBO_PHASE_FAST_START, CUBO_PHASE_ACTIVE_PROBE,
	CUBO_PHASE_REF_RTT, CUBO_PHASE_DRAIN
};

enum cubo_flags {
	CUBO_FLAG_HAS_RTT = 1U,
	CUBO_FLAG_ROUND_START = 2U,
	CUBO_FLAG_IDLE_RESTART = 4U,
	CUBO_FLAG_EPISODE_CUT = 8U,
	CUBO_FLAG_PROBE_ACTIVE = 16U,
	CUBO_FLAG_REF_RTT_DRAINED = 32U,
	CUBO_DRAINING = 64U,
	CUBO_WAIT = 128U,
	CUBO_MEASURE = 256U,
	CUBO_SKIM = 512U,
	CUBO_SKIM_DONE = 1024U,
	CUBO_LIMITED = 2048U,
	CUBO_PROBE_OK = 4096U,
	CUBO_RESTRICTED = 8192U,
	CUBO_RESTORE = 16384U,
	CUBO_RETRY = 32768U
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
	struct cubo_minmax max_bw;
	cubo_u32 target_rate, round_bw_hi; /* 64 B/s */
	cubo_u32 min_rtt_us, min_rtt_stamp_ms;
	cubo_u32 next_rtt_delivered, round_cnt, saved_cwnd;
	cubo_u32 phase_start_us; /* elapsed time uses unsigned subtraction */
	union {
		cubo_u32 fast_base_bw;
		cubo_u32 safe_rate;
	};
	cubo_u32 probe_delivered, candidate_us, shrink_bw, measure_delivered;
	cubo_u16 flags, round_delivered, round_losses;
	cubo_u8 samples, elevated;
	cubo_u8 phase : 4, replacing : 1, recovery_probe : 1, rate_capped : 2;
	cubo_u8 ca_state_prev;
	cubo_u8 step : 2, stall_rounds : 3, queued : 2, startup_guard : 1;
	cubo_u8 candidates : 2, wait_rounds : 3, policer : 1, lossy : 2;
};

struct cubo_params {
	cubo_u32 startup_gain, probe_gain;
	cubo_u32 probe_rtt_interval_ms, probe_rtt_duration_ms;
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
