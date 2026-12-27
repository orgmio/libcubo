// SPDX-License-Identifier: GPL-2.0-only
#ifndef CUBO_CORE_H
#define CUBO_CORE_H

typedef __UINT64_TYPE__ cubo_u64;
typedef __UINT32_TYPE__ cubo_u32;
typedef __UINT16_TYPE__ cubo_u16;
typedef __UINT8_TYPE__ cubo_u8;

enum cubo_phase { FAST_START, DRAIN, CRUISE, ACTIVE_PROBE, REF_RTT };
enum cubo_ca { CUBO_OPEN, CUBO_RECOVERY, CUBO_CWR, CUBO_LOSS };

struct cubo_input {
	/* Spans and RTTs in us. Zero means unavailable. */
	cubo_u32 now, rtt, srtt, send_span, ack_span, mss;
	/* TCP cumulative delivery and sample-start watermarks, wrap modulo 2^32.
	 * acked and lost are newly credited packets only (including SACK).
	 */
	cubo_u32 delivered, prior, sample, acked, lost, inflight, cwnd;
	cubo_u32 cwnd_limit, rwnd; /* packets, zero means no supplied limit */
	cubo_u32 sample_lost;	   /* losses over the same interval as sample */
	cubo_u64 pacing_rate;	   /* applied rate for the sampled interval, bytes/s */
	cubo_u64 rate_limit;	   /* bytes/s */
	enum cubo_ca ca;
	cubo_u8 app_limited, rwnd_limited, idle_restart;
};

struct cubo_output {
	cubo_u64 pacing_rate;
	cubo_u32 cwnd, ssthresh, bdp, bandwidth; /* bandwidth in 64 B/s */
	cubo_u8 compensated, reduced;
};

struct cubo_state {
	cubo_u16 history[16];
	cubo_u32 sampled, watermark;
	cubo_u8 delivery[3], ceiling[3];
	cubo_u8 windows : 4, excess : 2, sampling : 1, queued : 1;
	cubo_u8 winner : 4, queue_tick : 4;
	cubo_u32 bw, rtt, refreshed, since, next, saved;
	cubo_u8 candidate[3], jitter;
	cubo_u16 delivered, lost, high, measured;
	cubo_u8 peak[3], baseline[3], suspect[3], raw_peak[3], raw_base[3];
	cubo_u8 phase : 3, step : 2, streak : 2, ref_echo : 1;
	cubo_u8 index : 4, stall : 2, idle : 1, shallow : 1;
	cubo_u8 samples : 6, backoff : 2;
	cubo_u8 flags, feedback;
};
_Static_assert(sizeof(struct cubo_state) <= 104, "Cubo private state too large");

void cubo_init(struct cubo_state *, const struct cubo_input *);
void cubo_on_tx_start(struct cubo_state *);
void cubo_on_loss(struct cubo_state *, cubo_u32 cwnd);
void cubo_on_undo(struct cubo_state *, cubo_u32 now);
void cubo_on_ack(struct cubo_state *, const struct cubo_input *, struct cubo_output *);
#endif
