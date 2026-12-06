/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * tcp_cubo.c - Linux kernel TCP congestion control module for cubo
 *
 * cubo uses fast pipe opening, continuous active bandwidth probing with smart
 * steady-pressure hold, and differentiated loss backoff with a short trial and cooldown for flat RTT.
 */

#include <linux/inet_diag.h>
#include <linux/limits.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/version.h>
#include <net/tcp.h>

#include "cubo_core.h"

#ifndef CUBO_KBUILD_PROBED
#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 18, 0)
#define CUBO_HAVE_TCP_SND_CWND 1
#else
#define CUBO_HAVE_TCP_SND_CWND 0
#endif
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 10, 0)
#define CUBO_HAVE_CONG_CONTROL_FLAGS 1
#else
#define CUBO_HAVE_CONG_CONTROL_FLAGS 0
#endif
#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 1, 0)
#define CUBO_HAVE_CWND_EVENT_TX_START 1
#else
#define CUBO_HAVE_CWND_EVENT_TX_START 0
#endif
#define CUBO_HAVE_MIN_TSO_SEGS 1
#endif

#if CUBO_HAVE_TCP_SND_CWND
static inline u32 cubo_snd_cwnd(const struct tcp_sock *tp)
{
	return tcp_snd_cwnd(tp);
}

static inline void cubo_snd_cwnd_set(struct tcp_sock *tp, u32 val)
{
	tcp_snd_cwnd_set(tp, val);
}
#else
static inline u32 cubo_snd_cwnd(const struct tcp_sock *tp)
{
	return READ_ONCE(tp->snd_cwnd);
}

static inline void cubo_snd_cwnd_set(struct tcp_sock *tp, u32 val)
{
	WARN_ON_ONCE((int)val <= 0);
	WRITE_ONCE(tp->snd_cwnd, val);
}
#endif

static uint param_startup_gain __read_mostly = CUBO_FAST_GAIN;
module_param_named(startup_gain, param_startup_gain, uint, 0644);
MODULE_PARM_DESC(startup_gain,
		 "Fast-start pacing/cwnd gain in 1/256 units (default 709 = 2.77x)");

static uint param_probe_gain __read_mostly = CUBO_PROBE_GAIN;
module_param_named(probe_gain, param_probe_gain, uint, 0644);
MODULE_PARM_DESC(probe_gain,
		 "Continuous active probing gain in 1/256 units (default 340 = 1.33x)");

static uint param_plateau_rounds __read_mostly = CUBO_DEFAULT_PLATEAU_ROUNDS;
module_param_named(plateau_rounds, param_plateau_rounds, uint, 0644);
MODULE_PARM_DESC(plateau_rounds,
		 "Matching lossy rounds before plateau hold (2-31, default 2)");

static uint param_flat_loss_pct __read_mostly = CUBO_DEFAULT_FLAT_LOSS_PCT;
module_param_named(flat_loss_pct, param_flat_loss_pct, uint, 0644);
MODULE_PARM_DESC(flat_loss_pct,
		 "Rate reduction % on sudden loss with flat delay (1-2, default 1)");

static uint param_cong_loss_pct __read_mostly = CUBO_DEFAULT_CONG_LOSS_PCT;
module_param_named(cong_loss_pct, param_cong_loss_pct, uint, 0644);
MODULE_PARM_DESC(cong_loss_pct,
		 "Gentle rate backoff % on queued congestion loss (default 10)");

static uint param_hold_delay_pct __read_mostly = CUBO_DEFAULT_HOLD_DELAY_PCT;
module_param_named(hold_delay_pct, param_hold_delay_pct, uint, 0644);
MODULE_PARM_DESC(hold_delay_pct,
		 "Smart steady-pressure hold threshold in % of min_rtt (0=off, default 225)");

static uint param_probe_rtt_interval_ms __read_mostly = CUBO_REF_RTT_INTERVAL_MS;
module_param_named(probe_rtt_interval_ms, param_probe_rtt_interval_ms, uint, 0644);
MODULE_PARM_DESC(probe_rtt_interval_ms,
		 "min_rtt refresh interval in milliseconds (default 15000)");

static uint param_probe_rtt_duration_ms __read_mostly = CUBO_REF_RTT_DURATION_MS;
module_param_named(probe_rtt_duration_ms, param_probe_rtt_duration_ms, uint, 0644);
MODULE_PARM_DESC(probe_rtt_duration_ms,
		 "REF_RTT dwell duration in milliseconds (default 120)");

static void cubo_load_params(struct cubo_params *p)
{
	p->startup_gain = clamp_t(u32, READ_ONCE(param_startup_gain), 256U, 2048U);
	p->probe_gain = clamp_t(u32, READ_ONCE(param_probe_gain), 257U, 1024U);
	p->plateau_rounds = clamp_t(u32, READ_ONCE(param_plateau_rounds),
				    2U, CUBO_MAX_PLATEAU_ROUNDS);
	p->flat_loss_pct = clamp_t(u32, READ_ONCE(param_flat_loss_pct), 1U, 2U);
	p->cong_loss_pct = clamp_t(u32, READ_ONCE(param_cong_loss_pct), 5U, 70U);
	p->hold_delay_pct = min_t(u32, READ_ONCE(param_hold_delay_pct), 10000U);
	p->probe_rtt_interval_ms = clamp_t(u32, READ_ONCE(param_probe_rtt_interval_ms),
					   1000U, 600000U);
	p->probe_rtt_duration_ms = clamp_t(u32, READ_ONCE(param_probe_rtt_duration_ms),
					   20U, 2000U);
}

static inline void cubo_apply_pacing(struct sock *sk, u64 rate_bps)
{
	unsigned long pace = min_t(u64, rate_bps, (u64)ULONG_MAX);

	WRITE_ONCE(sk->sk_pacing_rate, max_t(unsigned long, pace, 1UL));
}

static void cubo_init(struct sock *sk)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct cubo_state *ca = inet_csk_ca(sk);
	struct cubo_params params;
	u64 init_pace = 0;

	cubo_load_params(&params);
	cubo_core_init(ca, tp->tcp_mstamp, tp->srtt_us >> 3,
		       cubo_snd_cwnd(tp), tp->mss_cache,
		       READ_ONCE(sk->sk_max_pacing_rate),
		       &params, &init_pace);

	cmpxchg(&sk->sk_pacing_status, SK_PACING_NONE, SK_PACING_NEEDED);
	if (init_pace > 0)
		cubo_apply_pacing(sk, init_pace);
}

static void cubo_handle_cong_control(struct sock *sk, const struct rate_sample *rs)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct cubo_state *ca = inet_csk_ca(sk);
	struct cubo_params params;
	struct cubo_ack_in in;
	struct cubo_ack_out out;

	cubo_load_params(&params);

	in.now_us = tp->tcp_mstamp;
	in.max_pacing_rate = READ_ONCE(sk->sk_max_pacing_rate);
	in.current_pacing_rate = READ_ONCE(sk->sk_pacing_rate);
	in.delivered = tp->delivered;
	in.prior_delivered = rs->prior_delivered;
	in.rs_delivered = rs->delivered > 0 ? (u32)rs->delivered : 0U;
	in.rs_interval_us = (s32)clamp_t(long, rs->interval_us, -1L, (long)S32_MAX);
	in.rs_rtt_us = (s32)clamp_t(long, rs->rtt_us, -1L, (long)S32_MAX);
	in.rs_losses = rs->losses;
	in.acked_sacked = rs->acked_sacked;
	in.srtt_us = tp->srtt_us >> 3;
	in.mss = tp->mss_cache;
	in.cwnd = cubo_snd_cwnd(tp);
	in.cwnd_clamp = tp->snd_cwnd_clamp;
	in.ssthresh = tp->snd_ssthresh;
	in.packets_in_flight = tcp_packets_in_flight(tp);
	in.ca_state = inet_csk(sk)->icsk_ca_state;
	in.is_app_limited = rs->is_app_limited ? 1 : 0;
	in.is_cwnd_limited = tcp_is_cwnd_limited(sk) ? 1 : 0;
	in.is_rwnd_limited = (tp->snd_wnd > 0 &&
			      (u64)in.packets_in_flight * (u64)max_t(u32, in.mss, 1U) +
			      (u64)max_t(u32, in.mss, 1U) >= (u64)tp->snd_wnd) ? 1 : 0;

	cubo_core_on_ack(ca, &params, &in, &out);

	if (out.cwnd != in.cwnd)
		cubo_snd_cwnd_set(tp, out.cwnd);
	tp->snd_cwnd_cnt = 0;
	cubo_apply_pacing(sk, out.pacing_rate);
}

#if CUBO_HAVE_CONG_CONTROL_FLAGS
static void cubo_cong_control(struct sock *sk, u32 ack, int flag,
			      const struct rate_sample *rs)
{
	(void)ack;
	(void)flag;
	cubo_handle_cong_control(sk, rs);
}
#else
static void cubo_cong_control(struct sock *sk, const struct rate_sample *rs)
{
	cubo_handle_cong_control(sk, rs);
}
#endif

static u32 cubo_ssthresh(struct sock *sk)
{
	const struct tcp_sock *tp = tcp_sk(sk);
	struct cubo_state *ca = inet_csk_ca(sk);
	struct cubo_params params;

	cubo_load_params(&params);
	return cubo_core_ssthresh(ca, &params, cubo_snd_cwnd(tp),
				  tp->mss_cache, tp->srtt_us >> 3,
				  inet_csk(sk)->icsk_ca_state);
}

static void cubo_set_state(struct sock *sk, u8 new_state)
{
	const struct tcp_sock *tp = tcp_sk(sk);
	struct cubo_state *ca = inet_csk_ca(sk);

	cubo_core_on_state_change(ca, new_state, cubo_snd_cwnd(tp));
}

static void cubo_tx_start_common(struct sock *sk)
{
	const struct tcp_sock *tp = tcp_sk(sk);
	struct cubo_state *ca = inet_csk_ca(sk);
	struct cubo_params params;
	u64 new_pace = 0;

	cubo_load_params(&params);
	cubo_core_on_tx_start(ca, &params, tp->app_limited ? 1 : 0,
			      tp->mss_cache,
			      READ_ONCE(sk->sk_max_pacing_rate),
			      READ_ONCE(sk->sk_pacing_rate),
			      &new_pace);
	if (new_pace > 0)
		cubo_apply_pacing(sk, new_pace);
}

#if CUBO_HAVE_CWND_EVENT_TX_START
static void cubo_cwnd_event_tx_start(struct sock *sk)
{
	cubo_tx_start_common(sk);
}
#else
static void cubo_cwnd_event(struct sock *sk, enum tcp_ca_event event)
{
	if (event == CA_EVENT_TX_START)
		cubo_tx_start_common(sk);
}
#endif

static u32 cubo_undo_cwnd(struct sock *sk)
{
	const struct tcp_sock *tp = tcp_sk(sk);
	struct cubo_state *ca = inet_csk_ca(sk);

	return cubo_core_undo_cwnd(ca, cubo_snd_cwnd(tp), tp->prior_cwnd);
}

static u32 cubo_sndbuf_expand(struct sock *sk)
{
	(void)sk;
	return 3;
}

#if CUBO_HAVE_MIN_TSO_SEGS
static u32 cubo_min_tso_segs(struct sock *sk)
{
	return READ_ONCE(sk->sk_pacing_rate) < 150000UL ? 1 : 2;
}
#endif

static size_t cubo_get_info(struct sock *sk, u32 ext, int *attr,
			    union tcp_cc_info *info)
{
	if (ext & (1 << (INET_DIAG_BBRINFO - 1))) {
		const struct tcp_sock *tp = tcp_sk(sk);
		const struct cubo_state *ca = inet_csk_ca(sk);
		struct cubo_params params;
		u64 bw = cubo_core_bw_bps(ca);

		cubo_load_params(&params);
		memset(&info->bbr, 0, sizeof(info->bbr));
		info->bbr.bbr_bw_lo = (u32)bw;
		info->bbr.bbr_bw_hi = (u32)(bw >> 32);
		info->bbr.bbr_min_rtt = ca->min_rtt_us;
		info->bbr.bbr_pacing_gain = cubo_core_pacing_gain_q8(
			ca, &params, tp->srtt_us >> 3);
		info->bbr.bbr_cwnd_gain = cubo_core_cwnd_gain_q8(ca, &params);
		*attr = INET_DIAG_BBRINFO;
		return sizeof(info->bbr);
	}
	return 0;
}

static struct tcp_congestion_ops tcp_cubo_cong_ops __read_mostly = {
	.flags		= TCP_CONG_NON_RESTRICTED,
	.name		= "cubo",
	.owner		= THIS_MODULE,
	.init		= cubo_init,
	.cong_control	= cubo_cong_control,
	.ssthresh	= cubo_ssthresh,
	.set_state	= cubo_set_state,
#if CUBO_HAVE_CWND_EVENT_TX_START
	.cwnd_event_tx_start = cubo_cwnd_event_tx_start,
#else
	.cwnd_event	= cubo_cwnd_event,
#endif
	.undo_cwnd	= cubo_undo_cwnd,
#if CUBO_HAVE_MIN_TSO_SEGS
	.min_tso_segs	= cubo_min_tso_segs,
#endif
	.sndbuf_expand	= cubo_sndbuf_expand,
	.get_info	= cubo_get_info,
};

static int __init cubo_register(void)
{
	BUILD_BUG_ON(sizeof(struct cubo_state) > ICSK_CA_PRIV_SIZE);
	return tcp_register_congestion_control(&tcp_cubo_cong_ops);
}

static void __exit cubo_unregister(void)
{
	tcp_unregister_congestion_control(&tcp_cubo_cong_ops);
}

module_init(cubo_register);
module_exit(cubo_unregister);


MODULE_AUTHOR("libcubo contributors");
MODULE_LICENSE("GPL v2");
MODULE_VERSION(CUBO_VERSION);
MODULE_DESCRIPTION("TCP cubo (fast-start + continuous active probing congestion control)");
MODULE_ALIAS("tcp_cubo");
