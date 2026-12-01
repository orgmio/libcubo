/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * tcp_cubo.c - Linux kernel TCP congestion control module for cubo
 *
 * cubo combines BBR-style fast startup & pacing with CUBIC-style steady-state
 * bandwidth probing so modern connections start fast without sacrificing peak
 * throughput.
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

static uint param_startup_gain __read_mostly = CUBO_STARTUP_GAIN;
module_param_named(startup_gain, param_startup_gain, uint, 0644);
MODULE_PARM_DESC(startup_gain,
		 "STARTUP pacing/cwnd gain in 1/256 units (default 739 ~= 2.885x)");

static uint param_probe_gain __read_mostly = CUBO_PROBE_GAIN;
module_param_named(probe_gain, param_probe_gain, uint, 0644);
MODULE_PARM_DESC(probe_gain,
		 "CRUISE pacing headroom gain in 1/256 units (default 272 = 1.0625x)");

static uint param_delay_brake_pct __read_mostly = CUBO_DEFAULT_DELAY_BRAKE_PCT;
module_param_named(delay_brake_pct, param_delay_brake_pct, uint, 0644);
MODULE_PARM_DESC(delay_brake_pct,
		 "Soft delay brake threshold in % of min_rtt (0=disabled, default 250)");

static uint param_probe_rtt_interval_ms __read_mostly = CUBO_PROBE_RTT_INTERVAL_MS;
module_param_named(probe_rtt_interval_ms, param_probe_rtt_interval_ms, uint, 0644);
MODULE_PARM_DESC(probe_rtt_interval_ms,
		 "min_rtt refresh interval in milliseconds (default 10000)");

static uint param_probe_rtt_duration_ms __read_mostly = CUBO_PROBE_RTT_DURATION_MS;
module_param_named(probe_rtt_duration_ms, param_probe_rtt_duration_ms, uint, 0644);
MODULE_PARM_DESC(probe_rtt_duration_ms,
		 "PROBE_RTT dwell duration in milliseconds (default 200)");

static uint param_tcp_friendliness __read_mostly = 1;
module_param_named(tcp_friendliness, param_tcp_friendliness, uint, 0644);
MODULE_PARM_DESC(tcp_friendliness,
		 "Enable RFC 9438 Reno-friendly floor in CRUISE (default 1)");

static uint param_fast_convergence __read_mostly = 1;
module_param_named(fast_convergence, param_fast_convergence, uint, 0644);
MODULE_PARM_DESC(fast_convergence,
		 "Enable RFC 9438 fast convergence on loss (default 1)");

static void cubo_load_params(struct cubo_params *p)
{
	p->startup_gain = clamp_t(u32, READ_ONCE(param_startup_gain), 256U, 2048U);
	p->probe_gain = clamp_t(u32, READ_ONCE(param_probe_gain), 256U, 1024U);
	p->delay_brake_pct = min_t(u32, READ_ONCE(param_delay_brake_pct), 10000U);
	p->probe_rtt_interval_ms = clamp_t(u32, READ_ONCE(param_probe_rtt_interval_ms),
					   1000U, 600000U);
	p->probe_rtt_duration_ms = clamp_t(u32, READ_ONCE(param_probe_rtt_duration_ms),
					   20U, 2000U);
	p->tcp_friendliness = READ_ONCE(param_tcp_friendliness) ? 1 : 0;
	p->fast_convergence = READ_ONCE(param_fast_convergence) ? 1 : 0;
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
	in.cwnd_cnt = tp->snd_cwnd_cnt;
	in.cwnd_clamp = tp->snd_cwnd_clamp;
	in.ssthresh = tp->snd_ssthresh;
	in.packets_in_flight = tcp_packets_in_flight(tp);
	in.prior_cwnd = tp->prior_cwnd;
	in.ca_state = inet_csk(sk)->icsk_ca_state;
	in.is_app_limited = rs->is_app_limited ? 1 : 0;
	in.is_cwnd_limited = tcp_is_cwnd_limited(sk) ? 1 : 0;

	cubo_core_on_ack(ca, &params, &in, &out);

	if (out.cwnd != in.cwnd)
		cubo_snd_cwnd_set(tp, out.cwnd);
	tp->snd_cwnd_cnt = out.cwnd_cnt;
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
	u64 new_pace = 0;

	cubo_core_on_tx_start(ca, tp->app_limited ? 1 : 0, tp->mss_cache,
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
	/* Match BBR's 1.2 Mbps threshold: 1 seg at low rate, 2 segs at high rate */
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

#ifndef CUBO_VERSION
#define CUBO_VERSION "0.0.1"
#endif

MODULE_AUTHOR("libcubo contributors");
MODULE_LICENSE("GPL v2");
MODULE_VERSION(CUBO_VERSION);
MODULE_DESCRIPTION("TCP cubo (BBR-startup/pacing + CUBIC steady-state hybrid)");
MODULE_ALIAS("tcp_cubo");
