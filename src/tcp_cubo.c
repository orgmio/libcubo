// SPDX-License-Identifier: GPL-2.0-only
/* Linux TCP adapter. All congestion-control decisions live in cubo_core.c. */
#include <linux/module.h>
#include <net/tcp.h>
#include "cubo_core.h"

static_assert(sizeof(struct cubo_state) <= ICSK_CA_PRIV_SIZE);

static enum cubo_ca cubo_ca_state(const struct sock *sk)
{
	switch (inet_csk(sk)->icsk_ca_state) {
	case TCP_CA_Recovery:
		return CUBO_RECOVERY;
	case TCP_CA_CWR:
		return CUBO_CWR;
	case TCP_CA_Loss:
		return CUBO_LOSS;
	default:
		return CUBO_OPEN;
	}
}

static void cubo_tcp_init(struct sock *sk)
{
	const struct tcp_sock *tp = tcp_sk(sk);
	struct cubo_input in = {
		.now = (u32)tp->tcp_mstamp,
		.delivered = tp->delivered,
	};

	cubo_init(inet_csk_ca(sk), &in);
	cmpxchg(&sk->sk_pacing_status, SK_PACING_NONE, SK_PACING_NEEDED);
}

/* TCP asks for a threshold before cong_control sees the loss sample.
 * Preserve the current value until the core issues a one-shot reduction. */
static u32 cubo_ssthresh(struct sock *sk)
{
	return tcp_sk(sk)->snd_ssthresh;
}

static void cubo_control(struct sock *sk,
#if CUBO_HAVE_CONG_CONTROL_FLAGS
			 u32 ack, int flag,
#endif
			 const struct rate_sample *rs)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct cubo_state *state = inet_csk_ca(sk);
	struct cubo_output out;
	u32 mss = max(tp->mss_cache, 1U);
	u32 window = tp->snd_wnd / mss;
	unsigned long rate = READ_ONCE(sk->sk_pacing_rate);
	struct cubo_input in = {
		.now = (u32)tp->tcp_mstamp,
		.rtt = rs->rtt_us > 0 ? min_t(long, rs->rtt_us, U32_MAX) : 0,
		.srtt = tp->srtt_us >> 3,
		.mss = mss,
		.delivered = tp->delivered,
		.prior = rs->prior_delivered,
		.acked = rs->acked_sacked,
		.lost = max(rs->losses, 0),
		.inflight = tcp_packets_in_flight(tp),
		.cwnd = tcp_snd_cwnd(tp),
		.cwnd_limit = tp->snd_cwnd_clamp,
		.rwnd = max(window, 1U),
		.pacing_rate = rate == ~0UL ? 0 : rate,
		.rate_limit = READ_ONCE(sk->sk_max_pacing_rate),
		.ca = cubo_ca_state(sk),
		.app_limited = rs->is_app_limited,
	};

#if CUBO_HAVE_CONG_CONTROL_FLAGS
	(void)ack;
	(void)flag;
#endif
	in.rwnd_limited = window < in.cwnd && rs->prior_in_flight >= window;
	if (rs->interval_us > 0 && rs->delivered > 0) {
		in.sample = rs->delivered;
		in.send_span = rs->snd_interval_us;
		in.ack_span = rs->rcv_interval_us;
		/* Linux reports new losses per ACK, not per sample interval.
		 * Only use them directly when the two accounting windows match. */
		if (in.prior == in.delivered - in.acked)
			in.sample_lost = in.lost;
	}
	cubo_on_ack(state, &in, &out);
	tcp_snd_cwnd_set(tp, out.cwnd);
	if (out.reduced)
		WRITE_ONCE(tp->snd_ssthresh, out.ssthresh);
	if (out.pacing_rate)
		WRITE_ONCE(sk->sk_pacing_rate, (unsigned long)out.pacing_rate);
}

static struct tcp_congestion_ops cubo_ops __read_mostly = {
	.name = "cubo",
	.owner = THIS_MODULE,
	.init = cubo_tcp_init,
	.cong_control = cubo_control,
	.ssthresh = cubo_ssthresh,
	.undo_cwnd = tcp_reno_undo_cwnd,
};

static int __init cubo_register(void)
{
	return tcp_register_congestion_control(&cubo_ops);
}

static void __exit cubo_unregister(void)
{
	tcp_unregister_congestion_control(&cubo_ops);
}

module_init(cubo_register);
module_exit(cubo_unregister);
MODULE_LICENSE("GPL");
MODULE_VERSION(CUBO_VERSION);
MODULE_DESCRIPTION("Cubo TCP congestion control");
