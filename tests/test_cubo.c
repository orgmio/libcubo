// SPDX-License-Identifier: GPL-2.0-only
#include "cubo_core.h"
#include <assert.h>
#include <stdio.h>

/* 每 10 ms 确认 320 包，跨过时间和累计交付水位的回绕点。 */
static void early_brake(enum cubo_phase phase)
{
	struct cubo_state s;
	struct cubo_output o;
	struct cubo_input a = {
		.now = 0xffff0000, .delivered = 0xfffffc00, .prior = 0xfffffc00,
		.acked = 320, .sample = 5120, .mss = 1250, .rtt = 160000, .srtt = 160000,
		.ack_span = 160000, .cwnd = 8000, .inflight = 2048, .pacing_rate = 60000000,
	};
	cubo_init(&s, &a);
	if (phase == ACTIVE_PROBE) {
		/* 先建立基线带宽 B，避免 ACTIVE_PROBE 在 t=1R 因 baseline==0 误判连击成功。 */
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
		a.now += 10000;
		a.prior = a.delivered;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
		s.phase = ACTIVE_PROBE;
		s.since = a.now - a.rtt * 3 / 4;
		s.sampling = s.windows = s.excess = s.queued = 0;
		s.baseline[0] = s.bw;
		s.baseline[1] = s.bw >> 8;
		s.baseline[2] = s.bw >> 16;
		a.now += 10000;
	}
	for (unsigned i = 0; i <= 8; i++) {
		a.rtt = (phase == FAST_START && i == 8) ? 165000 : 160000;
		a.acked = (phase == FAST_START && i == 8) ? 160 : 320;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
		assert(s.phase == phase);
		if (i < 8)
			assert(!s.ceiling[0] && !s.ceiling[1] && !s.ceiling[2]);
		if (phase == FAST_START && i == 7) {
			/* 在第 7 拍与第 8 拍之间插入 5ms (< R/16=10ms) 排队首拍，
			 * 把 320 包拆成 160+160，让第 8 拍凑满 40ms 短窗同时满足两拍排队
			 * (signal=1) 但尚未满 R/16。 */
			a.now += 5000;
			a.rtt = 165000;
			a.acked = 160;
			a.delivered += a.acked;
			cubo_on_ack(&s, &a, &o);
			assert(s.phase == phase && !s.ceiling[0] && !s.ceiling[1] && !s.ceiling[2]);
			a.now += 5000;
		} else {
			a.now += 10000;
		}
	}
	a.acked = 320;
	if (phase == FAST_START) {
		assert(o.pacing_rate == 62500000 / 64 * 64);
		a.rtt = 165000;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
	} else {
		assert(o.cwnd >= 4 * o.bdp);
		a.rtt = 165000;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
		assert(s.phase == phase);
		a.now += 10000;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
	}
	assert(s.phase == DRAIN && o.pacing_rate == 37500000);
	a.inflight = 100;
	a.now += 10000;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == CRUISE);
}

/* ACTIVE_PROBE 前 1 R 不得因旧巡航回包触发短窗制动，无排队 FAST_START 不锁 ceiling。 */
static void brake_guards(void)
{
	struct cubo_state s;
	struct cubo_output o = {0};
	struct cubo_input a = {
		.now = 0, .rtt = 100000, .srtt = 100000, .mss = 1250,
		.acked = 40, .sample = 800, .ack_span = 100000,
		.inflight = 2400, .cwnd = 4000, .pacing_rate = 16000000,
	};
	cubo_init(&s, &a);
	s.phase = ACTIVE_PROBE;
	s.step = 1;
	s.since = a.now;
	for (unsigned i = 1; i <= 18; i++) {
		a.now = i * 5000; /* <= 90 ms < 1 R */
		a.rtt = (i >= 11 && i <= 14) ? 103000 : 100000;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
		assert(s.phase == ACTIVE_PROBE && !s.ceiling[0] && !s.ceiling[1] && !s.ceiling[2]);
	}
	/* 无排队（含纯随机丢包）的高 BDP FAST_START 不得因累计 8 窗锁死 ceiling。 */
	a = (struct cubo_input){
		.now = 0, .rtt = 120000, .srtt = 120000, .mss = 1250,
		.acked = 100, .sample = 2400, .ack_span = 120000,
		.inflight = 3000, .cwnd = 8000, .pacing_rate = 60000000,
	};
	cubo_init(&s, &a);
	for (unsigned i = 0; i < 40; i++) {
		a.now += 10000;
		a.lost = (i % 4 == 0) ? 5 : 0; /* 5% 无排队随机丢包 */
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
		assert(s.phase == FAST_START && !s.ceiling[0] && !s.ceiling[1] && !s.ceiling[2]);
		assert(o.cwnd >= 4 * o.bdp);
	}
}

/* 满载巡航 (cwnd = 4 BDP, inflight ≈ 1 BDP) 波动不得误判低负载而污染基线 RTT。 */
static void measure_full_load_guard(void)
{
	struct cubo_state s;
	struct cubo_output o = {0};
	struct cubo_input a = {
		.now = 0, .rtt = 100000, .srtt = 100000, .mss = 1250,
		.acked = 800, .sample = 800, .ack_span = 100000,
		.inflight = 800, .cwnd = 3200, .pacing_rate = 10000000,
	};
	cubo_init(&s, &a);
	a.now = 100000;
	a.delivered = 800;
	cubo_on_ack(&s, &a, &o);
	assert(s.rtt == 100000 && o.bdp == 800);
	s.phase = CRUISE;
	s.since = a.now;
	a.cwnd = 3200; /* 4 * BDP -> old cwnd/4 == 800 == full load */
	a.rtt = 120000;
	a.srtt = 115000;
	for (unsigned i = 0; i < 12; i++) {
		a.now += 5000;
		a.inflight = (i & 1) ? 790 : 810; /* 绕 1.0 BDP 上下波动 */
		a.acked = 40;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
	}
	assert(s.rtt == 100000 && s.samples == 0);
}

/* cubo_on_loss 在内核降 cwnd=1 前保存窗口；cubo_on_undo 解除虚假慢排空与 CUT。 */
static void loss_undo_hooks(void)
{
	struct cubo_state s;
	struct cubo_output o = {0};
	struct cubo_input a = {
		.now = 0, .rtt = 100000, .srtt = 100000, .mss = 1250,
		.acked = 800, .sample = 800, .ack_span = 100000,
		.inflight = 800, .cwnd = 2000, .pacing_rate = 10000000,
	};
	cubo_init(&s, &a);
	a.now = 100000;
	a.delivered = 800;
	cubo_on_ack(&s, &a, &o);
	/* 模拟 tcp_enter_loss(): 先触发 set_state(TCP_CA_Loss)，随后内核将 snd_cwnd 降为 1。 */
	cubo_on_loss(&s, 2000);
	a.now += 100000;
	a.ca = CUBO_LOSS;
	a.cwnd = 1;
	a.prior = a.delivered;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
	assert(o.reduced && o.ssthresh == 1700 && s.phase == DRAIN);
	/* 模拟虚假超时恢复：撤销 CUT 与慢排空。 */
	cubo_on_undo(&s, a.now + 10000);
	assert(s.phase == CRUISE && s.saved == 0);
	a.now += 20000;
	a.ca = CUBO_CWR;
	a.cwnd = 1800;
	cubo_on_ack(&s, &a, &o);
	assert(o.reduced && o.ssthresh == 1530);
}

/* 稳定长连接跨越 71.58 分钟不回绕 age；LFN 超过 u16 包数时等比例缩放保比例。 */
static void long_conn_wrap_and_u16_scale(void)
{
	struct cubo_state s;
	struct cubo_output o = {0};
	struct cubo_input a = {
		.now = 0, .rtt = 100000, .srtt = 100000, .mss = 1250,
		.acked = 800, .sample = 800, .ack_span = 100000,
		.inflight = 800, .cwnd = 3200, .pacing_rate = 10000000,
	};
	cubo_init(&s, &a);
	a.now = 100000;
	a.delivered = 800;
	cubo_on_ack(&s, &a, &o);
	s.phase = CRUISE;
	s.since = a.now;
	/* 每次推进 10 分钟（600s），RTT 略高于基线但不超 1.3R，跨过 72 分钟（> 2^32 us），
	 * 保持 age 饱和 >= 45s 而不回绕归零。 */
	a.rtt = 105000;
	a.srtt = 105000;
	for (unsigned i = 0; i < 8; i++) {
		a.now += 600000000U;
		a.app_limited = 1;
		a.acked = 10;
		a.delivered += 10;
		cubo_on_ack(&s, &a, &o);
	}
	assert(s.phase == CRUISE);
	a.app_limited = 0;
	a.now += 100000;
	a.srtt = 140000;
	a.rtt = 140000;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == REF_RTT);

	/* 10 Gbps LFN 单轮 120,000 包（跨越 u16 65535），10% 丢包比例应保持稳定。 */
	a = (struct cubo_input){
		.now = 0, .rtt = 100000, .srtt = 100000, .mss = 1250,
		.ack_span = 100000, .inflight = 100000, .cwnd = 200000,
		.pacing_rate = 1500000000ULL,
	};
	cubo_init(&s, &a);
	for (unsigned i = 0; i < 4; i++) {
		a.now += 20000;
		a.acked = 27000;
		a.lost = 3000;
		a.sample = 27000;
		a.prior = 0; /* 保持在同一轮 */
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
	}
	/* 真实丢包比 l/(d+l) = 10%，等比例缩放后误差应很小（9%~11%）。 */
	unsigned total = s.delivered + s.lost;
	assert(total > 0 && s.lost * 100 >= total * 9 && s.lost * 100 <= total * 11);
}

/* REF_RTT 在 RTT 上移 >30% 或超时无样本时均不得活锁，并应在 3 次冷却后完成上调。 */
static void ref_rtt_cooldown(void)
{
	struct cubo_state s;
	struct cubo_output o = {0};
	struct cubo_input a = {
		.now = 0, .rtt = 100000, .srtt = 100000, .mss = 1250,
		.acked = 800, .sample = 800, .ack_span = 100000,
		.inflight = 800, .cwnd = 1000, .pacing_rate = 10000000,
	};
	cubo_init(&s, &a);
	a.now = 100000;
	a.delivered = 800;
	cubo_on_ack(&s, &a, &o);
	s.phase = CRUISE;
	s.since = a.now;
	/* 45s 后 RTT 切到 140ms：首次 REF_RTT 采到第 1 个样本后回 CRUISE，进入 10s 冷却。 */
	a.now = 45200000;
	a.rtt = 140000;
	a.srtt = 140000;
	a.prior = a.delivered;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == REF_RTT);
	a.now += 10000;
	a.inflight = 100;
	a.cwnd = o.cwnd;
	a.delivered += 40;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == CRUISE && s.samples == 1 && s.rtt == 100000);
	/* 紧接着的密集 ACK 不得立刻重入 REF_RTT。 */
	a.now += 5000;
	a.cwnd = o.cwnd;
	a.delivered += 40;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == CRUISE);
	/* 经过两次 10s 冷却与高负载清 LOW 后，第 3 次样本将基线 RTT 上调至 140ms。 */
	for (int round = 0; round < 2; round++) {
		a.now += 10000000;
		a.inflight = 1600;
		a.cwnd = 3200;
		a.delivered += 40;
		cubo_on_ack(&s, &a, &o);
		assert(s.phase == REF_RTT);
		a.now += 10000;
		a.inflight = 100;
		a.cwnd = o.cwnd;
		a.delivered += 40;
		cubo_on_ack(&s, &a, &o);
		assert(s.phase == CRUISE);
	}
	assert(s.rtt == 140000);
	/* 持续排队导致 REF_RTT 超时无样本时，退回 45s 冷却不得紧接着重入。 */
	a.now += 45100000;
	a.rtt = 200000;
	a.srtt = 200000;
	a.inflight = 1600;
	a.cwnd = 3200;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == REF_RTT);
	a.now += 400000; /* > max(150ms, 2.5*140ms) */
	a.inflight = 1600;
	a.cwnd = o.cwnd;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == CRUISE && s.rtt == 140000);
	a.now += 10000;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == CRUISE);
}

/* cubo_on_tx_start() 仅在已建链后触发一次 idle_restart，保护 RTT/带宽并不影响新建连接。 */
static void tx_start_idle(void)
{
	struct cubo_state s;
	struct cubo_output o = {0};
	struct cubo_input a = {
		.now = 0, .rtt = 100000, .srtt = 100000, .mss = 1250,
		.acked = 800, .sample = 800, .ack_span = 100000, .cwnd = 100,
	};
	cubo_init(&s, &a);
	cubo_on_tx_start(&s);
	assert(!s.idle);
	a.now = 100000;
	a.delivered = 800;
	cubo_on_ack(&s, &a, &o);
	assert(s.rtt == 100000 && o.bandwidth == 156250);
	cubo_on_tx_start(&s);
	assert(s.idle);
	a.now += 500000;
	a.rtt = 50000;
	a.cwnd = 50;
	cubo_on_ack(&s, &a, &o);
	assert(!s.idle && s.rtt == 100000 && o.cwnd == 50 && o.pacing_rate == 10000000);
}

static void limited_feedback(void)
{
	struct cubo_state s;
	struct cubo_output o;
	struct cubo_input a = {.mss = 1250, .rtt = 160000, .acked = 320, .inflight = 3000,
			       .pacing_rate = 60000000};
	cubo_init(&s, &a);
	for (unsigned i = 0; i < 5; i++) {
		a.now += 40000;
		a.delivered += 1280;
		a.rwnd_limited = i == 2;
		cubo_on_ack(&s, &a, &o);
		assert(s.excess <= 1 && s.phase == FAST_START);
	}
	assert(s.excess == 1);
	a.idle_restart = 1;
	cubo_on_ack(&s, &a, &o);
	assert(!s.sampling && !s.excess);
}

int main(void)
{
	early_brake(FAST_START);
	early_brake(ACTIVE_PROBE);
	brake_guards();
	measure_full_load_guard();
	loss_undo_hooks();
	long_conn_wrap_and_u16_scale();
	ref_rtt_cooldown();
	tx_start_idle();
	limited_feedback();
	struct cubo_state s;
	struct cubo_output o;
	struct cubo_input a = {.now = 0xffffff00, .delivered = 0xfffffff0, .cwnd = 10};
	cubo_init(&s, &a);
	cubo_on_ack(&s, &a, &o);
	assert(!o.bandwidth && !o.pacing_rate && o.cwnd == 10);
	a.now = 1000;
	a.rtt = 1000;
	a.mss = 1000;
	a.acked = a.sample = 100;
	a.prior = a.delivered;
	a.delivered += 100;
	a.send_span = 500;
	a.ack_span = 800;
	cubo_on_ack(&s, &a, &o);
	assert(s.next == 84 && o.bandwidth == 1562500 && o.bdp == 100 && o.cwnd == 450);
	a.sample = 0xffffffff;
	a.mss = 0xffffffff;
	a.rate_limit = 3000;
	a.rwnd = 5;
	cubo_on_ack(&s, &a, &o);
	assert(o.bandwidth == 0xffffffff && o.pacing_rate == 3000 && o.cwnd == 4);
	s.rtt = a.rtt = 0xffffffff;
	a.mss = 1;
	cubo_on_ack(&s, &a, &o);
	assert(o.bdp == 0xffffffff && o.cwnd == 5);
	a = (struct cubo_input){.rtt = 100000,
				.mss = 1250,
				.sample = 800,
				.acked = 800,
				.ack_span = 100000,
				.delivered = 800,
				.cwnd = 800,
				.inflight = 800};
	cubo_init(&s, &a);
	cubo_on_ack(&s, &a, &o);
	assert(o.bandwidth == 156250);
	a.sample = 400;
	/* Hold cruise in Recovery to isolate 16 valid rounds from drain echoes. */
	s.phase = CRUISE;
	a.ca = CUBO_RECOVERY;
	for (int i = 0; i < 17; i++) {
		a.now += 100000;
		a.prior = a.delivered;
		a.delivered += 800;
		cubo_on_ack(&s, &a, &o);
		assert(o.bandwidth == (i < 16 ? 156250 : 78125));
	}
	for (int i = 0; i < 3; i++) {
		a.rtt = 110000;
		a.inflight = 5;
		for (int j = 0; j < 4; j++)
			cubo_on_ack(&s, &a, &o);
		assert(s.rtt == (i < 2 ? 100000 : 110000));
		a.inflight = 800;
		cubo_on_ack(&s, &a, &o);
	}
	printf("PASS state=%zu bytes, wrap, empty, overflow, peak expiry, RTT\n", sizeof(s));
}
