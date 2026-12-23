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
	s.phase = phase;
	for (unsigned i = 0; i <= 8; i++) {
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
		assert(s.phase == phase);
		if (i < 8)
			assert(!s.ceiling[0] && !s.ceiling[1] && !s.ceiling[2]);
		a.now += 10000;
	}
	if (phase == FAST_START)
		assert(o.pacing_rate == 62500000 / 64 * 64);
	else
		assert(o.cwnd >= 4 * o.bdp);
	a.rtt += 5000;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == phase);
	a.now += 10000;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == DRAIN && o.pacing_rate == 37500000);
	a.inflight = 100;
	a.now += 10000;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == CRUISE);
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
