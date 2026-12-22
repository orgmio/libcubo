// SPDX-License-Identifier: GPL-2.0-only
#include "cubo_core.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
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
	assert(s.next == 84 && o.bandwidth == 1562500 && o.bdp == 100 && o.cwnd == 400);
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
