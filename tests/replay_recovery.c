// SPDX-License-Identifier: GPL-2.0-only
/* Independent recovery feedback replay. See docs/FLOW.md for assumptions. */
#include <assert.h>
#include <stdio.h>
#include "cubo_core.h"

_Static_assert(sizeof(struct cubo_state) <= 88, "TCP private state overflow");

enum {
	MSS = 1400, RATE = 14000000, TICK_US = 100, DELAY = 1120,
	SLICE = 200000, SLICES = 6,
};

static void init(struct cubo_state *c, const struct cubo_params *p)
{
	cubo_core_init(c, 1000, 100000, 2500, MSS, 0, p, NULL);
	cubo_minmax_reset(&c->max_bw, 0, RATE >> CUBO_BW_SHIFT);
	c->phase = CUBO_PHASE_ACTIVE_PROBE;
	c->flags |= CUBO_WAIT;
	c->wait_rounds = 4;
}

/* At most one packet per tick. Every Nth transmission costs pacing
 * credit but contributes no delivery. No queue or application stalls.
 * First isolate pacing with a sliding delivery sample. Then also delay
 * ACKs by a full RTT and enforce the returned congestion window.
 */
static double replay(unsigned offset, bool windowed, unsigned period)
{
	struct cubo_params p;
	struct cubo_state c;
	struct cubo_ack_in a = {
		.mss = MSS, .cwnd = 2500, .ssthresh = 2500,
		.ca_state = CUBO_CA_RECOVERY, .srtt_us = DELAY * TICK_US,
		.rs_rtt_us = DELAY * TICK_US, .rs_interval_us = DELAY * TICK_US,
		.current_pacing_rate = RATE,
	};
	struct cubo_ack_out out;
	struct flight {
		unsigned prior, count, losses;
	} ring[DELAY + 1] = {0};
	unsigned sent = 0, count = 0, losses = 0, reported = 0, last = 0;
	unsigned delivered = 0, credit = 0;
	double worst = 112;

	cubo_params_init_defaults(&p);
	init(&c, &p);
	printf("%s/%u %u", windowed ? "window" : "pacing", period, offset);
	for (unsigned i = 1; i <= SLICES * SLICE; i++) {
		struct flight old = ring[(i + 1) % (DELAY + 1)];
		unsigned flight = count + losses - delivered - reported;

		if (!windowed || flight < a.cwnd) {
			credit += cubo_min(a.current_pacing_rate, (cubo_u64)RATE);
			if (credit >= RATE) {
				credit -= RATE;
				if ((++sent + offset * 11) % period == 0)
					losses++;
				else
					count++;
			}
		}
		ring[i % (DELAY + 1)] = (struct flight){ delivered, count, losses };
		delivered = windowed ? old.count : count;
		if (i > DELAY && (delivered >= a.delivered + 10 ||
				  (windowed && delivered > a.delivered && a.cwnd <= 10))) {
			unsigned total = windowed ? old.losses : losses;

			a.now_us = i * TICK_US;
			a.prior_delivered = windowed ? old.prior : old.count;
			a.acked_sacked = delivered - a.delivered;
			a.delivered = delivered;
			a.rs_delivered = delivered - a.prior_delivered;
			a.packets_in_flight = windowed ? sent - delivered - total : a.rs_delivered;
			a.rs_losses = total - reported;
			reported = total;
			cubo_core_on_ack(&c, &p, &a, &out);
			a.cwnd = out.cwnd;
			a.current_pacing_rate = out.pacing_rate;
		}
		if (!(i % SLICE)) {
			double mbps = (delivered - last) * MSS * 8.0 / (SLICE * TICK_US);

			printf(" %.2f", mbps);
			worst = cubo_min(worst, mbps);
			last = delivered;
		}
	}
	printf(" min_rtt=%u losses=%u\n", c.min_rtt_us, losses);
	if (windowed)
		assert(c.min_rtt_us == DELAY * TICK_US);
	return worst;
}

/* Present a completed round with a 1% delivery deficit. Only sparse loss
 * in unrestricted recovery can renew the previous peak's timestamp.
 */
static void check_budget(const struct cubo_params *p)
{
	enum { SPARSE, SEVERE, CWR, LOSS, POLICER, DEEP, CAPPED, QUEUED, LIMITED, END };
	const unsigned bw = RATE >> CUBO_BW_SHIFT;

	for (unsigned mode = SPARSE; mode < END; mode++) {
		struct cubo_state c;
		struct cubo_ack_in a = {
			.now_us = 120000, .srtt_us = 112000, .rs_rtt_us = 112000,
			.mss = MSS, .cwnd = 2500, .ssthresh = 2500, .acked_sacked = 1,
			.ca_state = CUBO_CA_RECOVERY, .delivered = 1001,
		};
		struct cubo_ack_out out;

		init(&c, p);
		c.ca_state_prev = CUBO_CA_RECOVERY;
		c.lossy = 1;
		c.samples = 100;
		c.round_delivered = 990;
		c.round_losses = 10;
		c.round_bw_hi = (bw * 99 + 99) / 100;
		switch (mode) {
		case SEVERE: c.round_delivered = 980; c.round_losses = 20; break;
		case CWR: a.ca_state = CUBO_CA_CWR; break;
		case LOSS: a.ca_state = CUBO_CA_LOSS; break;
		case POLICER: c.policer = 1; break;
		case DEEP: a.srtt_us = 151000; a.cwnd = 800; break;
		case CAPPED: c.rate_capped = 2; break;
		case QUEUED: c.elevated = 91; break;
		case LIMITED: c.flags |= CUBO_LIMITED; break;
		}
		cubo_core_on_ack(&c, p, &a, &out);
		assert(cubo_minmax_get(&c.max_bw) == bw);
		assert(c.max_bw.s[0].t == (mode == SPARSE ? 1U : 0U));
		assert(out.pacing_rate <= RATE);
	}
}

static void check_contraction(const struct cubo_params *p)
{
	struct cubo_state c;
	struct cubo_ack_in a = {
		.now_us = 120000, .srtt_us = 130000, .rs_rtt_us = 130000,
		.mss = MSS, .cwnd = 2500, .ssthresh = 2500, .acked_sacked = 1,
		.ca_state = CUBO_CA_RECOVERY, .delivered = 1001,
	};
	struct cubo_ack_out out;
	const unsigned half = (RATE / 2) >> CUBO_BW_SHIFT;

	init(&c, p);
	for (unsigned i = 0; i < 2; i++) {
		c.samples = c.elevated = 100;
		c.round_delivered = 500;
		c.round_losses = 5;
		c.round_bw_hi = half;
		cubo_core_on_ack(&c, p, &a, &out);
		assert(out.pacing_rate <= RATE / 2);
		assert(c.shrink_bw == (i ? 0 : half));
		a.prior_delivered = a.delivered;
		a.delivered += 500;
		a.now_us += 130000;
	}
	assert(cubo_minmax_get(&c.max_bw) == half);
}

int main(void)
{
	struct cubo_params p;

	cubo_params_init_defaults(&p);
	check_budget(&p);
	check_contraction(&p);
	for (unsigned i = 0; i < 10; i++) {
		double pacing = replay(i, false, 100);
		double window = replay(i, true, 100);

		double three = replay(i, true, 33);
		double five = replay(i, true, 20);

		assert(pacing >= 110.0 && window >= 109.0);
		assert(three >= 83.0 && five >= 70.0);
	}
}
