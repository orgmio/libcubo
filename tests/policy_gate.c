// SPDX-License-Identifier: GPL-2.0-only
/* ACK-level contracts for the recovery and capacity controllers. */
#include <stdio.h>
#include <stdlib.h>
#include "cubo_core.h"

_Static_assert(sizeof(struct cubo_state) <= 88, "socket state exceeds TCP budget");
#define CHECK(expr) do { if (!(expr)) { \
	fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #expr); \
	exit(EXIT_FAILURE); \
} } while (0)

enum { RATE = 10000000, RTT = 40000, MSS = 1250, BDP = 320 };

struct fixture {
	struct cubo_params p;
	struct cubo_state c;
	struct cubo_ack_in in;
};

static struct fixture waiting(void)
{
	struct fixture f = {
		.in = {
			.now_us = 200000, .srtt_us = RTT, .rs_rtt_us = RTT,
			.mss = MSS, .acked_sacked = 1, .cwnd = 400, .ssthresh = 400,
			.packets_in_flight = 399, .ca_state = CUBO_CA_RECOVERY,
			.rs_delivered = BDP - 1, .rs_interval_us = RTT,
		},
	};

	cubo_params_init_defaults(&f.p);
	cubo_core_init(&f.c, 1000, RTT, f.in.cwnd, MSS, 0, &f.p, NULL);
	cubo_minmax_reset(&f.c.max_bw, 0, RATE >> CUBO_BW_SHIFT);
	f.c.phase = CUBO_PHASE_ACTIVE_PROBE;
	f.c.flags |= CUBO_WAIT;
	f.c.next_rtt_delivered = 400;
	f.c.wait_rounds = 4;
	return f;
}

static struct cubo_ack_out ack(struct fixture *f)
{
	struct cubo_ack_out out;

	cubo_core_on_ack(&f->c, &f->p, &f->in, &out);
	CHECK(!f->in.max_pacing_rate || out.pacing_rate <= f->in.max_pacing_rate);
	CHECK(!f->in.cwnd_clamp || out.cwnd <= f->in.cwnd_clamp);
	return out;
}

static void refill_boundary(void)
{
	enum { OK, ONE_ROUND, RTT_RISE, DEEP, QUEUED, SHRINK, CWR, LOSS,
	       APP, RWND, NO_ACK, INVALID, EXTERNAL, PLATEAU, RESTRICTED, END };
	for (unsigned i = OK; i < END; i++) {
		struct fixture f = waiting();
		struct cubo_ack_out out;

		f.c.policer = 1;
		f.c.lossy = 2;
		f.c.safe_rate = RATE / 64 + 4000;
		f.c.round_delivered = 300;
		f.c.round_losses = 2;
		f.in.rs_rtt_us = RTT + RTT / 20;
		switch (i) {
		case PLATEAU: f.c.safe_rate = RATE / 64; break;
		case RESTRICTED: f.c.flags |= CUBO_RESTRICTED; break;
		case ONE_ROUND: f.c.lossy = 1; break;
		case RTT_RISE: f.in.rs_rtt_us++; break;
		case DEEP: f.in.srtt_us = 60001; f.in.cwnd = 200; break;
		case QUEUED: f.c.queued = 1; break;
		case SHRINK: f.c.shrink_bw = RATE / 128; break;
		case CWR: f.in.ca_state = CUBO_CA_CWR; break;
		case LOSS: f.in.ca_state = CUBO_CA_LOSS; break;
		case APP: f.in.is_app_limited = 1; break;
		case RWND: f.in.is_rwnd_limited = 1; break;
		case NO_ACK: f.in.acked_sacked = 0; break;
		case INVALID: f.in.rs_rtt_us = -1; break;
		case EXTERNAL: f.in.max_pacing_rate = RATE / 2; f.in.cwnd_clamp = 320; break;
		}
		out = ack(&f);
		CHECK(f.c.policer && !(f.c.flags & CUBO_FLAG_PROBE_ACTIVE));
		CHECK(!f.c.step && cubo_core_bw_bps(&f.c) == RATE);
		if (i == OK)
			CHECK(out.pacing_rate == RATE * 5 / 4 && out.cwnd == 480);
		else
			CHECK(out.pacing_rate <= RATE);
	}
}

/* An underfilled window cannot bypass the deep-queue cutoff. */
static void recovery_grid(void)
{
	for (unsigned ratio = 100; ratio <= 180; ratio++) {
		for (unsigned mode = 0; mode < 7; mode++) {
			struct fixture f = waiting();
			struct cubo_ack_out out;
			bool allow = !mode && ratio <= 150;

			f.in.cwnd = BDP - 1;
			f.in.srtt_us = f.in.rs_rtt_us = RTT * ratio / 100;
			f.c.round_delivered = 489;
			f.c.round_losses = 5;
			switch (mode) {
			case 1: f.c.round_losses = 10; break; /* exactly 2% after ACK */
			case 2: f.c.policer = 1; break;
			case 3: f.in.ca_state = CUBO_CA_CWR; break;
			case 4: f.in.ca_state = CUBO_CA_LOSS; break;
			case 5: f.c.shrink_bw = 1000; break;
			case 6: f.in.rs_losses = 1; break;
			}
			out = ack(&f);
			CHECK(!!f.c.recovery_probe == allow);
			CHECK(!!(f.c.flags & CUBO_FLAG_PROBE_ACTIVE) == allow);
			CHECK(out.pacing_rate == (allow ? RATE * 294ULL / 256 : RATE));
			if (!allow)
				continue;
			f.in.now_us += RTT;
			ack(&f);
			CHECK(!f.c.recovery_probe && f.c.wait_rounds == 4 && !f.c.step);
		}
	}
}

/* A burst sets the probe ceiling. Only a fresh capacity sample can lift it. */
static void capacity_probe(void)
{
	struct fixture base = waiting();

	base.in.ca_state = CUBO_CA_OPEN;
	base.in.prior_delivered = 400;
	base.in.delivered = 800;
	base.c.samples = 100;
	base.c.round_delivered = 320;
	base.c.round_losses = 41;
	base.c.round_bw_hi = RATE / 64;
	ack(&base);
	CHECK(base.c.policer && !base.c.step);
	for (unsigned fresh = 0; fresh < 2; fresh++) {
		struct fixture f = base;

		f.in.now_us += 4 * RTT;
		f.in.prior_delivered = 800;
		f.in.delivered = 1120;
		CHECK(ack(&f).pacing_rate == RATE * 269ULL / 256);
		CHECK(f.c.flags & CUBO_FLAG_PROBE_ACTIVE);
		f.in.now_us += RTT;
		f.in.prior_delivered = fresh ? 1120 : 1119;
		f.in.delivered = 1456;
		f.in.rs_delivered = 336;
		f.in.packets_in_flight = 300;
		ack(&f);
		CHECK(f.c.policer == !fresh);
		CHECK(f.c.step == fresh);
	}
}

static void replacement_episode(void)
{
	struct fixture f = waiting();
	const unsigned reference = 160000;

	f.c.policer = 1;
	f.c.lossy = 2;
	f.c.safe_rate = reference;
	/* Exactly 2% below the pre-probe rate cannot start an episode. */
	cubo_minmax_reset(&f.c.max_bw, 0, 156800);
	CHECK(ack(&f).pacing_rate == 156800ULL * 64);
	cubo_minmax_reset(&f.c.max_bw, 0, 156799);
	CHECK(ack(&f).pacing_rate == 156799ULL * 80);
	cubo_minmax_reset(&f.c.max_bw, 0, 159999);
	CHECK(ack(&f).pacing_rate == 159999ULL * 80);
	f.in.rs_rtt_us = RTT + RTT / 20 + 1;
	CHECK(ack(&f).pacing_rate == 159999ULL * 64);
	f.in.rs_rtt_us = RTT;
	cubo_minmax_reset(&f.c.max_bw, 0, reference);
	CHECK(ack(&f).pacing_rate == reference * 64ULL);
	cubo_minmax_reset(&f.c.max_bw, 0, 159999);
	CHECK(ack(&f).pacing_rate == 159999ULL * 64);
	CHECK(f.c.policer && !f.c.step);
}

static void sparse_boundary(void)
{
	struct fixture f = waiting();

	f.c.lossy = 1;
	f.in.now_us = RTT;
	f.in.rs_rtt_us = f.in.srtt_us = RTT + RTT / 10;
	CHECK(ack(&f).pacing_rate == RATE * 282ULL / 256);
	f.in.rs_rtt_us = RTT + 3 * RTT / 20 + 1;
	CHECK(ack(&f).pacing_rate == RATE);
}

/* Without watermarked growth a policer must survive repeated cycles.
 * No replenishment on a plateau, even if two preceding rounds were lossy.
 */
static void plateau(void)
{
	struct fixture f = waiting();

	f.c.policer = 1;
	f.c.safe_rate = RATE / 64;
	f.in.ca_state = CUBO_CA_OPEN;
	f.in.packets_in_flight = BDP;
	f.in.rs_delivered = BDP;
	for (unsigned i = 0; i < 20; i++) {
		CHECK(ack(&f).pacing_rate == RATE * 269ULL / 256);
		f.in.now_us += 2 * RTT;
		CHECK(ack(&f).pacing_rate == RATE);
		CHECK(!f.c.step && f.c.policer && f.c.wait_rounds == 4);
		f.in.now_us += 4 * RTT;
	}
}

static void contraction(void)
{
	struct fixture f = waiting();

	f.c.policer = 1;
	f.c.safe_rate = RATE / 64;
	for (unsigned round = 0; round < 2; round++) {
		f.in.now_us += RTT;
		f.in.prior_delivered = f.c.next_rtt_delivered;
		f.in.delivered = f.in.prior_delivered + BDP / 2;
		f.in.rs_delivered = BDP / 2;
		f.c.round_bw_hi = RATE / 128;
		f.c.round_delivered = BDP / 2;
		f.c.round_losses = 2;
		f.c.samples = f.c.elevated = 100;
		CHECK(ack(&f).pacing_rate <= RATE / 2);
		CHECK(!!f.c.shrink_bw == !round);
	}
	CHECK(cubo_core_bw_bps(&f.c) == RATE / 2);
	CHECK(f.c.safe_rate <= RATE / 128);
	f.c.queued = 0;
	f.c.lossy = 2;
	CHECK(ack(&f).pacing_rate <= RATE / 2);
}

static void policer_evidence(void)
{
	enum { REFILL, LARGE, RESTRICTED, EXCESS, DELAY, RESTORE, OPEN,
	       FIRST, EXISTING, END };

	for (int mode = REFILL; mode < END; mode++) {
		struct fixture f = waiting();

		f.in.prior_delivered = 400;
		f.in.delivered = 400 + BDP;
		f.in.cwnd = 480;
		f.in.srtt_us = 42000;
		f.c.samples = 100;
		f.c.round_bw_hi = RATE >> CUBO_BW_SHIFT;
		f.c.round_delivered = BDP;
		f.c.round_losses = 41;
		f.c.lossy = 1;
		if (mode == LARGE)
			f.in.cwnd++;
		if (mode == RESTRICTED || mode == EXCESS || mode == DELAY) {
			f.c.flags |= CUBO_RESTRICTED;
			f.in.cwnd++;
			f.in.srtt_us = 44000 + (mode == DELAY);
			f.c.round_losses = 80 + (mode == EXCESS);
		}
		if (mode == RESTORE || mode == OPEN)
			f.in.ca_state = CUBO_CA_OPEN;
		if (mode == RESTORE)
			f.c.flags |= CUBO_RESTORE;
		if (mode == FIRST)
			f.c.lossy = 0;
		if (mode == EXISTING)
			f.c.policer = 1;
		ack(&f);
		CHECK(!!f.c.policer == (mode != REFILL && mode != RESTRICTED &&
				       mode != RESTORE));
	}
}

static void interrupted_small_probe(void)
{
	enum { SMALL, LARGE, UNMARKED, QUEUED, HIGH, BLOCKED, CWR, END };

	for (unsigned i = SMALL; i < END; ++i) {
		struct fixture f = waiting();
		unsigned bdp = i == LARGE ? 32 : 31;
		unsigned wait = i == SMALL ? 4 : 1;

		f.c.safe_rate = bdp * (RATE / 64) / BDP;
		cubo_minmax_reset(&f.c.max_bw, 0, f.c.safe_rate);
		CHECK(cubo_core_bdp_pkts(&f.c, MSS) == bdp);
		f.c.flags = CUBO_FLAG_PROBE_ACTIVE | CUBO_FLAG_HAS_RTT;
		f.c.policer = i != UNMARKED;
		f.c.queued = i == QUEUED;
		f.in.is_app_limited = i == BLOCKED;
		f.in.srtt_us = RTT + RTT / 10 + (i == HIGH);
		f.in.rs_losses = 1;
		f.in.rs_delivered = f.in.acked_sacked = 0;
		f.in.rs_rtt_us = -1;
		if (i == CWR)
			f.in.ca_state = CUBO_CA_CWR;
		CHECK(ack(&f).pacing_rate <= cubo_core_bw_bps(&f.c));
		CHECK((f.c.flags & CUBO_WAIT) && !(f.c.flags & CUBO_FLAG_PROBE_ACTIVE));
		CHECK(f.c.wait_rounds == wait && f.c.phase_start_us == f.in.now_us);
		if (i != SMALL && i != LARGE)
			continue;

		f.in.rs_losses = 0;
		f.in.rs_delivered = bdp - 1;
		f.in.acked_sacked = 1;
		f.in.rs_rtt_us = RTT;
		f.in.ca_state = CUBO_CA_OPEN;
		f.in.now_us += wait * RTT - 1;
		ack(&f);
		CHECK(f.c.flags & CUBO_WAIT);
		f.in.now_us++;
		f.in.delivered = 42;
		ack(&f);
		CHECK(f.c.flags & CUBO_FLAG_PROBE_ACTIVE);
		CHECK(f.c.probe_delivered == 42 && f.c.policer && !f.c.step);
	}
}

int main(void)
{
	interrupted_small_probe();
	refill_boundary();
	recovery_grid();
	capacity_probe();
	replacement_episode();
	sparse_boundary();
	policer_evidence();
	plateau();
	contraction();
	puts("ACK policy checks passed");
	return 0;
}
