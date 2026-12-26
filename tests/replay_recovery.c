// SPDX-License-Identifier: GPL-2.0-only
#include "cubo_core.h"
#include <assert.h>
#include <stdio.h>

static struct cubo_state s;
static struct cubo_input a;
static struct cubo_output o;
static cubo_u32 unpack(const cubo_u8 *p)
{
	cubo_u32 n = p[0] + ((cubo_u32)p[1] << 8) + ((cubo_u32)(p[2] & 15) << 16);
	return n << (p[2] >> 4);
}
static void pack(cubo_u8 *p, cubo_u32 v)
{
	cubo_u32 shift = 0;
	while (v >= 1U << 20) {
		v >>= 1;
		shift++;
	}
	p[0] = v;
	p[1] = v >> 8;
	p[2] = (v >> 16) | (shift << 4);
}
static void tick(void)
{
	a.sample_lost = a.lost;
	a.pacing_rate = o.pacing_rate;
	a.now += 100000;
	a.prior = a.delivered;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
}
static void reset(void)
{
	a = (struct cubo_input){.acked = 800,
				.sample = 800,
				.mss = 1250,
				.rtt = 100000,
				.srtt = 100000,
				.ack_span = 100000,
				.cwnd = 1000,
				.inflight = 800};
	o = (struct cubo_output){0};
	cubo_init(&s, &a);
	tick();
}
static void loss_budget(void)
{
	/* The same 800-packet offer, first with random loss and then
	 * with queue growth. Cross a complete peak-history window. */
	reset();
	s.phase = CRUISE;
	a.ca = CUBO_RECOVERY;
	a.sample = a.acked = 400;
	a.lost = 400;
	for (int i = 0; i < 20; ++i) {
		tick();
		assert(o.bandwidth == 156250 && !unpack(s.suspect));
		assert(o.compensated);
	}
	while (s.phase != CRUISE)
		tick();
	a.rtt = 140000;
	a.srtt = 140000;
	tick();
	tick();
	assert(s.phase == DRAIN && unpack(s.suspect) == 78125 && o.bandwidth == 156250);
	tick();
	assert(s.phase == CRUISE && o.bandwidth == 82031);
}

static void flat_rtt_overflow(void)
{
	for (unsigned reported = 0; reported <= 1; ++reported) {
		reset();
		s.phase = ACTIVE_PROBE;
		pack(s.baseline, o.bandwidth);
		a.sample = a.acked = 980;
		a.inflight = 1180;
		a.lost = 250;
		a.sample_lost = reported ? a.lost : 0;
		a.pacing_rate = o.pacing_rate;
		a.now += a.rtt;
		a.prior = a.delivered;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
		assert(!o.compensated && s.phase == DRAIN && s.step == 0);
		assert(o.bdp == 980 && o.cwnd == 1470 && o.pacing_rate == 191406ULL * 60);
		a.lost = 0;
		a.inflight = 980;
		tick();
		assert(s.phase == CRUISE && o.bandwidth == 191406);
	}
	/* Exactly 2% loss or no excess flight must retain compensation. */
	for (unsigned i = 0; i < 2; ++i) {
		reset();
		a.sample = a.acked = 980;
		a.inflight = i ? 980 : 1180;
		a.lost = i ? 120 : 20;
		tick();
		assert(s.phase == FAST_START && o.compensated);
	}
	/* Multi-ACK flat-RTT overflow at round boundary must reject compensation
	 * and trigger light drain without falsely marking RANDOM. */
	reset();
	tick(); /* Establish s.bw before entering ACTIVE_PROBE */
	s.phase = ACTIVE_PROBE;
	s.step = 2;
	s.since = a.now;
	pack(s.baseline, o.bandwidth);
	cubo_u32 start_deliv = a.delivered;
	for (unsigned k = 0; k < 20; ++k) {
		a.now += 5000;
		a.acked = 50;
		a.sample = 1000;
		a.lost = 12;
		a.sample_lost = 0;
		a.inflight = 1250;
		a.pacing_rate = 25000000;
		a.prior = start_deliv - 1;
		a.delivered += a.acked;
		cubo_on_ack(&s, &a, &o);
	}
	/* Boundary ACK closes the 20-ACK round (1000 delivered, 240 lost, flat RTT). */
	a.now += 5000;
	a.acked = 50;
	a.sample = 1000;
	a.lost = 12;
	a.sample_lost = 0;
	a.inflight = 1250;
	a.prior = start_deliv;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
	assert(!o.compensated && s.phase == DRAIN && s.step == 0 && !(s.feedback & 8));
	assert(o.bandwidth == 195312 && o.pacing_rate == 195312ULL * 60);

	puts("PASS flat RTT overflow, multi-ACK boundary, missing sample_lost, loss and flight boundaries");
}

static void physical_delivery(void)
{
	/* 15% loss, exactly 1.10 R. Two complete history windows. */
	reset();
	s.phase = ACTIVE_PROBE;
	pack(s.baseline, 156250);
	s.since = a.now;
	a.rtt = 110000;
	a.sample = a.acked = 680;
	a.lost = 120;
	a.cwnd = 4000;
	tick();
	assert(o.compensated && o.bandwidth == 156250 && o.cwnd == 4000);
	assert(o.pacing_rate == 156250ULL * 338 / 4);
	a.ca = CUBO_RECOVERY;
	for (unsigned i = 0; i < 32; ++i) {
		tick();
		assert(!unpack(s.suspect) && o.bandwidth == 156250 && o.cwnd == 4000);
	}
	/* A full 50% loss needs a gain beyond the old 461/256 ceiling. */
	reset();
	s.phase = ACTIVE_PROBE;
	pack(s.baseline, 156250);
	s.since = a.now;
	a.sample = a.acked = 400;
	a.lost = 400;
	tick();
	assert(o.pacing_rate == 156250ULL * 574 / 4);
	/* Extra probe drops without any increase in delivery cannot
	 * bootstrap a higher peak. */
	a.sample = a.acked = 800;
	a.lost = 800;
	tick();
	assert(o.bandwidth == 156250);
	/* Enforce the actual rate used for the sampled interval. */
	reset();
	a.sample = a.acked = 900;
	a.lost = 300;
	o.pacing_rate = 12500000;
	tick();
	assert(o.compensated && o.bandwidth == 195312);
	reset();
	a.sample = a.acked = 900;
	a.lost = 300;
	a.rtt = 110001;
	tick();
	assert(!o.compensated && o.bandwidth == 175781);
	/* Gross offer is much lower than B, still no queue evidence. */
	reset();
	a.sample = a.acked = 300;
	a.lost = 90;
	for (int i = 0; i < 24; ++i) {
		tick();
		assert(!unpack(s.suspect) && o.bandwidth == 156250);
	}
	/* Partial-round SACK (delivered < 8) must not blow up probe_gain,
	 * and extreme loss must cap dynamic gain at 3.50x (896/256). */
	reset();
	tick();
	s.phase = ACTIVE_PROBE;
	s.step = 0;
	s.since = a.now;
	pack(s.baseline, s.bw);
	a.now += 100000;
	a.prior = a.delivered;
	a.acked = a.sample = 1;
	a.lost = 20;
	a.sample_lost = 0;
	a.delivered += 1;
	a.ca = CUBO_RECOVERY;
	cubo_on_ack(&s, &a, &o);
	assert(o.pacing_rate == 156250ULL * 320 / 4);
	a.now += 5000;
	a.acked = a.sample = 7;
	a.lost = 180;
	a.prior = a.delivered - 1;
	a.delivered += 7;
	cubo_on_ack(&s, &a, &o);
	assert(o.pacing_rate == 156250ULL * 896 / 4);

	puts("PASS low-RTT loss, physical rate cap, dynamic gain, queue-only reset");
}

static void shallow_overflow(void)
{
	reset();
	s.phase = CRUISE;
	a.ca = CUBO_RECOVERY;
	a.acked = a.sample = 400;
	a.lost = 400;
	a.rtt = 104999;
	tick();
	assert(o.compensated);
	a.rtt = 105000;
	tick();
	assert(!unpack(s.suspect) && !o.compensated);
	tick();
	assert(s.shallow && unpack(s.suspect) == 78125 && o.bandwidth == 156250);
	tick();
	assert(o.bandwidth == 82031 && !unpack(s.suspect) && !o.compensated);

	/* A clean intervening round must cancel the first candidate. */
	reset();
	s.phase = CRUISE;
	a.ca = CUBO_RECOVERY;
	a.acked = a.sample = 400;
	a.lost = 400;
	a.rtt = 110000;
	tick();
	a.rtt = 100000;
	tick();
	assert(unpack(s.suspect));
	a.rtt = 110000;
	tick();
	assert(!unpack(s.suspect) && !s.shallow && o.bandwidth == 156250);
	a.lost = 399;
	tick();
	assert(unpack(s.suspect));
	tick();
	assert(!unpack(s.suspect) && o.bandwidth == 156250);

	/* Losses arrive separately from delivery. The compensated peak
	 * must not mask the actual peak of the completed round. */
	reset();
	s.phase = CRUISE;
	a.ca = CUBO_RECOVERY;
	a.rtt = 110000;
	a.acked = 200;
	a.sample = 400;
	a.lost = 199;
	tick();
	assert(o.compensated);
	a.lost = 201;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
	tick();
	assert(unpack(s.suspect) == 78125 && !o.compensated);
	/* Round-level loss compensation when adapter omits sample_lost
	 * (e.g. Linux TCP rate_sample only reports per-ACK new losses). */
	reset();
	s.phase = CRUISE;
	a.acked = a.sample = 720;
	a.lost = 80;
	a.sample_lost = 0;
	a.pacing_rate = 10000000;
	a.now += 100000;
	a.prior = a.delivered;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
	a.now += 100000;
	a.prior = a.delivered;
	a.delivered += a.acked;
	cubo_on_ack(&s, &a, &o);
	assert(o.bandwidth == 156250 && !unpack(s.suspect));
	puts("PASS shallow overflow, 5ms/50% boundaries, interrupted rounds, split ACKs");
}

static void recovery_probe(void)
{
	/* Uncongested CUBO_RECOVERY runs full FAST_START; congestion or
	 * rwnd_limited immediately clamps pacing back to 1.00x. */
	reset();
	a.ca = CUBO_RECOVERY;
	a.acked = a.sample = 760;
	a.lost = 40;
	for (unsigned i = 0; i < 3; i++)
		tick();
	assert(s.phase == FAST_START && o.pacing_rate == 156250ULL * 896 / 4);
	a.srtt = 126000;
	tick();
	assert(o.bandwidth == 156250 && o.pacing_rate == 10000000);
	a.srtt = 100000;
	a.rwnd_limited = 1;
	tick();
	assert(o.pacing_rate == 10000000);

	/* 持续恢复，按上轮实际发送预算交付，瓶颈从 80 扩到 400 Mbps。 */
	reset();
	s.phase = CRUISE;
	a.ca = CUBO_RECOVERY;
	o.pacing_rate = 10000000;
	unsigned reached = 0, peak = 0, queue = 0;
	for (unsigned i = 1; i <= 32; i++) {
		unsigned sent = o.pacing_rate / 12500;
		unsigned served = queue + sent > 4000 ? 4000 : queue + sent;
		queue = queue + sent - served;
		if (queue > peak)
			peak = queue;
		a.rtt = 100000 + queue * 25;
		a.srtt = (7 * a.srtt + a.rtt) / 8;
		a.lost = served / 20;
		a.sample = a.acked = served - a.lost;
		a.inflight = queue + served;
		tick();
		if (a.acked >= 3600 && !reached)
			reached = i;
	}
	printf("Recovery 5%%: first90=%u RTT, last=%.1f Mbps, peak=%u us\n",
	       reached, a.acked / 10.0, peak * 25);
	assert(reached && reached <= 10 && a.acked >= 3600 && peak <= 4000);
}

static void wan_realistic(void)
{
	/* 1. Continuous CUBO_RECOVERY upload (4 -> 40 Mbps, 150 ms RTT, 10% loss)
	 * with 40% SACK-only ACKs (rtt=0) and 5% +20 ms jitter spikes. */
	a = (struct cubo_input){.acked = 60,
				.sample = 60,
				.mss = 1250,
				.rtt = 150000,
				.srtt = 150000,
				.ack_span = 150000,
				.cwnd = 120,
				.inflight = 60};
	o = (struct cubo_output){0};
	cubo_init(&s, &a);
	tick();
	s.phase = CRUISE;
	a.ca = CUBO_RECOVERY;
	o.pacing_rate = 500000; /* 4 Mbps */
	unsigned reached = 0, queue = 0;
	for (unsigned r = 1; r <= 20; r++) {
		unsigned sent = (unsigned)(o.pacing_rate * 150ULL / 1250000ULL);
		if (sent < 10)
			sent = 10;
		unsigned served = queue + sent > 600 ? 600 : queue + sent;
		queue = queue + sent - served;
		unsigned total_lost = served / 10;
		unsigned total_acked = served - total_lost;
		unsigned base_rtt = 150000 + queue * 250;
		a.srtt = (7 * a.srtt + base_rtt) / 8;
		/* Split each round into 20 ACKs: 8 SACKs (rtt=0), 1 jitter (+20ms), 11 normal. */
		cubo_u32 round_start = a.delivered;
		for (unsigned k = 0; k < 20; k++) {
			unsigned ack_k = total_acked / 20 + (k < total_acked % 20 ? 1 : 0);
			unsigned lost_k = total_lost / 20 + (k < total_lost % 20 ? 1 : 0);
			a.now += 7500;
			a.rtt = k < 8 ? 0 : (k == 8 ? base_rtt + 20000 : base_rtt);
			a.acked = ack_k;
			a.lost = lost_k;
			a.sample = total_acked;
			a.sample_lost = 0; /* Linux-style: per-ACK losses only */
			a.ack_span = 150000;
			a.inflight = queue + served;
			a.pacing_rate = o.pacing_rate;
			a.prior = round_start;
			a.delivered += ack_k;
			cubo_on_ack(&s, &a, &o);
			a.cwnd = o.cwnd;
		}
		if (total_acked >= 486 && !reached) /* >= 90% of 540 pkts (36 Mbps goodput) */
			reached = r;
	}
	printf("WAN Recovery 10%%+SACK+Jitter (4->40 Mbps): first90=%u RTT, last=%.1f Mbps\n",
	       reached, (double)a.sample * 10.0 / 150.0);
	assert(reached && reached <= 15 && a.sample >= 486);

	/* 2. High-RTT (200 ms, 200 Mbps) ACTIVE_PROBE must not strangle cwnd. */
	a = (struct cubo_input){.acked = 4000,
				.sample = 4000,
				.mss = 1250,
				.rtt = 200000,
				.srtt = 200000,
				.ack_span = 200000,
				.cwnd = 4000,
				.inflight = 4000};
	o = (struct cubo_output){0};
	cubo_init(&s, &a);
	tick();
	s.phase = ACTIVE_PROBE;
	s.step = 1;
	s.since = a.now;
	pack(s.baseline, s.bw);
	tick();
	assert(o.bdp == 4000 && o.cwnd >= 4 * o.bdp);
	s.step = 3;
	tick();
	assert(o.cwnd >= 4 * o.bdp);

	/* 3. Non-queued 10% loss must not freeze CRUISE -> ACTIVE_PROBE. */
	reset();
	s.phase = CRUISE;
	a.rtt = 115000; /* > 1.10 R (low_loss false), but not HIGH (<= 1.25 R) */
	a.acked = a.sample = 720;
	a.lost = 80;
	int probed = 0;
	for (int i = 0; i < 6; i++) {
		tick();
		if (s.phase == ACTIVE_PROBE)
			probed = 1;
	}
	assert(probed);
	puts("PASS WAN recovery SACK/jitter, high-RTT probe cwnd, non-queued 10% loss probe");
}

static void probe_and_finish_fixes(void)
{
	/* 1. 50% random loss scale-up (80 -> 120 Mbps): base gain threshold succeeds
	 * without being blocked by dynamic loss gain, and failed probe does not DRAIN. */
	reset();
	tick(); /* settle s.bw = 156250 before setting backoff */
	s.phase = CRUISE;
	s.backoff = 2;
	s.since = a.now;
	a.sample = a.acked = 400;
	a.lost = 400;
	o.pacing_rate = 20000000;
	tick(); /* accumulate 50% random loss round */
	tick(); /* finish() in CRUISE marks RANDOM and records raw_base = 78125 (40 Mbps) */
	assert((s.feedback & 8) && unpack(s.raw_base) == 78125);
	s.phase = ACTIVE_PROBE;
	s.step = 0;
	s.since = a.now;
	pack(s.baseline, s.bw);
	a.sample = a.acked = 600;
	a.lost = 600;
	o.pacing_rate = 25000000;
	tick();
	assert(s.phase == ACTIVE_PROBE && s.step == 1 && o.bandwidth == 234375);

	/* Failed probe under pure random loss (no queue) returns to CRUISE, not DRAIN. */
	reset();
	tick();
	s.phase = CRUISE;
	s.backoff = 2;
	s.since = a.now;
	a.sample = a.acked = 400;
	a.lost = 400;
	o.pacing_rate = 20000000;
	tick();
	tick();
	s.phase = ACTIVE_PROBE;
	s.step = 0;
	s.since = a.now;
	pack(s.baseline, s.bw);
	a.inflight = 800;
	o.pacing_rate = 25000000;
	tick();
	tick(); /* t = 2 R >= 1.5 R */
	assert(s.phase == CRUISE);

	/* 2. ACTIVE_PROBE tolerates brief early app_limited (< 1.5 R), and exits
	 * cleanly to CRUISE without penalty once limited persists to 1.5 R. */
	reset();
	tick();
	s.phase = ACTIVE_PROBE;
	s.step = 2;
	s.backoff = 0;
	s.since = a.now;
	pack(s.baseline, s.bw);
	a.app_limited = 1;
	tick(); /* t = 1 R < 1.5 R: brief limited does not abort probe */
	assert(s.phase == ACTIVE_PROBE && s.step == 2 && s.backoff == 0);
	tick(); /* t = 2 R >= 1.5 R: persistent limited exits cleanly to CRUISE */
	assert(s.phase == CRUISE && s.step == 2 && s.backoff == 0);
	a.app_limited = 0;

	/* 3. SOFT policer probe survives to 2 R and clears on >=10% delivery growth at 1.8 R. */
	reset();
	tick();
	s.phase = ACTIVE_PROBE;
	s.flags |= 64; /* SOFT */
	s.since = a.now;
	pack(s.baseline, s.bw);
	a.now += 160000; /* 1.6 R > 1.5 R but < 2 R */
	a.prior = a.delivered - 1;
	a.delivered += 40;
	a.acked = 40;
	a.sample = 800;
	a.lost = 0;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == ACTIVE_PROBE && (s.flags & 64));
	a.now += 20000; /* 1.8 R <= 2 R */
	a.sample = 890; /* > 1.10 * 800 */
	a.delivered += 40;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == ACTIVE_PROBE && !(s.flags & 64));

	/* 4. Multi-ACK round finish() still applies full-round compensation even if
	 * an early ACK had minor partial compensation (p > raw). */
	reset();
	tick();
	s.phase = CRUISE;
	a.pacing_rate = 10000000;
	a.sample_lost = 0;
	cubo_u32 rstart = a.delivered;
	/* Early ACK: 20 acked, 1 lost (5%) -> minor partial comp sets peak > raw_peak. */
	a.now += 20000;
	a.acked = 20;
	a.lost = 1;
	a.sample = 640;
	a.prior = rstart - 1;
	a.delivered += 20;
	cubo_on_ack(&s, &a, &o);
	/* Remaining ACKs bring round total to 640 acked + 160 lost (20% loss). */
	a.now += 40000;
	a.acked = 620;
	a.lost = 159;
	a.sample = 640;
	a.delivered += 620;
	cubo_on_ack(&s, &a, &o);
	/* Boundary ACK settles round: full 20% comp must preserve B = 156250 (80 Mbps). */
	a.now += 40000;
	a.acked = 20;
	a.lost = 0;
	a.sample = 640;
	a.prior = rstart;
	a.delivered += 20;
	cubo_on_ack(&s, &a, &o);
	assert(s.bw == 156250);

	/* 5. Exiting REF_RTT mid-round must not trigger false drop candidate on round finish. */
	reset();
	tick();
	s.phase = REF_RTT;
	s.since = a.now;
	rstart = a.delivered;
	a.now += 20000;
	a.acked = 200;
	a.sample = 200; /* low rate from REF_RTT pacing/cwnd reduction */
	a.rtt = 140000;
	a.srtt = 140000;
	a.prior = rstart - 1;
	a.delivered += 200;
	cubo_on_ack(&s, &a, &o);
	/* Timeout REF_RTT -> CRUISE before round boundary. */
	a.now += 300000;
	a.acked = 200;
	a.sample = 200;
	a.delivered += 200;
	cubo_on_ack(&s, &a, &o);
	assert(s.phase == CRUISE);
	a.now += 20000;
	a.prior = rstart;
	a.delivered += 200;
	cubo_on_ack(&s, &a, &o);
	assert(!unpack(s.suspect));

	/* 6. Flat-RTT 25% random loss during FAST_START (CLEAN set) must not be
	 * misclassified as startup overflow burst in finish(). */
	reset();
	tick();
	a.sample_lost = 0;
	a.pacing_rate = 30000000;
	a.rtt = 100000;
	rstart = a.delivered;
	a.now += 50000;
	a.acked = 880;
	a.lost = 220;
	a.sample = 880;
	a.prior = rstart - 1;
	a.delivered += 880;
	cubo_on_ack(&s, &a, &o);
	a.now += 50000;
	a.acked = 40;
	a.lost = 0;
	a.sample = 880;
	a.prior = rstart;
	a.delivered += 40;
	cubo_on_ack(&s, &a, &o);
	assert(s.bw > 171875); /* compensated above raw 88 Mbps */

	puts("PASS high-loss probe, limited exit, SOFT 2R, multi-ACK comp, ref_echo, flat burst");
}

int main(void)
{
	recovery_probe();
	wan_realistic();
	shallow_overflow();
	flat_rtt_overflow();
	physical_delivery();
	loss_budget();
	probe_and_finish_fixes();
	reset();
	for (int i = 0; i < 16 && s.phase != ACTIVE_PROBE; i++)
		tick();
	assert(s.phase == ACTIVE_PROBE);
	a.rtt = 128000;
	a.acked = 1;
	a.prior = 0;
	a.delivered++;
	cubo_on_ack(&s, &a, &o);
	assert(s.rtt == 100000 && s.phase == ACTIVE_PROBE);
	unsigned d = s.delivered;
	a.acked = 0;
	a.lost = 1;
	a.ca = CUBO_RECOVERY;
	cubo_on_ack(&s, &a, &o);
	assert(s.delivered == d && s.lost == 1 && !o.reduced);
	a.acked = 800;
	a.lost = 0;
	a.rtt = 100000;
	a.srtt = 130000; /* congested recovery must not step up */
	a.sample = 1100;
	tick();
	tick();
	assert(s.step == 0 && !o.reduced && o.cwnd >= a.cwnd);
	a.srtt = 100000;
	a.ca = CUBO_CWR;
	tick();
	assert(o.reduced && o.ssthresh >= 850 && s.phase == DRAIN);
	tick();
	assert(!o.reduced);
	reset();
	a.sample = a.acked = 300;
	a.lost = 90;
	a.rtt = 140000;
	tick();
	tick();
	assert(o.bandwidth == 156250);
	tick();
	assert(s.bw == 61522 && s.phase == CRUISE);
	reset();
	a.now += 300000;
	a.idle_restart = 1;
	a.rtt = 400000;
	a.acked = a.sample = 0;
	tick();
	assert(s.rtt == 100000 && o.bandwidth == 156250 && o.cwnd == 1000 &&
	       o.pacing_rate == 10000000);
	a.idle_restart = 0;
	a.rtt = 100000;
	a.acked = a.sample = 100;
	a.lost = 12;
	for (int i = 0; i < 24; i++) {
		a.app_limited = i < 12;
		a.rwnd_limited = i >= 12;
		tick();
		assert(o.bandwidth == 156250 && !s.stall);
	}
	a.sample = 1000;
	tick();
	assert(o.bandwidth > 156250);
	/* Three non-queued rounds above 20% loss cap the next probe.
	 * A 10% delivery improvement lifts the cap immediately. */
	reset();
	a.lost = 210;
	a.rtt = 115000;
	tick();
	tick();
	tick();
	a.lost = 0;
	tick();
	for (int i = 0; i < 10 && s.phase != ACTIVE_PROBE; i++)
		tick();
	assert(s.phase == ACTIVE_PROBE && o.pacing_rate == 156250ULL * 307 / 4);
	a.sample = 880;
	tick();
	assert(s.phase == ACTIVE_PROBE && o.pacing_rate == 171875ULL * 320 / 4);
	reset();
	s.phase = CRUISE;
	a.rtt = 110000;
	a.now = 20000000;
	tick();
	assert(s.phase == CRUISE && o.pacing_rate == 156250ULL * 218 / 4);
	a.now = 45000000;
	a.srtt = 135000;
	tick();
	assert(s.phase == REF_RTT && o.cwnd == 200);
	a.rtt = 99000;
	tick();
	assert(s.phase == CRUISE && s.rtt == 99000);
	reset();
	a.ca = CUBO_RECOVERY;
	a.lost = 40;
	tick();
	tick();
	/* Zero delivery growth (raw == B) in CUBO_RECOVERY must not inflate B. */
	assert(!o.compensated && o.bandwidth == 156250 &&
	       o.pacing_rate == 156250ULL * 896 / 4 && !o.reduced);
	/* Genuine delivery growth above B with low-RTT loss is compensated. */
	a.sample = a.acked = 840;
	tick();
	assert(o.compensated && o.bandwidth > 156250 && !o.reduced);
	a.ca = CUBO_LOSS;
	tick();
	assert(o.reduced);
	tick();
	assert(!o.reduced);
	reset();
	a.rtt = 115000;
	a.inflight = 0;
	tick();
	a.inflight = 800;
	tick();
	a.rtt = 110000;
	a.inflight = 0;
	tick();
	a.inflight = 800;
	tick();
	a.rtt = 106000;
	a.inflight = 0;
	tick();
	assert(s.rtt == 100000);
	/* Multi-ACK deep-queue downgrade: DRAIN sets ECHO mid-round on every
	 * 150ms queued round, but sustained HIGH + p < 0.7 B must still confirm
	 * 2-round downgrade instead of wiping suspect forever. */
	reset();
	tick();
	s.phase = CRUISE;
	a.ca = CUBO_RECOVERY;
	a.rtt = 150000;
	a.srtt = 150000;
	a.ack_span = 150000;
	for (int round = 0; round < 3; ++round) {
		cubo_u32 rstart = a.delivered;
		for (int k = 0; k < 10; ++k) {
			a.now += 15000;
			a.acked = 45;
			a.sample = 450; /* 37.5 Mbps < 0.7 * 80 Mbps */
			a.lost = 30;    /* > 15% SEVERE -> enters DRAIN mid-round */
			a.sample_lost = 0;
			a.inflight = 900;
			a.pacing_rate = o.pacing_rate;
			a.prior = k == 0 ? rstart : rstart - 1;
			a.delivered += a.acked;
			cubo_on_ack(&s, &a, &o);
		}
	}
	assert(s.bw < 100000 && s.phase == CRUISE);

	/* CRUISE persistent queueing (PERSIST) must trigger gentle DRAIN after 2R. */
	reset();
	tick();
	s.phase = CRUISE;
	s.backoff = 3;
	s.since = a.now;
	a.rtt = 140000;
	a.srtt = 140000;
	a.acked = a.sample = 800;
	a.lost = 0;
	tick(); /* finishes prior clean round; samples high round 1 */
	tick(); /* finishes high round 1 (HIGH); samples high round 2 */
	tick(); /* finishes high round 2 (PERSIST) at t = 3R >= 2R -> gentle DRAIN */
	assert(s.phase == DRAIN && !(s.flags & 128)); /* gentle non-slow drain */

	/* Early-round partial ACK (delivered < 16) with sample_lost == 0 must not
	 * extrapolate a 200% loss-ratio spike onto a full-RTT sample. */
	reset();
	tick();
	s.phase = ACTIVE_PROBE;
	s.step = 1;
	s.since = a.now;
	pack(s.baseline, s.bw);
	a.now += 10000;
	a.prior = a.delivered;
	a.acked = 1;
	a.lost = 2;
	a.sample = 820; /* slight > B burst on ACK #1 of new round */
	a.sample_lost = 0;
	a.pacing_rate = 20000000;
	a.delivered += 1;
	cubo_on_ack(&s, &a, &o);
	assert(!o.compensated && o.bandwidth == 160156);

	puts("PASS soft cap, RTT refresh, jitter, duplicate ACK, recovery, ECN, two-round "
	     "drop, idle, limited");
}
