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
		assert(s.phase == CRUISE && o.bandwidth == 156250);
		assert(o.compensated && o.pacing_rate == 10000000);
	}
	a.rtt = 140000;
	tick();
	tick();
	assert(s.phase == DRAIN && unpack(s.suspect) == 78125 && o.bandwidth == 156250);
	tick();
	assert(s.phase == CRUISE && o.bandwidth == 82031);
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
	reset();
	a.ca = CUBO_RECOVERY;
	a.acked = a.sample = 760;
	a.lost = 40;
	for (unsigned i = 0; i < 3; i++)
		tick();
	assert(s.phase == FAST_START && o.pacing_rate == 12500000);
	a.rtt = 105000;
	tick();
	assert(o.bandwidth == 156250 && o.pacing_rate == 10000000);
	a.rtt = 100000;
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
		assert(s.step == 1 && o.pacing_rate <= (cubo_u64)o.bandwidth * 80);
		if (a.acked >= 3600 && !reached)
			reached = i;
	}
	printf("Recovery 5%%: first90=%u RTT, last=%.1f Mbps, peak=%u us\n",
	       reached, a.acked / 10.0, peak * 25);
	assert(reached && a.acked >= 3600 && peak <= 2000);
}

int main(void)
{
	recovery_probe();
	shallow_overflow();
	physical_delivery();
	loss_budget();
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
	a.sample = 1100;
	tick();
	tick();
	assert(s.step == 1 && !o.reduced && o.cwnd >= a.cwnd);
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
	assert(o.compensated && o.pacing_rate == 164062ULL * 64 && !o.reduced);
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
	puts("PASS soft cap, RTT refresh, jitter, duplicate ACK, recovery, ECN, two-round "
	     "drop, idle, limited");
}
