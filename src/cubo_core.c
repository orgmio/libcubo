// SPDX-License-Identifier: GPL-2.0-only
#include "cubo_core.h"

typedef cubo_u32 u32;
typedef cubo_u64 u64;
enum {
	LIMITED = 1,
	ECHO = 2,
	LOW = 4,
	SOFT = 8,
	SLOW = 16,
	REFRESH = 32,
	TRIED = 64,
	CUT = 128
};
enum {
	HIGH = 1,
	MODERATE = 2,
	SEVERE = 4,
	RANDOM_LOSS = 8,
	PERSIST = 16,
	DOWN = 32,
	ABOVE_LOW = 64,
	NO_LIFT = 128
};
static u32 max32(u32 a, u32 b)
{
	return a > b ? a : b;
}
static u32 min32(u32 a, u32 b)
{
	return a < b ? a : b;
}
static u32 sat(u64 n)
{
	return n > 0xffffffffU ? 0xffffffffU : (u32)n;
}
static u32 gain(u32 n, u32 g)
{
	return sat((u64)n * g >> 8);
}
static int reached(u32 a, u32 b)
{
	return (__INT32_TYPE__)(a - b) >= 0;
}

/* Exact through 2^20 units, then store a four-bit binary shift.
 * Round down by less than 2^-19. Current samples keep full precision. */
static void pack_rate(cubo_u8 *p, u32 v)
{
	u32 shift = 0;
	while (v >= 1U << 20) {
		v >>= 1;
		shift++;
	}
	p[0] = v;
	p[1] = v >> 8;
	p[2] = (v >> 16) | (shift << 4);
}

static u32 unpack_rate(const cubo_u8 *p)
{
	u32 n = p[0] + ((u32)p[1] << 8) + ((u32)(p[2] & 15) << 16);
	return n << (p[2] >> 4);
}

static void remember(struct cubo_state *s, u32 v)
{
	u32 top = 0;
	pack_rate(s->history[s->index], v);
	s->index = (s->index + 1) & 15;
	for (unsigned i = 0; i < 16; i++)
		top = max32(top, unpack_rate(s->history[i]));
	s->bw = top;
}

void cubo_init(struct cubo_state *s, const struct cubo_input *a)
{
	*s = (struct cubo_state){.since = a->now,
				 .refreshed = a->now,
				 .next = a->delivered,
				 .step = 1,
				 .rtt = a->rtt};
}

static int measure(struct cubo_state *s, const struct cubo_input *a, u32 r)
{
	int low = a->inflight <= max32(4, a->cwnd / 4) ||
		  (s->phase == REF_RTT && a->inflight <= max32(16, a->cwnd));
	if (!low)
		s->flags &= ~LOW;
	if (a->lost) {
		s->samples = 0;
		s->flags |= LOW;
	}
	if (!r)
		return 0;
	if (!s->rtt || r <= s->rtt) {
		s->rtt = r;
		s->samples = 0;
	} else {
		if (!low || a->lost || (s->flags & LOW))
			return 0;
		s->flags |= LOW;
		/* Keep the minimum and an upper bound on the spread (0.1%
		 * increments). Comparing only to the last minimum allows drift. */
		u32 lo = min32(r, s->candidate);
		u64 upper = (u64)s->candidate * (1000 + (s->samples > 1 ? s->samples - 2 : 0));
		if (!s->samples || upper > 1050ULL * lo || 1000ULL * r > 1050ULL * lo) {
			s->candidate = r;
			s->samples = 1;
			return 0;
		}
		if (s->samples == 1) {
			s->samples =
			    2 + (1000ULL * (max32(r, s->candidate) - lo) + lo - 1) / lo;
			s->candidate = lo;
			return 0;
		}
		s->candidate = lo;
		s->rtt = s->candidate;
		s->samples = 0;
	}
	s->refreshed = a->now;
	s->flags &= ~TRIED;
	return 1;
}

static int low_loss(const struct cubo_state *s)
{
	return !s->shallow && s->lost && s->delivered && s->measured &&
	       (s->delivered < 8 || 4U * s->measured >= s->delivered) &&
	       !(s->feedback & ABOVE_LOW);
}

/* A finished round owns its feedback. The crossing ACK starts the next. */
static void finish(struct cubo_state *s, const struct cubo_input *a)
{
	u32 d = s->delivered, l = s->lost, n = d + l, b = s->bw;
	u32 p = unpack_rate(s->peak), raw = unpack_rate(s->raw_peak);
	u32 rbase = unpack_rate(s->raw_base);
	int high = 100U * s->high > 85U * s->measured;
	int valid = p && d && !(s->flags & (LIMITED | ECHO));
	unsigned f = high ? HIGH : 0;
	if (high && (s->feedback & HIGH) && (u64)p * 100 <= (u64)b * 105)
		f |= PERSIST;
	/* A reduction in pacing alone cannot explain a loss of half the
	 * offered packets while the queue remains elevated. */
	int offered = !(s->flags & ECHO) || (u64)raw * n * 100 >= (u64)b * d * 74;
	s->shallow = raw && !(s->flags & LIMITED) && offered && !high && d >= 32 && l >= d &&
		     s->measured == d && !(s->feedback & NO_LIFT) &&
		     (u64)raw * 100 < (u64)b * 74;
	if (s->shallow) {
		p = raw;
		f |= MODERATE;
	} else if (low_loss(s) ||
		   ((s->feedback & RANDOM_LOSS) && !high && s->lost && s->delivered &&
		    s->measured && (s->delivered < 8 || 4U * s->measured >= s->delivered) &&
		    (!a->srtt || !s->rtt || 100ULL * a->srtt <= 125ULL * s->rtt))) {
		f |= RANDOM_LOSS;
		/* Round-level physical delivery compensation for adapters
		 * (e.g. Linux TCP) that only report per-ACK new losses. */
		int burst_round = s->phase == FAST_START && b && raw > b &&
				  !(s->feedback & (RANDOM_LOSS | MODERATE | SEVERE)) &&
				  d >= 32 && l * 4ULL >= d;
		if (!a->sample_lost && !burst_round && raw && p == raw && a->pacing_rate &&
		    a->ca < CUBO_CWR && !(s->flags & LIMITED)) {
			u32 comp = sat((u64)raw * n / d);
			comp = min32(comp, sat(a->pacing_rate / 64));
			if ((s->phase == ACTIVE_PROBE || s->phase == FAST_START) &&
			    (!(s->feedback & RANDOM_LOSS) || !rbase
				 ? raw <= s->bw
				 : (u64)raw * 50 <= (u64)rbase * 51))
				comp = min32(comp, s->bw);
			p = max32(p, comp);
		}
	} else if (d >= 32 && (17 * l >= 3 * d || (high && 24 * l >= d)))
		f |= SEVERE;
	else if (high)
		f |= MODERATE;
	if (!high && 5 * l > n && p && d && !(s->flags & LIMITED)) {
		if (s->streak < 3)
			s->streak++;
		if (s->streak == 3)
			s->flags |= SOFT;
	} else
		s->streak = 0;
	u32 susp = unpack_rate(s->suspect);
	if (s->shallow || (valid && high && (u64)p * 10 < (u64)b * 7)) {
		if (susp) {
			u32 reset = sat((u64)max32(p, susp) * 105 / 100);
			__builtin_memset(s->history, 0, sizeof(s->history));
			remember(s, reset);
			pack_rate(s->suspect, 0);
			pack_rate(s->raw_base, raw);
			s->backoff = 0;
			f |= DOWN;
		} else
			pack_rate(s->suspect, p);
	} else
		pack_rate(s->suspect, 0);
	if (valid && !(f & DOWN) && !((f & RANDOM_LOSS) && p < b))
		remember(s, p);
	/* A limited round may improve the newest slot but never age history. */
	if (!valid && !(f & DOWN) && p > b) {
		s->index = (s->index + 15) & 15;
		remember(s, p);
	}
	if (raw && !(f & DOWN) && s->phase == CRUISE)
		pack_rate(s->raw_base, raw);
	if (s->bw > b && (u64)s->bw * 20 >= (u64)b * 21)
		s->backoff = 0;
	if (valid && s->phase == FAST_START) {
		u32 base = unpack_rate(s->baseline);
		if ((u64)s->bw * 5 >= (u64)base * 6) {
			pack_rate(s->baseline, s->bw);
			s->stall = 0;
		} else if (s->stall < 6)
			s->stall++;
	}
	s->feedback = f;
	pack_rate(s->raw_peak, 0);
	pack_rate(s->peak, 0);
	s->delivered = s->lost = s->high = s->measured = 0;
	s->flags &= ~(LIMITED | ECHO);
}

static int lifted(u32 r, u32 base)
{
	return r > base && r - base >= max32(5000, (base + 19ULL) / 20);
}

static u32 delivery_rate(u64 packets, u32 mss, u32 span)
{
	u64 bytes = packets > (~0ULL / mss) ? ~0ULL : packets * mss;
	return bytes > ((u64)0xffffffffU * span) / 15625 ? 0xffffffffU
							 : (u32)(bytes * 15625 / span);
}

static u32 sample(struct cubo_state *s, const struct cubo_input *a, u32 r, int *comp)
{
	u32 span = max32(a->send_span, a->ack_span);
	if (a->app_limited || a->rwnd_limited || a->idle_restart)
		s->flags |= LIMITED;
	if (s->phase == DRAIN || s->phase == REF_RTT || (s->flags & REFRESH))
		s->flags |= ECHO;
	if (a->acked > 65535U - s->delivered || a->lost > 65535U - s->lost) {
		s->delivered /= 2;
		s->lost /= 2;
		s->measured /= 2;
		s->high /= 2;
	}
	u32 d = min32(a->acked, 65535U - s->delivered);
	s->delivered += d;
	s->lost += min32(a->lost, 65535U - s->lost);
	if (r) {
		s->measured += d;
		if (d && !lifted(r, s->rtt))
			s->feedback |= NO_LIFT;
		if (d && 10ULL * r > 11ULL * s->rtt &&
		    ((d >= 16 && 8U * d >= s->delivered) ||
		     (a->srtt && 10ULL * a->srtt > 11ULL * s->rtt) ||
		     (r > s->rtt && r - s->rtt > max32(8000, s->rtt / 4))))
			s->feedback |= ABOVE_LOW;
		if (r > s->rtt && r - s->rtt > max32(8000, s->rtt / 4))
			s->high += d;
	}
	if (!a->acked || !span || !s->rtt || !a->sample || !a->mss || a->idle_restart)
		return 0;
	span = max32(span, s->rtt);
	u32 raw = delivery_rate(a->sample, a->mss, span);
	if (raw > unpack_rate(s->raw_peak))
		pack_rate(s->raw_peak, raw);

	/* When an adapter (e.g. Linux TCP) only reports per-ACK new losses and
	 * omits sample_lost, estimate interval losses from the live round ratio.
	 * Skip during echo/drain or when RTT lift + heavy loss indicates queue overflow. */
	u64 slost = a->sample_lost;
	if (!slost && s->lost && s->delivered && !(s->flags & ECHO) &&
	    !(lifted(r, s->rtt) && 2U * s->lost >= s->delivered) &&
	    (low_loss(s) || ((s->feedback & RANDOM_LOSS) && !s->shallow)))
		slost = (u64)a->sample * s->lost / s->delivered;

	/* First queued loss burst after a clean startup round: do not
	 * promote the initial FIFO overshoot to a bandwidth peak. */
	int burst = s->phase == FAST_START && s->bw && raw > s->bw && r > s->rtt &&
		    !(s->feedback & (RANDOM_LOSS | MODERATE | SEVERE)) && a->sample >= 32 &&
		    slost * 4ULL >= a->sample;
	int overflow = lifted(r, s->rtt) && slost >= a->sample &&
		       (u64)raw * 100 < (u64)s->bw * 74;
	int low_rtt = (s->feedback & RANDOM_LOSS)
			  ? (r <= s->rtt + max32(8000, s->rtt / 4))
			  : (10ULL * r <= 11ULL * s->rtt);
	*comp = slost && r && low_rtt && a->pacing_rate &&
		a->ca < CUBO_CWR && !(s->flags & LIMITED) && !s->shallow && !overflow && !burst;
	u32 v = raw;
	if (*comp) {
		v = delivery_rate((u64)a->sample + slost, a->mss, span);
		v = min32(v, sat(a->pacing_rate / 64));
		/* Compare against prior uncompensated delivery when random loss is
		 * active, so high-loss links can still discover full physical capacity
		 * while pure probe-overflow drops cannot bootstrap a higher peak. */
		u32 rbase = unpack_rate(s->raw_base);
		int no_raw_growth = (s->feedback & RANDOM_LOSS) && rbase
					? (u64)raw * 50 <= (u64)rbase * 51
					: raw <= s->bw;
		if (s->phase == CRUISE && raw <= s->bw)
			v = min32(v, s->bw);
		else if ((s->phase == ACTIVE_PROBE || s->phase == FAST_START) && no_raw_growth &&
			 (a->ca == CUBO_OPEN || (s->feedback & RANDOM_LOSS)))
			v = min32(v, s->bw);
	}
	if (v > unpack_rate(s->peak))
		pack_rate(s->peak, v);

	return v;
}

static u32 probe_gain(const struct cubo_state *s)
{
	static const cubo_u16 g[] = {320, 371, 435, 512};
	u32 base = s->flags & SOFT ? 307 : g[s->step - 1];
	if (!low_loss(s) || (s->flags & LIMITED))
		return base;
	/* Do not amplify probe gain from FIFO overflow drops when actual
	 * delivery is already at or above the probe baseline. */
	u32 bbase = unpack_rate(s->baseline);
	if (s->phase == ACTIVE_PROBE && bbase &&
	    (u64)unpack_rate(s->raw_peak) * 100 >= (u64)bbase * 98)
		return base;
	/* ceil(256 * 1.12 / (1-p)), even when soft policing is active. */
	u32 den = 100U * s->delivered;
	u64 num = 256ULL * 112 * (s->delivered + s->lost);
	return max32(base, (num + den - 1) / den);
}

static void enter(struct cubo_state *s, u32 now, unsigned phase, int slow)
{
	s->phase = phase;
	s->since = now;
	s->flags &= ~(SLOW | REFRESH);
	if (slow)
		s->flags |= SLOW;
	if (phase == ACTIVE_PROBE) {
		pack_rate(s->baseline, max32(s->bw, unpack_rate(s->peak)));
		u32 rpeak = unpack_rate(s->raw_peak);
		if (rpeak > unpack_rate(s->raw_base))
			pack_rate(s->raw_base, rpeak);
	}
}

/* 恢复期仅在存在真实排队拥塞时限制加速，避免随机丢包锁死起步与探测。 */
static int recovery_congested(const struct cubo_state *s, const struct cubo_input *a)
{
	return (s->feedback & (HIGH | SEVERE)) || s->shallow ||
	       (s->rtt && a->srtt && 100ULL * a->srtt > 125ULL * s->rtt);
}

static void decide(struct cubo_state *s, const struct cubo_input *a, u32 bdp, int boundary,
		   int fresh, u32 v, u32 b, int probe)
{
	u32 now = a->now, t = now - s->since, r = s->rtt, f = s->feedback;
	if (a->ca >= CUBO_CWR) {
		if (s->phase != DRAIN) {
			s->step = 1;
			enter(s, now, DRAIN, 1);
		}
		return;
	}
	if (boundary && ((f & DOWN) || s->shallow)) {
		if (f & DOWN)
			s->step = 1;
		enter(s, now, CRUISE, 0);
		return;
	}
	/* Cruise already stopped accelerating. Repeated loss without a
	 * queue must not force alternating drain and cruise rounds. */
	if (boundary && (f & SEVERE) && s->phase != DRAIN &&
	    (s->phase != CRUISE || (f & HIGH))) {
		s->step = 1;
		enter(s, now, DRAIN, 1);
		return;
	}
	if (!r || !b)
		return;
	switch (s->phase) {
	case FAST_START:
		if (s->stall >= 5 || (s->stall >= 2 && (f & HIGH)) || (f & PERSIST))
			enter(s, now, DRAIN, 1);
		break;
	case DRAIN:
		if ((u64)a->inflight * 20 <= (u64)bdp * 21 ||
		    ((s->flags & SLOW) ? (u64)t * 2 >= (u64)r * 3 : t >= r))
			enter(s, now, CRUISE, s->flags & SLOW);
		break;
	case CRUISE: {
		static const cubo_u8 cruise_wait[] = {1, 2, 3, 4};
		if (fresh && (s->flags & REFRESH))
			s->flags &= ~REFRESH;
		if ((a->ca != CUBO_OPEN && !probe) || a->app_limited || a->rwnd_limited)
			break;
		u64 wait = cruise_wait[s->backoff];
		if ((s->flags & SLOW) && wait < 2)
			wait = 2;
		if (now - s->refreshed >= 45000000 && (u64)a->srtt * 10 > (u64)r * 13)
			enter(s, now, REF_RTT, 0);
		else if (now - s->refreshed >= 20000000 && !(s->flags & TRIED)) {
			s->flags |= TRIED | REFRESH;
			s->since = now;
		} else if (t >= r && (s->flags & REFRESH))
			s->flags &= ~REFRESH;
		else if ((u64)t >= wait * r && !(f & MODERATE))
			enter(s, now, ACTIVE_PROBE, 0);
		break;
	}
	case ACTIVE_PROBE: {
		int cur_high = s->measured && 2U * s->high > s->measured;
		if ((boundary && (f & HIGH)) || cur_high) {
			s->step = 1;
			if (s->backoff < 3)
				s->backoff++;
			enter(s, now, DRAIN, 1);
			break;
		}
		if (a->ca == CUBO_RECOVERY && !probe) {
			if ((u64)t >= 2ULL * r)
				enter(s, now, CRUISE, 0);
			break;
		}
		if (a->app_limited || a->rwnd_limited || (f & MODERATE))
			break;
		u32 target = probe_gain(s);
		u32 base = unpack_rate(s->baseline);
		if ((s->flags & SOFT) && (u64)t <= 2ULL * r &&
		    (u64)v * 10 >= 11ULL * base) {
			s->flags &= ~SOFT;
			s->backoff = 0;
			enter(s, now, ACTIVE_PROBE, 0);
			break;
		}
		if (4ULL * t < 5ULL * r)
			break;
		if (5120ULL * b >= (u64)base * (5120 + 13 * (target - 256))) {
			if (s->step < 4)
				s->step++;
			s->backoff = 0;
			enter(s, now, ACTIVE_PROBE, 0);
		} else if (2ULL * t >= 3ULL * r) {
			if (s->step > 1)
				s->step--;
			if (s->backoff < 3)
				s->backoff++;
			int queued = (u64)a->inflight * 20 > (u64)bdp * 21 || s->lost ||
				     (a->rtt && lifted(a->rtt, r));
			enter(s, now, queued ? DRAIN : CRUISE, 0);
		}
		break;
	}
	case REF_RTT:
		if (fresh || (s->flags & LOW) || (t >= 150000 && 2ULL * t >= 5ULL * r))
			enter(s, now, CRUISE, 0);
		break;
	}
}

/* Divide before the factor of 64 to keep products within 64 bits. */
static u32 packets(u32 bw, u32 us, u32 mss)
{
	u64 divisor = 15625ULL * max32(1, mss);
	u64 product = (u64)bw * us;
	return sat(product / divisor + (product % divisor != 0));
}

static void output(struct cubo_state *s, const struct cubo_input *a, struct cubo_output *o,
		   u32 b, u32 bdp, int comp, int probe)
{
	u32 g = 256, w = gain(bdp, 1024), r = s->rtt;
	int severe = a->ca >= CUBO_CWR || (r && 2ULL * a->srtt > 3ULL * r);
	int protect = a->ca == CUBO_RECOVERY && r && 100ULL * a->srtt <= 135ULL * r &&
		      !(s->feedback & SEVERE);
	*o = (struct cubo_output){.bdp = bdp, .bandwidth = b};
	switch (s->phase) {
	case FAST_START:
		g = 896;
		w = gain(bdp, 1152);
		break;
	case DRAIN:
		g = (s->flags & SLOW) ? 166 : 210;
		w = gain(bdp, 384);
		break;
	case CRUISE:
		if (s->flags & REFRESH)
			g = 218;
		break;
	case ACTIVE_PROBE:
		g = probe_gain(s);
		w = max32(gain(bdp, max32(1024, g * 2)),
			  sat((u64)bdp + max32(128, packets(b, 32000, a->mss))));
		break;
	case REF_RTT:
		g = 218;
		w = max32(16, bdp / 4);
		break;
	}
	if (a->idle_restart && g > 256)
		g = 256;
	if (a->ca == CUBO_RECOVERY && !probe)
		g = min32(g, 256);
	else if ((s->feedback & MODERATE) && g > 256)
		g = 256;
	if (!b && r) {
		u64 bytes = (u64)a->cwnd * min32(65535, a->mss);
		b = bytes > ((u64)0xffffffffU * r) / 15625 ? 0xffffffffU
							   : (u32)(bytes * 15625 / r);
	}
	o->pacing_rate = (u64)b * g / 4;
	o->compensated = comp;
	if (!severe && a->ca == CUBO_OPEN) {
		s->saved = 0;
		s->flags &= ~CUT;
	} else if (!s->saved)
		s->saved = a->cwnd;
	if (severe && !(s->flags & CUT)) {
		o->ssthresh = max32(max32(16, bdp), (u64)s->saved * 85 / 100);
		s->flags |= CUT;
		o->reduced = 1;
	}
	o->cwnd = bdp ? max32(4, w) : max32(4, a->cwnd);
	if (a->idle_restart)
		o->cwnd = min32(o->cwnd, a->cwnd);
	if (protect || (low_loss(s) && !severe && !a->idle_restart && s->phase != REF_RTT))
		o->cwnd = max32(o->cwnd, a->cwnd);
	if (a->cwnd_limit)
		o->cwnd = min32(o->cwnd, a->cwnd_limit);
	if (a->rwnd)
		o->cwnd = min32(o->cwnd, a->rwnd);
	if (a->rate_limit && o->pacing_rate > a->rate_limit)
		o->pacing_rate = a->rate_limit;
}

void cubo_on_ack(struct cubo_state *s, const struct cubo_input *a, struct cubo_output *o)
{
	u32 r = a->idle_restart ? 0 : a->rtt;
	int fresh = measure(s, a, r);
	int boundary = a->acked && reached(a->prior, s->next);
	if (boundary) {
		finish(s, a);
		s->next = a->delivered;
	}
	int comp = 0;
	u32 v = sample(s, a, r, &comp);
	/* Preserve the completed-round peak for growth comparisons. */
	u32 b = max32(s->bw, max32(v, unpack_rate(s->peak)));
	u32 bdp = packets(b, s->rtt, a->mss);
	int probe = a->ca == CUBO_RECOVERY && !recovery_congested(s, a) &&
		    !(s->flags & (LIMITED | REFRESH));
	decide(s, a, bdp, boundary, fresh, v, b, probe);
	output(s, a, o, b, bdp, comp, probe);
}
