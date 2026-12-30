// SPDX-License-Identifier: GPL-2.0-only
#include "cubo_core.h"

typedef cubo_u32 u32;
typedef cubo_u64 u64;
typedef cubo_u8 u8;

enum {
	LOW = 1, LIMITED = 2, ECHO = 4, ABOVE = 8, CLEAN = 16,
	CUT = 32, SOFT = 64, SLOW = 128,
};
enum {
	HIGH = 1, MODERATE = 2, SEVERE = 4, RANDOM = 8, PERSIST = 16,
	DOWN = 32, REFRESH = 64, TRIED = 128,
};
enum { SAMPLES = 4, EXCESS_PERCENT = 15, EXCESS_WINDOWS = 2, RAMP_FLIGHT = 2048 };

static u64 larger(u64 x, u64 y) { return x > y ? x : y; }
static u64 smaller(u64 x, u64 y) { return x < y ? x : y; }
static u32 sat(u64 x) { return smaller(x, 0xffffffffU); }

static u32 load(const u8 *p)
{
	return (p[0] | (u32)p[1] << 8 | (u32)(p[2] & 15) << 16) << (p[2] >> 4);
}

static void store(u8 *p, u32 v)
{
	unsigned shift = 0;
	while (v >= (1U << 20)) {
		v >>= 1;
		shift++;
	}
	p[0] = v;
	p[1] = v >> 8;
	p[2] = (v >> 16) | (shift << 4);
}

/* 历史槽保留 12 位有效数字，当前峰值单独保留，只有峰值过期才解码。 */
static cubo_u16 encode(u32 v)
{
	unsigned shift = 0;
	while (v >= 4096) {
		v >>= 1;
		shift++;
	}
	return v + (shift << 11);
}

static u32 decode(cubo_u16 v)
{
	return v < 4096 ? v : (2048U | (v & 2047U)) << ((v >> 11) - 1);
}

static void remember(struct cubo_state *s, u32 v)
{
	unsigned slot = s->index;
	s->index = (slot + 1) & 15;
	s->history[slot] = encode(v);
	if (v >= s->bw || s->winner == slot) {
		int expired = v < s->bw;
		s->winner = slot;
		s->bw = v;
		if (expired) {
			for (unsigned i = 0; i < 16; i++) {
				u32 old = decode(s->history[i]);
				if (old > s->bw) {
					s->bw = old;
					s->winner = i;
				}
			}
		}
	}
}

static u32 rate(u64 count, u32 mss, u32 span)
{
	if (!mss || !span)
		return 0;
	if (count > 0xffffffffULL * span / (15625ULL * mss))
		return 0xffffffffU;
	return count * mss * 15625 / span;
}

static u32 packets(u32 b, u32 us, u32 mss)
{
	u64 n = (u64)b * us;
	return n ? sat(1 + (n - 1) / (15625 * larger(1, mss))) : 0;
}

static int limited(const struct cubo_input *a)
{
	return a->app_limited || a->rwnd_limited || a->idle_restart;
}

static int lifted(u64 rtt, u64 base)
{
	return rtt >= base + larger(5000, (base + 19) / 20);
}

static int measure(struct cubo_state *s, const struct cubo_input *a)
{
	u32 bw = larger(s->bw, load(s->peak));
	u32 bdp = (bw && s->rtt && a->mss) ? packets(bw, s->rtt, a->mss) : 0;
	u32 thresh = bdp ? larger(4, bdp / 4) : larger(4, a->cwnd / 4);
	int low = a->inflight <= thresh ||
		  (s->phase == REF_RTT && a->inflight <= larger(16, a->cwnd));
	u32 r = a->rtt;
	if (r && a->srtt && s->rtt && !a->idle_restart &&
	    s->phase != DRAIN && s->phase != REF_RTT) {
		u32 j = (u32)s->jitter * 500U;
		if (r < a->srtt) {
			u32 dev = a->srtt - r;
			j = dev > j ? (j + dev) / 2 : (15 * j + dev) / 16;
		} else if (r <= s->rtt + larger(2000, s->rtt / 40)) {
			j = 15 * j / 16;
		}
		s->jitter = smaller(255, (j + 250) / 500);
	}
	if (!low)
		s->flags &= ~LOW;
	if (a->lost) {
		s->samples = 0;
		s->flags |= LOW;
	}
	if (!r || a->idle_restart)
		return 0;
	if (s->rtt && r > s->rtt) {
		if (!low || (s->flags & LOW))
			return 0;
		s->flags |= LOW;
		u32 cand = load(s->candidate);
		u64 lo = smaller(r, cand), hi = larger(r, cand);
		if (!s->samples || hi * 100 > lo * 105 ||
		    (s->samples >= 2 && (u64)cand * (998 + s->samples) > lo * 1050)) {
			s->samples = 1;
			store(s->candidate, r);
			return 0;
		}
		if (s->samples == 1) {
			s->samples = 2 + ((hi - lo) * 1000 + lo - 1) / lo;
			store(s->candidate, lo);
			return 0;
		}
		r = lo;
	}
	s->rtt = r;
	s->refreshed = a->now;
	s->samples = 0;
	s->feedback &= ~TRIED;
	return 1;
}

static int low_loss(const struct cubo_state *s)
{
	return !s->shallow && s->lost && s->delivered && s->measured &&
	       (s->delivered < 8 || 4 * s->measured >= s->delivered) && !(s->flags & ABOVE);
}

static int cap(const struct cubo_state *s, u64 raw)
{
	if (s->phase != FAST_START && s->phase != ACTIVE_PROBE)
		return 0;
	if ((s->feedback & RANDOM) && load(s->raw_base))
		return raw * 50 <= 51ULL * load(s->raw_base);
	return raw <= s->bw;
}

#ifndef CUBO_PROBE_LOSS_PERCENT
#define CUBO_PROBE_LOSS_PERCENT 2
#endif

static int finish(struct cubo_state *s, const struct cubo_input *a)
{
	u32 d = s->delivered, l = s->lost, n = d + l;
	u64 b = s->bw, p = load(s->peak), raw = load(s->raw_peak);
	int valid = d && p && !(s->flags & (LIMITED | ECHO));
	int high = 100 * s->high > 85 * s->measured;
	int persist = high && (s->feedback & HIGH) && p * 100 <= b * 105;
	int shallow = raw && !(s->flags & (LIMITED | CLEAN)) && !high &&
		      d >= 32 && l >= d && s->measured == d && raw * 100 < b * 74 &&
		      (!(s->flags & ECHO) || raw * n * 100 >= b * d * 74);
	u32 rtt = a->rtt ? a->rtt : s->rtt;
	int flat = !(s->flags & ABOVE) && (s->flags & CLEAN) &&
		   (!a->rtt || !lifted(a->rtt, s->rtt));
	int overflow = (s->phase == FAST_START || s->phase == ACTIVE_PROBE) &&
		       b && raw && rtt && flat && !(s->flags & LIMITED) &&
		       !(s->feedback & RANDOM) && !high && !shallow && d >= 32 &&
		       100ULL * raw >= 98ULL * b &&
		       100ULL * l > CUBO_PROBE_LOSS_PERCENT * (u64)n &&
		       10ULL * a->inflight > 11ULL * packets(raw, rtt, a->mss);
	u8 f = s->feedback & (REFRESH | TRIED);
	if (high)
		f |= HIGH;
	if (persist)
		f |= PERSIST;
	if (overflow) {
		p = raw;
	} else if (shallow) {
		p = raw;
		f |= MODERATE;
	} else if (low_loss(s) || ((s->feedback & RANDOM) && !high && l && d &&
		   s->measured && (d < 8 || 4 * s->measured >= d) &&
		   100ULL * a->srtt <= 125ULL * s->rtt)) {
		f |= RANDOM;
		int burst = s->phase == FAST_START && b && raw > b && !(s->flags & CLEAN) &&
			    !(s->feedback & (RANDOM | MODERATE | SEVERE)) && d >= 32 && l * 4 >= d;
		/* A delivery-limited drain must not re-credit the preceding overflow. */
		if (!a->sample_lost && !burst && raw && a->pacing_rate &&
		    !(s->phase == DRAIN && load(s->delivery)) &&
		    a->ca < CUBO_CWR && !(s->flags & LIMITED)) {
			u64 comp = smaller(raw * n / d, a->pacing_rate / 64);
			int capped = (s->phase == CRUISE && raw <= b) || cap(s, raw);
			p = larger(p, capped ? smaller(comp, b) : comp);
		}
	} else if (d >= 32 && (17 * l >= 3 * d || (high && 24 * l >= d))) {
		f |= SEVERE;
	} else if (persist) {
		f |= MODERATE;
	}
	if (!high && 5 * l > n && p && d && !(s->flags & LIMITED)) {
		if (s->streak < 3)
			s->streak++;
		if (s->streak == 3)
			s->flags |= SOFT;
	} else {
		s->streak = 0;
	}
	int drop = d && p && !(s->flags & LIMITED) && !s->ref_echo &&
		   s->phase != REF_RTT && !(s->feedback & REFRESH) &&
		   high && p * 10 < b * 7;
	if ((s->phase != FAST_START && shallow) || drop) {
		if (load(s->suspect)) {
			for (unsigned i = 0; i < 16; i++)
				s->history[i] = 0;
			s->bw = 0;
			remember(s, sat(larger(p, load(s->suspect)) * 105 / 100));
			store(s->suspect, 0);
			store(s->raw_base, raw);
			s->backoff = 0;
			f |= DOWN;
		} else {
			store(s->suspect, sat(p));
		}
	} else {
		store(s->suspect, 0);
	}
	if (!(f & DOWN)) {
		if (valid && !((f & RANDOM) && p < b))
			remember(s, sat(p));
		else if (!valid && p > b) {
			s->index = (s->index + 15) & 15;
			remember(s, sat(p));
		}
	}
	if (raw && !(f & DOWN) && s->phase == CRUISE)
		store(s->raw_base, raw);
	if (s->bw > b && 100ULL * s->bw >= 105 * b)
		s->backoff = 0;
	if (s->phase == FAST_START && valid) {
		if (raw * 10 >= 11ULL * load(s->baseline)) {
			store(s->baseline, raw);
			s->stall = 0;
		} else if (s->stall < 3) {
			s->stall++;
		}
	}
	s->shallow = shallow;
	s->ref_echo = 0;
	s->feedback = f;
	s->flags &= ~(LIMITED | ECHO | ABOVE | CLEAN);
	s->delivered = s->lost = s->high = s->measured = 0;
	store(s->peak, 0);
	store(s->raw_peak, 0);
	return overflow;
}

static int probe_overflow(const struct cubo_state *s, const struct cubo_input *a, u32 raw)
{
	/* Only an aligned full-round ACK can compare flight to delivery here.
	 * With flat RTT, look for excess flight at or above the raw baseline.
	 * Leave partial samples and RTT-visible queues to the existing brakes. */
	if ((s->phase != FAST_START && s->phase != ACTIVE_PROBE) ||
	    !raw || !a->rtt || lifted(a->rtt, s->rtt) || (s->flags & LIMITED) ||
	    a->sample < 32 || a->sample != a->acked || a->sample != s->delivered ||
	    a->ack_span < s->rtt || 100ULL * raw < 98ULL * s->bw)
		return 0;
	u64 lost = a->sample_lost ? a->sample_lost : s->lost;
	return 100 * lost > CUBO_PROBE_LOSS_PERCENT * (a->sample + lost) &&
	       10ULL * a->inflight > 11ULL * packets(raw, a->rtt, a->mss);
}

static u32 sample(struct cubo_state *s, const struct cubo_input *a,
		  struct cubo_output *o, int *overflowed)
{
	u64 r = a->rtt, base = s->rtt, high = base + larger(8000, base / 4);
	if (limited(a))
		s->flags |= LIMITED;
	if (s->phase == DRAIN || s->phase == REF_RTT || (s->feedback & REFRESH))
		s->flags |= ECHO;
	if (s->phase == REF_RTT || (s->feedback & REFRESH))
		s->ref_echo = 1;
	u32 d = a->acked, l = a->lost;
	while (d > 65535U - s->delivered || l > 65535U - s->lost) {
		s->delivered >>= 1;
		s->lost >>= 1;
		s->measured >>= 1;
		s->high >>= 1;
		d >>= 1;
		l >>= 1;
	}
	s->delivered += d;
	s->lost += l;
	if (r && a->acked && !a->idle_restart) {
		s->measured += d;
		if (!lifted(r, base))
			s->flags |= CLEAN;
		if (r * 10 > base * 11 && ((a->acked >= 16 && d * 8 >= s->delivered) ||
		    10ULL * a->srtt > 11 * base || r > high))
			s->flags |= ABOVE;
		if (r > high)
			s->high += d;
	}
	u32 span = larger(a->send_span, a->ack_span);
	if (!a->acked || !span || !base || !a->sample || !a->mss || a->idle_restart)
		return 0;
	span = larger(span, base);
	u32 v = rate(a->sample, a->mss, span);
	if (v > load(s->raw_peak))
		store(s->raw_peak, v);
	if (!*overflowed)
		*overflowed = probe_overflow(s, a, v);
	u64 loss = a->sample_lost;
	if (!loss && s->lost && s->delivered >= 16 && !(s->flags & ECHO) &&
	    !(lifted(r, base) && 2 * s->lost >= s->delivered) &&
	    (low_loss(s) || ((s->feedback & RANDOM) && !s->shallow)))
		loss = (u64)a->sample * s->lost / s->delivered;
	int low = s->feedback & RANDOM ? r <= high : 10 * r <= 11 * base;
	if (!*overflowed && loss && r && low && a->pacing_rate && a->ca < CUBO_CWR &&
	    !(s->flags & LIMITED) && !s->shallow) {
		int burst = s->phase == FAST_START && s->bw && v > s->bw && r > base &&
			    !(s->feedback & (RANDOM | MODERATE | SEVERE)) &&
			    a->sample >= 32 && loss * 4 >= a->sample;
		int overflow = lifted(r, base) && loss >= a->sample && 100ULL * v < 74ULL * s->bw;
		if (!burst && !overflow) {
			u64 ceiling = a->pacing_rate / 64;
			if ((s->phase == CRUISE && v <= s->bw) || cap(s, v))
				ceiling = smaller(ceiling, s->bw);
			u32 physical = smaller(ceiling, rate(a->sample + loss, a->mss, span));
			o->compensated = physical > v;
			v = physical;
		}
	}
	if (v > load(s->peak))
		store(s->peak, v);
	return v;
}

static void reset_feedback(struct cubo_state *s)
{
	s->sampling = s->windows = s->excess = s->queued = 0;
	store(s->delivery, 0);
	store(s->ceiling, 0);
}

/* 短窗只累计新交付，不重复相加有重叠的 TCP 速率样本。 */
static int brake(struct cubo_state *s, const struct cubo_input *a)
{
	u64 base = s->rtt;
	if (limited(a)) {
		reset_feedback(s);
		return 0;
	}
	if (!a->acked || !base || !a->rtt)
		return 0;
	u32 span = a->now - s->sampled;
	u32 delta = a->delivered - s->watermark;
	if (!s->sampling || span > base / 2 || delta > 0x7fffffffU) {
		reset_feedback(s);
		s->sampling = 1;
		s->sampled = a->now;
		s->watermark = a->delivered;
		return 0;
	}
	/* 将排队起点编码为本采样窗内的 1/16 RTT 刻度，向上取整。 */
	u32 unit = larger(1, base / 16);
	u64 j_pad = smaller(3ULL * (u64)s->jitter * 500ULL, larger(40000, base / 2));
	int rising = a->rtt >= base + larger(2000, base / 40) + j_pad;
	/* A path delay step can outlast R/16. On small startup flights,
	 * require RTT to still lead SRTT unless the queue is already deep. */
	if (s->phase == FAST_START && a->inflight < RAMP_FLIGHT && a->srtt &&
	    a->rtt < base + base / 3)
		rising = rising && a->inflight >= 128 &&
			 a->rtt >= (u64)a->srtt + larger(1, base / 400);
	int sustained = rising && s->queued && span >= (s->queue_tick + 1U) * unit;
	int signal = rising && s->queued;
	if (rising && !s->queued)
		s->queue_tick = ((u64)span + unit - 1) / unit;
	s->queued = rising;
	if (span >= larger(1, base / SAMPLES)) {
		u32 v = rate(delta, a->mss, span);
		u32 prev = load(s->delivery);
		s->sampled = a->now;
		s->watermark = a->delivered;
		s->queue_tick = 0;
		if (!v) {
			reset_feedback(s);
			return 0;
		}
		store(s->delivery, v);
		int stagnant = !s->jitter || !prev || 100ULL * v < 105ULL * prev;
		if (stagnant && a->pacing_rate > (u64)v * 64 * (100 + EXCESS_PERCENT) / 100)
			s->excess = smaller(EXCESS_WINDOWS, s->excess + 1);
		else
			s->excess = 0;
		s->windows = smaller(8, s->windows + 1);
		u64 pace = a->pacing_rate / 64;
		if (pace && (load(s->ceiling) ||
		    ((s->phase != FAST_START || signal) &&
		     (s->windows == 8 ||
		      (s->excess == EXCESS_WINDOWS && a->inflight >= RAMP_FLIGHT))))) {
			u32 div = a->inflight < RAMP_FLIGHT ? 8 :
				  smaller(32, 12ULL * a->inflight / RAMP_FLIGHT);
			u64 step = pace / div;
			if (100ULL * v < 105ULL * prev &&
			    (a->inflight < RAMP_FLIGHT || s->excess == EXCESS_WINDOWS))
				step /= 2;
			store(s->ceiling, sat(pace + larger(1, step)));
		}
	}
	return sustained && a->inflight >= 32 && s->excess == EXCESS_WINDOWS;
}

static u32 base_probe_gain(const struct cubo_state *s)
{
	static const u32 gains[] = {320, 410, 512, 614};
	return s->flags & SOFT ? 307 : gains[s->step];
}

static u32 probe_gain(const struct cubo_state *s)
{
	u32 g = base_probe_gain(s);
	if (low_loss(s) && s->delivered >= 8 && !(s->flags & LIMITED) &&
	    !(load(s->baseline) && 100ULL * load(s->raw_peak) >= 98ULL * load(s->baseline))) {
		u32 den = 100 * s->delivered;
		u64 dyn = (256ULL * 112 * (s->delivered + s->lost) + den - 1) / den;
		g = larger(g, smaller(dyn, 896));
	}
	return g;
}

static void enter(struct cubo_state *s, u32 now, enum cubo_phase phase, int slow)
{
	s->phase = phase;
	s->since = now;
	s->feedback &= ~REFRESH;
	s->flags = (s->flags & ~SLOW) | (slow ? SLOW : 0);
	reset_feedback(s);
	if (phase == ACTIVE_PROBE) {
		store(s->baseline, larger(s->bw, load(s->peak)));
		store(s->raw_base, larger(load(s->raw_base), load(s->raw_peak)));
	}
}

static void light_drain(struct cubo_state *s, u32 now)
{
	u32 delivery = load(s->delivery);
	enter(s, now, DRAIN, 0);
	store(s->delivery, delivery);
}

static void decide(struct cubo_state *s, const struct cubo_input *a, int boundary,
		   int fresh, u32 v, u32 b, u32 bdp, int probe, int overflowed)
{
	u32 now = a->now;
	u64 t = now - s->since, r = s->rtt;
	u8 f = s->feedback;
	if (a->ca >= CUBO_CWR) {
		if (s->phase != DRAIN || !(s->flags & SLOW)) {
			s->step = 0;
			enter(s, now, DRAIN, 1);
		}
		return;
	}
	if (overflowed) {
		s->step = 0;
		s->backoff = smaller(3, s->backoff + 1);
		enter(s, now, DRAIN, 0);
		store(s->delivery, v);
		return;
	}
	if (s->phase == FAST_START) {
		if (brake(s, a)) {
			light_drain(s, now);
		} else if (s->stall >= 3 || (boundary && (f & (PERSIST | SEVERE)))) {
			int drain = a->inflight > bdp || (f & (PERSIST | SEVERE));
			enter(s, now, drain ? DRAIN : CRUISE, drain);
		}
		return;
	}
	if (boundary && s->phase != DRAIN && ((f & DOWN) || s->shallow)) {
		if (f & DOWN)
			s->step = 0;
		enter(s, now, CRUISE, 0);
		return;
	}
	if (boundary && (f & SEVERE) && s->phase != DRAIN &&
	    (s->phase != CRUISE || (f & HIGH))) {
		s->step = 0;
		enter(s, now, DRAIN, 1);
		return;
	}
	if (!r || !b)
		return;
	switch (s->phase) {
	case DRAIN: {
		int slow = s->flags & SLOW;
		int drained = a->acked && a->rtt && 20ULL * a->inflight <= 21ULL * bdp &&
			      !lifted(larger(a->rtt, a->srtt), r);
		if (drained || 2 * t >= (slow ? 3 : 2) * r || (boundary && (f & DOWN)))
			enter(s, now, CRUISE, slow);
		break;
	}
	case CRUISE: {
		if (fresh)
			s->feedback &= ~REFRESH;
		u64 cap_t = smaller(0x7fffffffULL, 4 * r);
		if (!(s->feedback & REFRESH) && t > cap_t)
			s->since = now - (u32)cap_t;
		u32 age = now - s->refreshed;
		if (age >= 45000000U)
			s->refreshed = now - 45000000U;
		if (limited(a)) {
			s->backoff = 0;
			break;
		}
		if (boundary && (f & PERSIST) && t >= 2 * r) {
			enter(s, now, DRAIN, 0);
			break;
		}
		if (a->ca != CUBO_OPEN && !probe)
			break;
		u32 wait = larger(1 + s->backoff, s->flags & SLOW ? 2 : 1);
		if (age >= 45000000 && 10ULL * a->srtt > 13 * r)
			enter(s, now, REF_RTT, 0);
		else if (age >= 20000000 && !(s->feedback & TRIED)) {
			s->feedback |= TRIED | REFRESH;
			s->since = now;
		} else if (t >= r && (s->feedback & REFRESH))
			s->feedback &= ~REFRESH;
		else if (t >= wait * r && !(f & MODERATE))
			enter(s, now, ACTIVE_PROBE, 0);
		break;
	}
	case ACTIVE_PROBE: {
		if ((boundary && (f & PERSIST)) || (a->rtt > r + larger(30000, r / 2) &&
		    s->measured && 2 * s->high > s->measured)) {
			s->backoff = smaller(3, s->backoff + 1);
			s->step = 0;
			enter(s, now, DRAIN, 1);
			break;
		}
		if (4 * t >= 3 * r && brake(s, a)) {
			if (s->step > 0)
				s->step--;
			light_drain(s, now);
			break;
		}
		if (a->ca == CUBO_RECOVERY && !probe) {
			if (t >= 2 * r)
				enter(s, now, CRUISE, 0);
			break;
		}
		if (limited(a)) {
			if (2 * t >= 3 * r)
				enter(s, now, CRUISE, 0);
			break;
		}
		if (f & MODERATE)
			break;
		u64 baseline = load(s->baseline);
		u32 target_g = base_probe_gain(s);
		if ((s->flags & SOFT) && t <= 2 * r && 10ULL * v >= 11 * baseline) {
			s->flags &= ~SOFT;
			s->backoff = 0;
			enter(s, now, ACTIVE_PROBE, 0);
		} else if (t >= r && 5120ULL * b >= baseline * (5120 + 13ULL * (target_g - 256))) {
			s->backoff = 0;
			s->step = smaller(3, s->step + 1);
			enter(s, now, ACTIVE_PROBE, 0);
		} else if (2 * t >= (s->flags & SOFT ? 4 : 3) * r) {
			s->backoff = smaller(3, s->backoff + 1);
			if (s->step > 0)
				s->step--;
			int loss_q = s->lost && !low_loss(s) && !(f & RANDOM);
			int queue = 20ULL * a->inflight > 21ULL * bdp || loss_q || lifted(a->rtt, r);
			enter(s, now, queue ? DRAIN : CRUISE, 0);
		}
		break;
	}
	case REF_RTT:
		if (fresh || (s->samples && (s->flags & LOW)) ||
		    (t >= 150000 && 2 * t >= 5 * r)) {
			if (!fresh) {
				s->refreshed = s->samples ? now - 35000000U : now;
				if (!s->samples)
					s->feedback &= ~TRIED;
			}
			enter(s, now, CRUISE, 0);
		}
		break;
	}
}

static void output(struct cubo_state *s, const struct cubo_input *a, struct cubo_output *o,
		   int probe)
{
	u64 r = s->rtt, bdp = o->bdp, b = o->bandwidth;
	u32 g = 256, w = sat(4 * bdp);
	int severe = a->ca >= CUBO_CWR || (r && 2ULL * a->srtt > 3 * r);
	int protect = a->ca == CUBO_RECOVERY && r && 100ULL * a->srtt <= 135 * r &&
		      !(s->feedback & SEVERE);
	switch (s->phase) {
	case FAST_START:
		g = 896;
		w = sat(bdp * 9 / 2);
		break;
	case DRAIN:
		g = s->flags & SLOW ? 166 : 210;
		w = sat(3 * bdp / 2);
		if (load(s->delivery)) {
			g = 240;
			b = smaller(b, load(s->delivery));
		}
		break;
	case CRUISE:
		if (s->feedback & REFRESH)
			g = 218;
		break;
	case ACTIVE_PROBE:
		g = probe_gain(s);
		w = sat(larger(bdp * larger(1024, 2ULL * g) / 256,
			       bdp + larger(128, packets(b, 32000, a->mss))));
		break;
	case REF_RTT:
		g = 218;
		w = larger(16, bdp / 4);
		break;
	}
	if (a->idle_restart || (a->ca == CUBO_RECOVERY && !probe) ||
	    (s->feedback & MODERATE) || severe)
		g = smaller(g, 256);
	if (!severe && a->ca == CUBO_OPEN) {
		s->saved = 0;
		s->flags &= ~CUT;
	} else if (!s->saved) {
		s->saved = a->cwnd;
	}
	if (severe && !(s->flags & CUT)) {
		o->reduced = 1;
		o->ssthresh = larger(16, larger(bdp, 85ULL * s->saved / 100));
		s->flags |= CUT;
	}
	o->pacing_rate = b * g / 4;
	w = larger(4, bdp ? w : a->cwnd);
	if (a->idle_restart)
		w = smaller(w, a->cwnd);
	if ((s->phase != DRAIN && protect) ||
	    (low_loss(s) && !severe && !a->idle_restart && s->phase != REF_RTT &&
	     (s->phase != DRAIN || (!(s->flags & SLOW) && !load(s->delivery)))))
		w = larger(w, a->cwnd);
	if (s->phase == FAST_START || s->phase == ACTIVE_PROBE) {
		u64 ceiling = 64ULL * load(s->ceiling);
		if (ceiling) {
			o->pacing_rate = smaller(o->pacing_rate, ceiling);
			if (s->phase == FAST_START) {
				u32 budget = larger(b, larger(load(s->delivery), o->pacing_rate / 64));
				u32 span = sat(r + smaller(40000, r / 4));
				w = smaller(w, larger(32, packets(budget, span, a->mss)));
			}
		}
	}
	if (a->cwnd_limit)
		w = smaller(w, a->cwnd_limit);
	if (a->rwnd)
		w = smaller(w, a->rwnd);
	if (a->rate_limit)
		o->pacing_rate = smaller(o->pacing_rate, a->rate_limit);
	o->cwnd = w;
}

void cubo_init(struct cubo_state *s, const struct cubo_input *a)
{
	*s = (struct cubo_state){.phase = FAST_START, .next = a->delivered,
				 .since = a->now, .refreshed = a->now};
}

void cubo_on_tx_start(struct cubo_state *s)
{
	if (s->rtt || s->bw)
		s->idle = 1;
}

void cubo_on_loss(struct cubo_state *s, cubo_u32 cwnd)
{
	if (cwnd && !s->saved)
		s->saved = cwnd;
}

void cubo_on_undo(struct cubo_state *s, cubo_u32 now)
{
	s->flags &= ~CUT;
	s->saved = 0;
	if (s->phase == DRAIN && (s->flags & SLOW))
		enter(s, now, CRUISE, 0);
}

void cubo_on_ack(struct cubo_state *s, const struct cubo_input *a, struct cubo_output *o)
{
	struct cubo_input in;
	if (s->idle) {
		in = *a;
		in.idle_restart = 1;
		a = &in;
		s->idle = 0;
	}
	*o = (struct cubo_output){0};
	int fresh = measure(s, a);
	int boundary = a->acked && (a->prior - s->next) < 0x80000000U;
	u32 prev_raw = load(s->raw_peak);
	int round_overflow = 0;
	if (boundary) {
		round_overflow = finish(s, a);
		s->next = a->delivered;
	}
	int overflowed = round_overflow;
	u32 v = sample(s, a, o, &overflowed);
	u32 drain_rate = round_overflow ? prev_raw : v;
	o->bandwidth = larger(s->bw, larger(v, load(s->peak)));
	o->bdp = packets(o->bandwidth, s->rtt, a->mss);
	int probe = a->ca == CUBO_RECOVERY && !(s->flags & LIMITED) &&
		    !(s->feedback & (PERSIST | SEVERE | REFRESH)) && !s->shallow &&
		    (!s->rtt || 100ULL * a->srtt <= 125ULL * s->rtt);
	decide(s, a, boundary, fresh, overflowed ? drain_rate : v, o->bandwidth, o->bdp, probe,
	       overflowed);
	output(s, a, o, probe);
}
