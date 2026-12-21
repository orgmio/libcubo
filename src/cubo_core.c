/* SPDX-License-Identifier: GPL-2.0-only */
#include "cubo_core.h"

static inline cubo_u32 cubo_now_ms(cubo_u64 now_us)
{
	cubo_u32 ms = (cubo_u32)cubo_div_u64_u32(now_us, (cubo_u32)USEC_PER_MSEC);

	return ms ? ms : 1U;
}

cubo_u32 cubo_minmax_get(const struct cubo_minmax *m)
{
	return m->s[0].v;
}

cubo_u32 cubo_minmax_reset(struct cubo_minmax *m, cubo_u32 t, cubo_u32 meas)
{
	struct cubo_minmax_sample val = { .t = t, .v = meas };

	m->s[2] = val;
	m->s[1] = val;
	m->s[0] = val;
	return m->s[0].v;
}

static cubo_u32 cubo_minmax_subwin_update(struct cubo_minmax *m, cubo_u32 win,
					  const struct cubo_minmax_sample *val)
{
	cubo_u32 dt = val->t - m->s[0].t;

	if (dt > win) {
		m->s[0] = m->s[1];
		m->s[1] = m->s[2];
		m->s[2] = *val;
		if (val->t - m->s[0].t > win) {
			m->s[0] = m->s[1];
			m->s[1] = m->s[2];
			m->s[2] = *val;
		}
	} else if (m->s[1].t == m->s[0].t && dt > win / 4U) {
		m->s[2] = *val;
		m->s[1] = *val;
	} else if (m->s[2].t == m->s[1].t && dt > win / 2U) {
		m->s[2] = *val;
	}

	return m->s[0].v;
}

cubo_u32 cubo_minmax_running_max(struct cubo_minmax *m, cubo_u32 win,
				 cubo_u32 t, cubo_u32 meas)
{
	struct cubo_minmax_sample val = { .t = t, .v = meas };

	if (val.v >= m->s[0].v || (t - m->s[2].t) > win)
		return cubo_minmax_reset(m, t, meas);

	if (val.v >= m->s[1].v) {
		m->s[2] = val;
		m->s[1] = val;
	} else if (val.v >= m->s[2].v) {
		m->s[2] = val;
	}

	return cubo_minmax_subwin_update(m, win, &val);
}

static cubo_u32 cubo_safe_mss(cubo_u32 mss)
{
	return mss > 0 ? mss : 1460U;
}

static cubo_u32 cubo_max_sane_bw_64(const struct cubo_state *c,
				    const struct cubo_ack_in *in)
{
	cubo_u32 rtt = (c->flags & CUBO_FLAG_HAS_RTT) && c->min_rtt_us > 0U ?
		c->min_rtt_us : in->srtt_us;
	cubo_u32 flight = cubo_max(cubo_max(in->cwnd, in->packets_in_flight),
				   CUBO_MIN_CWND);
	cubo_u64 bytes;
	cubo_u64 base_bps;
	cubo_u64 cap_bps;
	cubo_u64 cap_64;

	if (rtt == 0U)
		return U32_MAX;

	bytes = (cubo_u64)(flight + 4U) * (cubo_u64)cubo_safe_mss(in->mss);
	if (bytes <= (~0ULL / (cubo_u64)USEC_PER_SEC))
		base_bps = cubo_div_u64(bytes * (cubo_u64)USEC_PER_SEC, rtt);
	else
		base_bps = cubo_div_u64(bytes, rtt) * (cubo_u64)USEC_PER_SEC;

	cap_bps = (base_bps > (~0ULL / 384ULL)) ?
		((base_bps >> CUBO_GAIN_SHIFT) * 384ULL) :
		((base_bps * 384ULL) >> CUBO_GAIN_SHIFT);
	if (in->max_pacing_rate > 0ULL && cap_bps > in->max_pacing_rate)
		cap_bps = in->max_pacing_rate;

	cap_64 = (cap_bps >> CUBO_BW_SHIFT) + 1ULL;
	return cap_64 > (cubo_u64)U32_MAX ? U32_MAX : (cubo_u32)cap_64;
}

static cubo_u64 cubo_bw_to_rate_bps(cubo_u32 bw_64bps, cubo_u32 gain_q8,
				    cubo_u64 max_pacing_rate)
{
	cubo_u64 bps = ((cubo_u64)bw_64bps) << CUBO_BW_SHIFT;
	cubo_u64 rate;

	if (bps > (~0ULL / (cubo_u64)gain_q8))
		rate = (bps >> CUBO_GAIN_SHIFT) * (cubo_u64)gain_q8;
	else
		rate = (bps * (cubo_u64)gain_q8) >> CUBO_GAIN_SHIFT;

	if (max_pacing_rate > 0 && rate > max_pacing_rate)
		rate = max_pacing_rate;

	return rate;
}

static cubo_u64 cubo_cwnd_to_rate_bps(cubo_u32 cwnd, cubo_u32 mss,
				      cubo_u32 rtt_us, cubo_u32 gain_q8,
				      cubo_u64 max_pacing_rate)
{
	cubo_u64 bytes = (cubo_u64)cwnd * (cubo_u64)cubo_safe_mss(mss);
	cubo_u64 denom = rtt_us > 0 ? (cubo_u64)rtt_us : (cubo_u64)USEC_PER_MSEC;
	cubo_u64 base_bps;
	cubo_u64 rate;

	if (bytes <= (~0ULL / (cubo_u64)USEC_PER_SEC))
		base_bps = cubo_div_u64(bytes * (cubo_u64)USEC_PER_SEC, denom);
	else
		base_bps = cubo_div_u64(bytes, denom) * (cubo_u64)USEC_PER_SEC;

	if (base_bps > (~0ULL / (cubo_u64)gain_q8))
		rate = (base_bps >> CUBO_GAIN_SHIFT) * (cubo_u64)gain_q8;
	else
		rate = (base_bps * (cubo_u64)gain_q8) >> CUBO_GAIN_SHIFT;

	if (max_pacing_rate > 0 && rate > max_pacing_rate)
		rate = max_pacing_rate;

	return rate;
}

static cubo_u32 cubo_rate_to_pkts(cubo_u32 rate_64bps, cubo_u32 rtt_us,
				  cubo_u32 mss)
{
	cubo_u32 safe_mss = cubo_safe_mss(mss);
	cubo_u64 bps;
	cubo_u64 bytes;
	cubo_u64 pkts;

	if (rate_64bps == 0 || rtt_us == 0)
		return CUBO_MIN_CWND;

	bps = ((cubo_u64)rate_64bps) << CUBO_BW_SHIFT;
	if (bps <= (~0ULL / (cubo_u64)rtt_us))
		bytes = cubo_div_u64(bps * (cubo_u64)rtt_us,
				     (cubo_u64)USEC_PER_SEC);
	else
		bytes = cubo_div_u64(bps, (cubo_u64)USEC_PER_SEC) *
			(cubo_u64)rtt_us;

	pkts = cubo_div_u64_u32(bytes + safe_mss - 1ULL, safe_mss);
	if (pkts < 2ULL)
		return 2U;
	if (pkts > (cubo_u64)U32_MAX)
		return U32_MAX;
	return (cubo_u32)pkts;
}

cubo_u64 cubo_core_bw_bps(const struct cubo_state *c)
{
	return ((cubo_u64)cubo_minmax_get(&c->max_bw)) << CUBO_BW_SHIFT;
}

cubo_u32 cubo_core_bdp_pkts(const struct cubo_state *c, cubo_u32 mss)
{
	cubo_u32 bw_64 = cubo_minmax_get(&c->max_bw);

	if (bw_64 == 0 || c->min_rtt_us == 0)
		return CUBO_MIN_CWND;

	return cubo_rate_to_pkts(bw_64, c->min_rtt_us, mss);
}

#define CUBO_SHORT_RTT_US 2000U
static bool cubo_is_short_rtt(const struct cubo_state *c)
{
	return c->min_rtt_us > 0U && c->min_rtt_us <= CUBO_SHORT_RTT_US;
}

static cubo_u32 cubo_sample_bw_64(const struct cubo_state *c,
				  const struct cubo_ack_in *in,
				  cubo_u32 mss, cubo_u32 cur_bw)
{
	cubo_u64 delivered_bytes = (cubo_u64)in->rs_delivered * (cubo_u64)mss;
	cubo_u32 eff_interval_us = (cubo_u32)in->rs_interval_us;
	cubo_u64 bw_sample;

	/*
	 * Filter sub-RTT ACK compression spikes: on sub-2ms paths, ACK
	 * coalescing frequently compresses rs_interval_us below actual
	 * RTT, fabricating 1.3-2.0x phantom bandwidth spikes.
	 */
	if ((c->flags & CUBO_FLAG_HAS_RTT) && c->min_rtt_us > 0U) {
		cubo_u32 floor_int = c->min_rtt_us;

		if (cubo_is_short_rtt(c) && in->rs_rtt_us > (cubo_s32)floor_int)
			floor_int = cubo_min((cubo_u32)in->rs_rtt_us,
					     c->min_rtt_us + (c->min_rtt_us >> 1));
		if (eff_interval_us < floor_int)
			eff_interval_us = floor_int;
	}

	bw_sample = cubo_div_u64_u32(delivered_bytes * CUBO_BW_USEC_NUM,
				     eff_interval_us);
	if (bw_sample == 0ULL && delivered_bytes > 0ULL)
		bw_sample = 1ULL;
	if (bw_sample > (cubo_u64)U32_MAX)
		bw_sample = (cubo_u64)U32_MAX;

	if (cubo_is_short_rtt(c)) {
		cubo_u32 sane_cap = cubo_max_sane_bw_64(c, in);

		if (bw_sample > (cubo_u64)sane_cap)
			bw_sample = (cubo_u64)sane_cap;
		/*
		 * Reject phantom ACK-compression spikes after an rwnd pause or
		 * when pacing rate itself was much lower than the reported burst.
		 */
		if (in->is_rwnd_limited && cur_bw > 0U &&
		    bw_sample > (cubo_u64)cur_bw)
			bw_sample = (cubo_u64)cur_bw;
		if (c->phase == CUBO_PHASE_ACTIVE_PROBE &&
		    in->current_pacing_rate > 0ULL) {
			cubo_u64 pace_64 = (in->current_pacing_rate >> CUBO_BW_SHIFT) + 1ULL;
			cubo_u64 pace_cap = (pace_64 * 276ULL) >> CUBO_GAIN_SHIFT; /* ~1.08x */

			if (bw_sample > pace_cap && pace_cap > 0ULL)
				bw_sample = pace_cap;
		}
	}

	return (cubo_u32)bw_sample;
}
void cubo_core_init(struct cubo_state *c, cubo_u64 now_us, cubo_u32 srtt_us,
		    cubo_u32 cwnd, cubo_u32 mss, cubo_u64 max_pacing_rate,
		    const struct cubo_params *params,
		    cubo_u64 *init_pacing_rate_out)
{
	cubo_u32 rtt = srtt_us > 0 ? srtt_us : (cubo_u32)USEC_PER_MSEC;

	cubo_memset(c, 0, sizeof(*c));
	c->phase = CUBO_PHASE_FAST_START;
	c->min_rtt_stamp_ms = cubo_now_ms(now_us);
	if (srtt_us > 0) {
		c->min_rtt_us = srtt_us;
		c->flags |= CUBO_FLAG_HAS_RTT;
	}
	c->saved_cwnd = cwnd;

	if (init_pacing_rate_out) {
		*init_pacing_rate_out = cubo_cwnd_to_rate_bps(
			cubo_max(cwnd, 2U), mss, rtt,
			params->startup_gain, max_pacing_rate);
	}
}

#define LOSS_SAMPLE_MIN 32U
#define PROBING CUBO_FLAG_PROBE_ACTIVE
#define DRAINED CUBO_FLAG_REF_RTT_DRAINED
#define CYCLE (PROBING | CUBO_DRAINING | CUBO_WAIT | CUBO_PROBE_OK | CUBO_SKIM)
#define STARTUP_REFILL_GAIN 384U /* 1.5x */

static cubo_u32 scale(cubo_u32 value, cubo_u32 gain)
{
	return (cubo_u32)cubo_min(((cubo_u64)value * gain) >> 8, (cubo_u64)U32_MAX);
}

/* The policer signal limits new capacity searches. Replacement traffic
 * has a separate eligibility rule and never advances the probe ladder.
 */
#define POLICER_PROBE_GAIN 269U
#define RECOVERY_PROBE_GAIN 294U
#define FLAT_REFILL_GAIN 320U
#define SPARSE_REFILL_GAIN 282U

static cubo_u32 probe_gain(const struct cubo_state *c, const struct cubo_params *p)
{
	static const cubo_u32 gains[] = {333, 358, 384};

	if (c->policer)
		return cubo_min(POLICER_PROBE_GAIN, p->probe_gain);
	if (c->recovery_probe)
		return cubo_min(RECOVERY_PROBE_GAIN, p->probe_gain);
	return cubo_min(gains[cubo_min((unsigned)c->step, 2U)], p->probe_gain);
}

cubo_u32 cubo_core_pacing_gain_q8(const struct cubo_state *c,
				 const struct cubo_params *p, cubo_u32 srtt_us)
{
	(void)srtt_us;
	if (c->phase == CUBO_PHASE_FAST_START)
		return c->startup_guard ? cubo_min(p->startup_gain, STARTUP_REFILL_GAIN) :
			p->startup_gain;
	if (c->phase == CUBO_PHASE_DRAIN)
		return 65536U / cubo_max(p->startup_gain, 256U);
	if (c->flags & PROBING)
		return probe_gain(c, p);
	if (c->flags & CUBO_DRAINING)
		return 192;
	if (c->flags & CUBO_SKIM)
		return 230;
	return 256;
}

cubo_u32 cubo_core_cwnd_gain_q8(const struct cubo_state *c, const struct cubo_params *p)
{
	if (c->phase == CUBO_PHASE_REF_RTT)
		return 0;
	return c->phase == CUBO_PHASE_FAST_START ?
		cubo_min(p->startup_gain, CUBO_START_CWND_MAX) : 640;
}

static void cruise(struct cubo_state *c, cubo_u32 now, cubo_u8 rounds)
{
	c->phase = CUBO_PHASE_ACTIVE_PROBE;
	c->flags &= ~(CYCLE | DRAINED);
	c->flags |= CUBO_WAIT;
	c->phase_start_us = now;
	c->wait_rounds = rounds;
	c->recovery_probe = 0;
	c->target_rate = cubo_minmax_get(&c->max_bw);
}

static void arm_measurement(struct cubo_state *c, cubo_u32 delivered)
{
	c->measure_delivered = delivered;
	c->flags |= CUBO_MEASURE;
}

static void set_baseline(struct cubo_state *c, cubo_u32 rtt, cubo_u32 now)
{
	c->min_rtt_us = rtt;
	c->min_rtt_stamp_ms = now;
	c->flags |= CUBO_FLAG_HAS_RTT;
	c->flags &= ~(CUBO_MEASURE | CUBO_SKIM_DONE | CUBO_RETRY);
	c->candidates = 0;
	c->queued = 0;
}

static bool heavy_loss(const struct cubo_state *c)
{
	return c->round_delivered >= LOSS_SAMPLE_MIN && 49U * c->round_losses >= c->round_delivered;
}

static bool severe_congestion(const struct cubo_state *c, const struct cubo_ack_in *in)
{
	return in->ca_state == CUBO_CA_CWR || in->ca_state == CUBO_CA_LOSS ||
		c->shrink_bw || heavy_loss(c);
}

static bool low_flight_target(const struct cubo_state *c, const struct cubo_ack_in *in,
			      cubo_u32 bdp)
{
	if (in->packets_in_flight <= bdp)
		return true;
	if (!c->candidate_us || c->candidate_us <= c->min_rtt_us)
		return false;
	return in->packets_in_flight <=
		cubo_rate_to_pkts(cubo_minmax_get(&c->max_bw), c->candidate_us, in->mss);
}

/* Only a packet sent after the low-flight watermark can validate an upward shift. */
static void observe_rtt(struct cubo_state *c, const struct cubo_ack_in *in, cubo_u32 now)
{
	cubo_u32 rtt, delta;

	if (in->rs_rtt_us <= 0)
		return;
	rtt = in->rs_rtt_us;
	if (!c->min_rtt_us || rtt < c->min_rtt_us) {
		set_baseline(c, rtt, now);
		return;
	}
	if (!(c->flags & CUBO_MEASURE) ||
	    (c->phase == CUBO_PHASE_REF_RTT ?
	     (in->ca_state == CUBO_CA_CWR || in->ca_state == CUBO_CA_LOSS) :
	     severe_congestion(c, in)) ||
	    in->rs_losses > 0 || (cubo_s32)(in->prior_delivered - c->measure_delivered) < 0)
		return;

	c->flags &= ~CUBO_MEASURE;
	if (rtt - c->min_rtt_us <= cubo_max(1000U, c->min_rtt_us / 20)) {
		if (in->ca_state == CUBO_CA_OPEN || c->phase == CUBO_PHASE_REF_RTT)
			set_baseline(c, c->min_rtt_us, now);
		return;
	}
	if (c->phase == CUBO_PHASE_REF_RTT) {
		set_baseline(c, rtt, now);
		return;
	}
	delta = cubo_max(rtt, c->candidate_us) - cubo_min(rtt, c->candidate_us);
	if (!c->candidates || delta > cubo_min(rtt, c->candidate_us) / 20) {
		c->candidate_us = rtt;
		c->candidates = 1;
	} else {
		c->candidate_us = cubo_min(rtt, c->candidate_us);
		if (++c->candidates == 3)
			set_baseline(c, c->candidate_us, now);
	}
}

static void finish_startup(struct cubo_state *c, const struct cubo_ack_in *in,
			   cubo_u32 bw)
{
	bool loss = heavy_loss(c), guarded = c->startup_guard;

	if (!c->fast_base_bw || 4ULL * bw >= 5ULL * c->fast_base_bw) {
		c->fast_base_bw = bw;
		c->stall_rounds = 0;
	} else {
		c->stall_rounds++;
	}
	/* One or two losses can cross 2% in a small, growing flight.
	 * Give delivery one bounded round to confirm the growth.
	 */
	c->startup_guard = loss && !guarded && !c->stall_rounds &&
		c->round_losses <= 2 && c->samples && !c->elevated &&
		!cubo_is_short_rtt(c) && in->srtt_us &&
		in->srtt_us <= c->min_rtt_us + c->min_rtt_us / 10 &&
		in->ca_state != CUBO_CA_LOSS;
	if ((loss && !c->startup_guard) || c->stall_rounds >= 4 ||
	    ((guarded || c->queued >= 2) && c->stall_rounds)) {
		c->phase = CUBO_PHASE_DRAIN;
		c->phase_start_us = in->now_us;
		c->startup_guard = 0;
	}
}

static void clear_round(struct cubo_state *c)
{
	c->samples = c->elevated = 0;
	c->round_delivered = c->round_losses = 0;
	c->round_bw_hi = 0;
}

/* A delivery sample excludes retransmissions that consumed pacing budget.
 * Maintain at most the existing peak. Never use this estimate for growth.
 */
static void account_retransmits(struct cubo_state *c, const struct cubo_ack_in *in,
				cubo_u32 bw)
{
	cubo_u32 d = c->round_bw_hi;
	cubo_u64 cost;

	if (in->ca_state != CUBO_CA_RECOVERY || c->ca_state_prev != CUBO_CA_RECOVERY ||
	    !(c->flags & CUBO_WAIT) || (c->flags & CUBO_RESTRICTED) || !c->samples ||
	    c->lossy < 2 || c->policer || c->queued || c->round_delivered < LOSS_SAMPLE_MIN ||
	    heavy_loss(c) || d >= bw || !in->srtt_us ||
	    in->srtt_us > c->min_rtt_us + c->min_rtt_us / 2)
		return;

	cost = cubo_div_u64_u32((cubo_u64)d * c->round_losses, c->round_delivered);
	cubo_minmax_running_max(&c->max_bw, CUBO_BW_WIN_ROUNDS, c->round_cnt,
				cubo_min(cost + d, bw));
}

/* A restored window or a refill can itself cause a burst on a lossy
 * path. Discount that evidence only when deciding on a NEW policer.
 * The restricted case allows at most the 1.25x refill's excess.
 */
static bool recovery_burst(const struct cubo_state *c, const struct cubo_ack_in *in)
{
	cubo_u32 r = c->min_rtt_us;

	if (c->lossy < 2)
		return false;
	if (c->flags & CUBO_RESTORE)
		return true;
	if (in->ca_state != CUBO_CA_RECOVERY || !r || !in->srtt_us)
		return false;
	if (in->srtt_us <= r + r / 20 &&
	    in->cwnd <= scale(cubo_core_bdp_pkts(c, in->mss), 384))
		return true;
	return (c->flags & CUBO_RESTRICTED) && in->srtt_us <= r + r / 10 &&
		4U * c->round_losses <= c->round_delivered;
}

static void finish_delivery(struct cubo_state *c, const struct cubo_ack_in *in)
{
	cubo_u32 bw = cubo_minmax_get(&c->max_bw), d = c->round_bw_hi;
	bool high = c->samples && 10U * c->elevated > 9U * c->samples;
	bool capped = c->rate_capped != 0;
	bool low = 100ULL * d < 74ULL * bw;
	bool short_path = cubo_is_short_rtt(c);

	c->round_cnt++;
	if (capped)
		c->rate_capped--;
	c->queued = high ? cubo_min((unsigned)c->queued + 1U, 2U) : 0;
	c->lossy = c->round_losses && !high && !short_path ?
		cubo_min((unsigned)c->lossy + 1U, 3U) : 0;
	/* Retain the rate before the first burst. An active probe already
	 * saved it and FAST_START owns the same storage as fast_base_bw.
	 */
	if (!c->policer && !high && c->round_delivered >= LOSS_SAMPLE_MIN &&
	    8U * c->round_losses > c->round_delivered &&
	    (short_path || c->phase == CUBO_PHASE_ACTIVE_PROBE) &&
	    !recovery_burst(c, in)) {
		if (!short_path && !(c->flags & PROBING))
			c->safe_rate = bw;
		c->policer = 1;
	}
	if (c->queued || c->shrink_bw || bw >= c->safe_rate)
		c->replacing = 0;
	if (c->phase == CUBO_PHASE_FAST_START)
		finish_startup(c, in, bw);

	/* The second low round confirms contraction even if the first set a cap. */
	if (!low || !(high || c->round_losses)) {
		c->shrink_bw = 0;
	} else if (c->shrink_bw) {
		cubo_minmax_reset(&c->max_bw, c->round_cnt, cubo_max(c->shrink_bw, d));
		c->saved_cwnd = cubo_core_bdp_pkts(c, in->mss);
		c->replacing = 0;
		c->safe_rate = cubo_minmax_get(&c->max_bw);
		c->shrink_bw = 0;
		cruise(c, in->now_us, 4);
		c->flags &= ~CUBO_RESTRICTED;
		c->step = 0;
		return;
	} else if (!capped) {
		c->shrink_bw = d;
		c->replacing = 0;
		c->saved_cwnd = cubo_min(c->saved_cwnd,
			scale(cubo_rate_to_pkts(d, c->min_rtt_us, in->mss), 640));
	}

	if (c->phase == CUBO_PHASE_ACTIVE_PROBE && (heavy_loss(c) || c->shrink_bw)) {
		cruise(c, in->now_us, 4);
		c->flags |= CUBO_RESTRICTED;
		if (high && c->shrink_bw)
			c->target_rate = d;
		c->step = 0;
		return;
	}
	if (c->shrink_bw)
		return;
	if (!capped && c->phase == CUBO_PHASE_ACTIVE_PROBE)
		account_retransmits(c, in, bw);
	if ((c->flags & CUBO_RESTRICTED) && in->ca_state == CUBO_CA_RECOVERY &&
	    c->wait_rounds > 3U)
		c->wait_rounds = 3U;
	c->flags &= ~CUBO_RESTRICTED;
}

static cubo_u32 measure(struct cubo_state *c, const struct cubo_ack_in *in)
{
	cubo_u32 d = 0, r = c->min_rtt_us;
	bool limited = in->is_app_limited || in->is_rwnd_limited;

	if (c->phase == CUBO_PHASE_REF_RTT || (c->flags & CUBO_RESTORE))
		limited = true;
	if (c->phase == CUBO_PHASE_FAST_START && !in->is_cwnd_limited &&
	    cubo_max((cubo_u64)in->packets_in_flight + in->acked_sacked,
		     (cubo_u64)in->rs_delivered) < in->cwnd / 4)
		limited = true;
	if (limited)
		c->flags |= CUBO_LIMITED;
	if (in->rs_rtt_us > 0 && r) {
		if (c->samples == 255) {
			c->samples >>= 1;
			c->elevated >>= 1;
		}
		c->samples++;
		if ((cubo_u32)in->rs_rtt_us > r + cubo_max(5000U, r / 20 * 3))
			c->elevated++;
	}
	c->round_delivered = cubo_min((cubo_u64)c->round_delivered + in->acked_sacked, U16_MAX);
	if (in->rs_losses > 0)
		c->round_losses = cubo_min((cubo_u32)c->round_losses + in->rs_losses, U16_MAX);
	if (in->rs_interval_us > 0 && in->rs_delivered) {
		cubo_u32 bw = cubo_minmax_get(&c->max_bw);

		d = cubo_sample_bw_64(c, in, cubo_safe_mss(in->mss), bw);
		c->round_bw_hi = cubo_max(c->round_bw_hi, d);
		if (d && !limited && !c->fast_base_bw && c->phase == CUBO_PHASE_FAST_START)
			c->fast_base_bw = d;
		if ((!limited && c->phase != CUBO_PHASE_REF_RTT) || d > bw)
			cubo_minmax_running_max(&c->max_bw, CUBO_BW_WIN_ROUNDS, c->round_cnt, d);
	}
	return d;
}

/* Flat-path replacement restores delivery, never the probe ladder.
 * With a policer signal, enter only on a deficit larger than 2% outside
 * a restricted round. Hold until the reference is met to avoid toggling
 * at the entry boundary. Every ACK must still satisfy the safety checks.
 */
static cubo_u32 refill_gain(struct cubo_state *c, const struct cubo_ack_in *in,
			    cubo_u32 bw, cubo_u32 bdp)
{
	cubo_u32 r = c->min_rtt_us;
	bool flat;

	if (bw >= c->safe_rate)
		c->replacing = 0;
	if (c->shrink_bw || c->queued || in->is_app_limited || in->is_rwnd_limited ||
	    !in->acked_sacked || in->rs_rtt_us <= 0 || !r)
		return 0;
	flat = (cubo_u32)in->rs_rtt_us <= r + r / 20;
	if (flat && c->phase == CUBO_PHASE_FAST_START)
		return STARTUP_REFILL_GAIN;
	if (c->phase != CUBO_PHASE_ACTIVE_PROBE || in->srtt_us > r + r / 2)
		return 0;
	if (flat && c->lossy >= 2 && !c->policer)
		return FLAT_REFILL_GAIN;
	if (c->policer) {
		if (!flat || c->lossy < 2)
			return 0;
		if (!(c->flags & CUBO_RESTRICTED) && 50ULL * bw < 49ULL * c->safe_rate)
			c->replacing = 1;
		return c->replacing ? FLAT_REFILL_GAIN : 0;
	}
	if (heavy_loss(c) || (c->flags & (CUBO_RESTRICTED | CUBO_DRAINING)))
		return 0;

	/* Allow a smaller refill after a modest delay shift, but only for
	 * sparse losses below the queue threshold.
	 */
	if (!c->lossy || 100U * c->round_losses > bdp || !in->srtt_us ||
	    in->srtt_us > r + r / 10 ||
	    (cubo_u32)in->rs_rtt_us > r + cubo_max(5000U, r / 20 * 3))
		return 0;
	return flat ? FLAT_REFILL_GAIN : SPARSE_REFILL_GAIN;
}

/* Transient inputs shared by state transitions and both output decisions. */
struct ack_model {
	cubo_u32 bw, bdp, sample, elapsed, refill;
	bool blocked, severe;
};

static void refresh_rtt(struct cubo_state *c, const struct cubo_params *p,
			const struct cubo_ack_in *in, const struct ack_model *m)
{
	cubo_u32 ms = cubo_now_ms(in->now_us), age = ms - c->min_rtt_stamp_ms;
	cubo_u32 r = c->min_rtt_us, now = in->now_us;
	cubo_u64 timeout = cubo_max(1000ULL * p->probe_rtt_duration_ms,
				    3ULL * cubo_max(in->srtt_us, r));
	bool abort = in->ca_state == CUBO_CA_CWR || in->ca_state == CUBO_CA_LOSS;
	bool done = (c->flags & DRAINED) && !(c->flags & CUBO_MEASURE);

	if (abort || m->blocked || done || m->elapsed >= timeout) {
		if (age >= p->probe_rtt_interval_ms) {
			c->flags |= CUBO_RETRY;
			c->min_rtt_stamp_ms = ms - p->probe_rtt_interval_ms;
		}
		if (in->ca_state != CUBO_CA_CWR)
			c->flags |= CUBO_RESTORE;
		c->flags &= ~CUBO_MEASURE;
		c->next_rtt_delivered = in->delivered;
		clear_round(c);
		cruise(c, now, 1);
	} else if (!(c->flags & DRAINED) && in->packets_in_flight <= 4) {
		c->flags |= DRAINED;
		arm_measurement(c, in->delivered);
	}
}

static void drain(struct cubo_state *c, const struct cubo_ack_in *in,
		  const struct ack_model *m)
{
	if (in->packets_in_flight > m->bdp && m->elapsed < 2ULL * c->min_rtt_us)
		return;
	cruise(c, in->now_us, c->step ? 1 : 4);
	if (in->packets_in_flight > m->bdp) {
		c->flags |= CUBO_RESTRICTED;
		c->target_rate = c->shrink_bw && m->sample ? cubo_min(m->bw, m->sample) : m->bw;
	} else if (!m->severe) {
		arm_measurement(c, in->delivered);
	}
}

static bool start_calibration(struct cubo_state *c, const struct cubo_params *p,
			      const struct cubo_ack_in *in, const struct ack_model *m)
{
	cubo_u32 age = cubo_now_ms(in->now_us) - c->min_rtt_stamp_ms;

	if (m->blocked || (c->flags & (PROBING | CUBO_SKIM | CUBO_FLAG_IDLE_RESTART)) ||
	    age < p->probe_rtt_interval_ms)
		return false;
	if (!(c->flags & (CUBO_SKIM_DONE | CUBO_RESTRICTED))) {
		c->flags &= ~CUBO_WAIT;
		c->flags |= CUBO_SKIM | CUBO_SKIM_DONE;
	} else if (age >= 2ULL * p->probe_rtt_interval_ms &&
		   in->ca_state != CUBO_CA_CWR && in->ca_state != CUBO_CA_LOSS) {
		c->phase = CUBO_PHASE_REF_RTT;
		c->flags &= ~(CYCLE | CUBO_MEASURE);
		c->saved_cwnd = cubo_max(in->cwnd, m->bdp);
	} else {
		return false;
	}
	c->phase_start_us = in->now_us;
	return true;
}

static void run_probe(struct cubo_state *c, const struct cubo_params *p,
		      const struct cubo_ack_in *in, const struct ack_model *m)
{
	cubo_u32 r = c->min_rtt_us, d = m->sample, bdp = m->bdp;
	cubo_u32 elapsed = m->elapsed, now = in->now_us;
	cubo_u32 goal = scale(c->safe_rate, probe_gain(c, p));
	bool confirmed = elapsed <= 2ULL * r &&
		(cubo_s32)(in->prior_delivered - c->probe_delivered) >= 0 &&
		d > c->safe_rate && 5ULL * (d - c->safe_rate) >= 4ULL * (goal - c->safe_rate);

	if (confirmed)
		c->flags |= CUBO_PROBE_OK;
	if (elapsed < r || (elapsed < 2ULL * r && !(c->flags & CUBO_PROBE_OK) &&
	    in->packets_in_flight < cubo_rate_to_pkts(goal, r, in->mss)))
		return;
	c->step = (c->flags & CUBO_PROBE_OK) && !c->queued ?
		cubo_min((unsigned)c->step + 1U, 2U) : 0;
	if (c->step)
		c->policer = c->replacing = 0;
	c->flags &= ~(PROBING | CUBO_PROBE_OK);
	if (in->packets_in_flight <= bdp || (c->queued >= 2 && 100ULL * d >= 99ULL * c->safe_rate)) {
		/* Only a fresh, low-delay confirmation can skip the idle RTT.
		 * The next ACK starts a new probe with its own watermark.
		 */
		bool rapid = c->step && confirmed && !c->round_losses &&
			!cubo_is_short_rtt(c) && in->ca_state == CUBO_CA_OPEN &&
			in->rs_rtt_us > 0 && (cubo_u32)in->rs_rtt_us <= r + r / 20;

		cruise(c, now, rapid ? 0 : (c->step ? 1 : 4));
		if (!rapid && in->packets_in_flight <= bdp)
			arm_measurement(c, in->delivered);
		return;
	}
	c->flags |= CUBO_DRAINING;
	c->phase_start_us = now;
}

static void try_measure(struct cubo_state *c, const struct cubo_ack_in *in,
			const struct ack_model *m)
{
	if (!m->severe && !(c->flags & CUBO_MEASURE) && low_flight_target(c, in, m->bdp))
		arm_measurement(c, in->delivered);
}

enum probe_kind {
	PROBE_NONE, PROBE_CAPACITY, PROBE_RECOVERY
};

/* Decide only at the wait boundary. An interrupted recovery probe never
 * becomes a capacity probe and must earn another full wait interval.
 */
static enum probe_kind next_probe(const struct cubo_state *c,
				  const struct cubo_ack_in *in, const struct ack_model *m)
{
	cubo_u32 r = c->min_rtt_us;

	if (!m->sample || m->elapsed < (cubo_u64)c->wait_rounds * r)
		return PROBE_NONE;
	if (in->ca_state < CUBO_CA_CWR)
		return PROBE_CAPACITY;
	if (in->ca_state != CUBO_CA_RECOVERY || !(c->flags & CUBO_WAIT) ||
	    m->severe || m->refill || c->policer || in->rs_losses > 0 ||
	    in->srtt_us > r + r / 2)
		return PROBE_NONE;
	if (in->cwnd >= m->bdp && m->sample >= m->bw)
		return PROBE_NONE;
	return PROBE_RECOVERY;
}

static void finish_skim(struct cubo_state *c, const struct cubo_ack_in *in,
			const struct ack_model *m)
{
	bool interrupted = m->severe || m->blocked;

	if (!interrupted && m->elapsed < c->min_rtt_us)
		return;
	cruise(c, in->now_us, 1);
	if (!interrupted && low_flight_target(c, in, m->bdp))
		arm_measurement(c, in->delivered);
}

static void advance(struct cubo_state *c, const struct cubo_params *p,
		    const struct cubo_ack_in *in, const struct ack_model *m)
{
	cubo_u32 now = in->now_us, r = c->min_rtt_us;
	enum probe_kind kind;
	bool probing = c->flags & PROBING;
	bool recovering = in->ca_state == CUBO_CA_RECOVERY;
	bool congestion = in->ca_state >= CUBO_CA_CWR || in->rs_losses > 0;

	if (congestion)
		c->step = 0;
	if (c->phase == CUBO_PHASE_REF_RTT) {
		refresh_rtt(c, p, in, m);
		return;
	}
	if (congestion && m->severe) {
		c->candidates = 0;
		c->flags &= ~CUBO_MEASURE;
	}
	if (c->phase == CUBO_PHASE_FAST_START) {
		if (in->ca_state != CUBO_CA_CWR)
			return;
		c->phase = CUBO_PHASE_DRAIN;
		c->phase_start_us = now;
		c->flags |= CUBO_RESTRICTED;
		c->target_rate = 0;
		if (in->packets_in_flight > m->bdp)
			return;
	}
	if (!r || !m->bw)
		return;
	if (c->phase == CUBO_PHASE_DRAIN || (c->flags & CUBO_DRAINING)) {
		drain(c, in, m);
		return;
	}
	if (start_calibration(c, p, in, m))
		return;
	if (c->flags & CUBO_RESTRICTED) {
		try_measure(c, in, m);
		return;
	}
	if (c->flags & CUBO_SKIM) {
		finish_skim(c, in, m);
		return;
	}
	if (c->flags & CUBO_FLAG_IDLE_RESTART) {
		c->step = 0;
		cruise(c, now, 1);
		c->flags &= ~CUBO_FLAG_IDLE_RESTART;
		arm_measurement(c, in->delivered);
		return;
	}
	if (probing && c->recovery_probe) {
		if (!recovering || in->rs_losses || m->severe || m->blocked ||
		    m->elapsed >= r || in->srtt_us > r + r / 2 || c->policer)
			cruise(c, now, 4);
		return;
	}

	/* A fresh interruption ends a probe. Persistent RECOVERY keeps its clock. */
	if (m->blocked || (congestion && (!recovering || probing))) {
		/* Below one loss sample per BDP, a marked path can retry every
		 * RTT without completing a loss assessment. Give an interrupted
		 * capacity probe the normal failed-probe wait on shallow paths.
		 */
		bool retry_later = probing && recovering && c->policer &&
			m->bdp < LOSS_SAMPLE_MIN && !m->blocked && !m->severe &&
			!c->queued && in->srtt_us && in->srtt_us <= r + r / 10;

		c->step = 0;
		cruise(c, now, retry_later ? 4 : 1);
		if (!probing)
			try_measure(c, in, m);
		return;
	}
	if (probing) {
		run_probe(c, p, in, m);
		return;
	}
	if (recovering)
		try_measure(c, in, m);
	kind = next_probe(c, in, m);
	if (kind == PROBE_NONE)
		return;
	c->flags &= ~CUBO_WAIT;
	c->flags |= PROBING;
	c->recovery_probe = kind == PROBE_RECOVERY;
	c->phase_start_us = now;
	c->safe_rate = m->bw;
	c->probe_delivered = in->delivered;
}

static cubo_u32 recovery_window(struct cubo_state *c, const struct cubo_params *p,
				const struct cubo_ack_in *in, const struct ack_model *m,
				cubo_u32 target, cubo_u32 cwnd)
{
	if (c->recovery_probe && !m->severe)
		cwnd = cubo_max(cwnd, cubo_min(target, scale(m->bdp, 333)));
	if (in->ca_state == CUBO_CA_CWR)
		cwnd = cubo_min(cwnd, cubo_core_ssthresh(c, p, in->cwnd, in->mss,
						       in->srtt_us, in->ca_state));
	if (m->refill)
		cwnd = cubo_max(cwnd, cubo_min(target, scale(m->bdp, 384)));
	if (cubo_is_short_rtt(c) && m->bw)
		cwnd = cubo_min(cwnd, scale(m->bdp, 384));
	return cwnd;
}

static cubo_u32 window(struct cubo_state *c, const struct cubo_params *p,
		       const struct cubo_ack_in *in, const struct ack_model *m)
{
	cubo_u32 target = scale(m->bdp, cubo_core_cwnd_gain_q8(c, p));
	cubo_u32 cwnd = in->cwnd, grown;

	if (c->phase == CUBO_PHASE_REF_RTT)
		return CUBO_MIN_CWND;
	if (c->flags & CUBO_RESTORE) {
		cwnd = cubo_min(cubo_max(c->saved_cwnd, m->bdp), target);
		c->flags &= ~CUBO_RESTORE;
	} else if (in->ca_state >= CUBO_CA_CWR) {
		cubo_u32 flight = cubo_min((cubo_u64)in->packets_in_flight + in->acked_sacked, U32_MAX);

		cwnd = cubo_max(flight, cubo_min(cwnd, in->ssthresh));
	}
	if (in->ca_state >= CUBO_CA_CWR)
		return recovery_window(c, p, in, m, target, cwnd);
	c->flags &= ~CUBO_FLAG_EPISODE_CUT;
	grown = cubo_min((cubo_u64)cwnd + in->acked_sacked, U32_MAX);
	if (c->phase == CUBO_PHASE_FAST_START)
		return !m->bw || !c->fast_base_bw ? grown : cubo_max(cwnd, cubo_min(grown, target));
	return m->bw ? cubo_min(grown, cubo_max(target, CUBO_MIN_CWND + 4U)) : cwnd;
}

static cubo_u64 pacing(struct cubo_state *c, const struct cubo_params *p,
		       const struct cubo_ack_in *in, const struct ack_model *m, cubo_u32 cwnd)
{
	cubo_u32 gain = cubo_core_pacing_gain_q8(c, p, in->srtt_us);
	cubo_u32 bw = m->bw, bdp = m->bdp, refill = m->refill;
	bool recovery = in->ca_state >= CUBO_CA_CWR;
	cubo_u64 pace;
	cubo_u32 base = (c->flags & PROBING) ? c->safe_rate : bw;

	if ((c->flags & CUBO_RESTRICTED) && !c->target_rate)
		c->target_rate = cubo_max(1U, (cubo_u32)cubo_div_u64_u32(9ULL * bw, 10));
	if (c->flags & CUBO_RESTRICTED)
		base = cubo_min(base, c->target_rate);
	if (refill) {
		base = bw;
		gain = c->phase == CUBO_PHASE_FAST_START ?
			cubo_min(p->startup_gain, refill) : refill;
	} else if (recovery && !c->recovery_probe) {
		gain = cubo_min(gain, CUBO_GAIN_UNIT);
	}
	/* Keep the rate cap independent of the per-ACK drain gain. */
	if (!(c->flags & CUBO_RESTRICTED))
		c->target_rate = scale(base, gain);
	if (c->phase == CUBO_PHASE_ACTIVE_PROBE &&
	    (c->flags & CUBO_RESTRICTED) && base < bw)
		c->rate_capped = 2U;
	pace = cubo_bw_to_rate_bps(base, gain, in->max_pacing_rate);
	if ((c->flags & PROBING) && !c->policer && !c->recovery_probe &&
	    bdp < CUBO_MIN_CWND + 4U && c->min_rtt_us) {
		cubo_u64 min_pace = cubo_cwnd_to_rate_bps(
			cubo_max(cwnd, CUBO_MIN_CWND + 2U), in->mss,
			c->min_rtt_us, gain, in->max_pacing_rate);
		pace = cubo_max(pace, min_pace);
	}
	if (c->phase == CUBO_PHASE_FAST_START && !recovery && !c->startup_guard)
		pace = cubo_max(pace, in->current_pacing_rate);
	return pace;
}

void cubo_core_on_ack(struct cubo_state *c, const struct cubo_params *p,
		      const struct cubo_ack_in *in, struct cubo_ack_out *out)
{
	struct ack_model m;
	cubo_u32 cwnd, bw, bdp;
	cubo_u64 pace;

	observe_rtt(c, in, cubo_now_ms(in->now_us));
	c->flags &= ~CUBO_FLAG_ROUND_START;
	if (in->acked_sacked && (cubo_s32)(in->prior_delivered - c->next_rtt_delivered) >= 0) {
		if (c->round_bw_hi && !(c->flags & CUBO_LIMITED) &&
		    c->phase != CUBO_PHASE_REF_RTT)
			finish_delivery(c, in);
		c->flags &= ~CUBO_LIMITED;
		clear_round(c);
		c->flags |= CUBO_FLAG_ROUND_START;
		c->next_rtt_delivered = in->delivered;
	}
	m.sample = measure(c, in);
	m.bw = bw = cubo_minmax_get(&c->max_bw);
	m.bdp = bdp = cubo_core_bdp_pkts(c, in->mss);
	m.elapsed = (cubo_u32)in->now_us - c->phase_start_us;
	m.blocked = in->is_app_limited || in->is_rwnd_limited;
	m.severe = severe_congestion(c, in);
	m.refill = in->ca_state == CUBO_CA_RECOVERY ? refill_gain(c, in, bw, bdp) : 0;
	advance(c, p, in, &m);
	if (c->phase == CUBO_PHASE_REF_RTT || c->recovery_probe)
		m.refill = 0;
	cwnd = window(c, p, in, &m);
	pace = bw ? pacing(c, p, in, &m, cwnd) : in->current_pacing_rate;
	if (in->max_pacing_rate)
		pace = cubo_min(pace, in->max_pacing_rate);
	out->pacing_rate = cubo_max(pace, 1ULL);
	/* Limit speculative flight until new delivery confirms additional capacity. */
	if ((c->flags & PROBING) && c->min_rtt_us > 50000U)
		cwnd = cubo_min((cubo_u64)cwnd, (cubo_u64)bdp +
				cubo_max(64U, cubo_rate_to_pkts(bw, 24000, in->mss)));
	if (c->policer && cubo_is_short_rtt(c))
		cwnd = cubo_min(cwnd, scale(bdp, 384));
	out->cwnd = cubo_max(cwnd, CUBO_MIN_CWND);
	if (in->cwnd_clamp)
		out->cwnd = cubo_min(out->cwnd, in->cwnd_clamp);
	if (c->phase == CUBO_PHASE_ACTIVE_PROBE && bw && out->cwnd < bdp)
		c->rate_capped = 2U;
	c->ca_state_prev = in->ca_state;
}

cubo_u32 cubo_core_ssthresh(struct cubo_state *c, const struct cubo_params *p,
			    cubo_u32 cwnd, cubo_u32 mss, cubo_u32 srtt, cubo_u8 state)
{
	cubo_u32 cut;

	(void)p;
	if (state == CUBO_CA_CWR || (c->min_rtt_us && srtt > c->min_rtt_us + c->min_rtt_us / 6)) {
		if (!(c->flags & CUBO_FLAG_EPISODE_CUT) ||
		    (!c->shrink_bw && cwnd > c->saved_cwnd)) {
			c->saved_cwnd = cwnd;
			c->flags |= CUBO_FLAG_EPISODE_CUT;
		}
		cut = (cubo_u32)cubo_div_u64_u32(9ULL * c->saved_cwnd, 10);
		if (state != CUBO_CA_CWR && !c->shrink_bw && cubo_minmax_get(&c->max_bw)) {
			cubo_u32 floor_rtt = srtt > c->min_rtt_us ?
				cubo_min(srtt, c->min_rtt_us + (c->min_rtt_us >> 1)) : c->min_rtt_us;
			cubo_u32 floor = cubo_rate_to_pkts(cubo_minmax_get(&c->max_bw),
							   floor_rtt, mss);

			cut = cubo_max(cut, cubo_min(cwnd, floor));
		}
		return cubo_max(CUBO_MIN_CWND, cut);
	}
	if (!c->shrink_bw && (!(c->flags & CUBO_FLAG_EPISODE_CUT) || cwnd > c->saved_cwnd))
		c->saved_cwnd = cwnd;
	return cubo_max(CUBO_MIN_CWND, cwnd);
}

void cubo_core_on_state_change(struct cubo_state *c, cubo_u8 state, cubo_u32 cwnd)
{
	if (state >= CUBO_CA_CWR && c->ca_state_prev < CUBO_CA_CWR)
		c->saved_cwnd = cwnd;
	if (state == CUBO_CA_LOSS)
		c->flags |= CUBO_RESTORE;
	if (state < CUBO_CA_CWR)
		c->flags &= ~CUBO_FLAG_EPISODE_CUT;
	c->ca_state_prev = state;
}

void cubo_core_on_tx_start(struct cubo_state *c, const struct cubo_params *p,
			   cubo_u8 limited, cubo_u32 mss, cubo_u64 cap,
			   cubo_u64 old, cubo_u64 *pace)
{
	cubo_u32 bw = cubo_minmax_get(&c->max_bw);

	(void)p;
	(void)mss;
	*pace = old;
	if (limited && c->phase == CUBO_PHASE_ACTIVE_PROBE && bw) {
		c->flags |= CUBO_FLAG_IDLE_RESTART;
		*pace = cubo_bw_to_rate_bps(bw, 256, cap);
	}
}

cubo_u32 cubo_core_undo_cwnd(struct cubo_state *c, cubo_u32 cwnd, cubo_u32 prior)
{
	c->flags &= ~CUBO_FLAG_EPISODE_CUT;
	return cubo_max(cwnd, cubo_max(prior, c->saved_cwnd));
}
