/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * cubo_core.c - Core fixed-point engine for the cubo congestion control
 *
 * Original cubo control law:
 *   1. FAST_START:
 *      Rapidly opens the pipe (2.89x gain) until delivery rate stops scaling
 *      or queue-backed congestion appears, tolerating non-queued random loss.
 *   2. ACTIVE_PROBE:
 *      - Continuous upward probing whenever data is actively flowing and
 *        standing delay is healthy (accelerating automatically if newly
 *        probed rate translates directly into higher delivered bandwidth
 *        with flat RTT).
 *      - Smart steady-pressure hold: when RTT rises significantly above
 *        min_rtt while delivered bandwidth stays flat, pauses upward probing
 *        to prevent deep-buffer bloat without sacrificing link utilization.
 *      - Differentiated loss response:
 *        * Sudden loss with flat delay (random wireless/WAN drop or policer):
 *          tests a 1-2% reduction and temporarily ignores persistent flat loss.
 *        * Sudden loss with elevated delay (true queue congestion):
 *          gently backs off by 14% (cong_loss_pct) instead of a 30% cut.
 *   3. REF_RTT:
 *      Lightweight periodic min_rtt baseline refresh triggered only when
 *      standing queue has kept RTT elevated past expiration.
 */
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

/*
 * Check whether queuing delay is flat / negligible compared to min_rtt.
 * Scales the sub-10ms jitter guard proportionally to min_rtt (with a 350us
 * micro-burst floor) so 0.7-1.0ms datacenter/VPS paths detect 0.6ms+ standing
 * queues promptly instead of mistaking queue overflow for zero-queue policer loss.
 */
static cubo_u32 cubo_low_queue_thresh_us(const struct cubo_state *c)
{
	cubo_u32 floor_us = c->min_rtt_us < 2000U ?
		cubo_max(c->min_rtt_us >> 1, 350U) : CUBO_LOW_QUEUE_FLOOR_US;
	cubo_u32 margin = cubo_max(c->min_rtt_us >> 2, floor_us);

	return c->min_rtt_us + margin;
}

static bool cubo_is_delay_flat(const struct cubo_state *c, cubo_u32 srtt_us)
{
	cubo_u32 thresh_us;

	if (!(c->flags & CUBO_FLAG_HAS_RTT) || c->min_rtt_us == 0 || srtt_us == 0)
		return true;

	thresh_us = cubo_low_queue_thresh_us(c);
	if (srtt_us <= thresh_us)
		return true;

	/*
	 * After a brief burst drains, EWMA srtt lags behind actual wire RTT;
	 * trust instantaneous RTT if it is already back below threshold and
	 * srtt is actively decaying.
	 */
	if (c->phase == CUBO_PHASE_ACTIVE_PROBE &&
	    c->last_rtt_us > 0 && c->last_rtt_us <= thresh_us &&
	    c->prev_srtt_us > 0 && srtt_us <= c->prev_srtt_us)
		return true;

	return false;
}

static bool cubo_is_ack_queued(const struct cubo_state *c,
			       const struct cubo_ack_in *in)
{
	if (!cubo_is_delay_flat(c, in->srtt_us))
		return true;
	if ((c->flags & CUBO_FLAG_HAS_RTT) && c->min_rtt_us > 0 &&
	    in->rs_rtt_us > 0 &&
	    (cubo_u32)in->rs_rtt_us > cubo_low_queue_thresh_us(c))
		return true;
	return false;
}

/*
 * Smart steady-pressure hold threshold:
 * True when RTT has risen well above min_rtt so further aggressive probing on
 * a self-saturated deep buffer would only create bufferbloat.
 */
static bool cubo_is_delay_elevated(const struct cubo_state *c,
				   const struct cubo_params *params,
				   cubo_u32 srtt_us)
{
	cubo_u64 pct_thresh;
	cubo_u32 floor_thresh;

	if (params->hold_delay_pct == 0 || !(c->flags & CUBO_FLAG_HAS_RTT) ||
	    c->min_rtt_us == 0 || srtt_us <= c->min_rtt_us)
		return false;

	pct_thresh = cubo_div_u64_u32((cubo_u64)c->min_rtt_us *
				      (cubo_u64)params->hold_delay_pct, 100U);
	floor_thresh = c->min_rtt_us +
		(c->min_rtt_us < 2000U ?
		 cubo_max(600U, c->min_rtt_us >> 1) :
		 cubo_max(2000U, c->min_rtt_us >> 1));

	return (cubo_u64)srtt_us > cubo_max(pct_thresh, (cubo_u64)floor_thresh);
}

cubo_u32 cubo_core_pacing_gain_q8(const struct cubo_state *c,
				  const struct cubo_params *params,
				  cubo_u32 srtt_us)
{
	cubo_u32 max_bw = cubo_minmax_get(&c->max_bw);

	switch (c->phase) {
	case CUBO_PHASE_FAST_START:
		return params->startup_gain;
	case CUBO_PHASE_REF_RTT:
		return CUBO_REF_RTT_GAIN;
	case CUBO_PHASE_ACTIVE_PROBE:
	default:
		if (max_bw > 0 && c->target_rate > 0) {
			cubo_u64 g = cubo_div_u64_u32(
				((cubo_u64)c->target_rate) << CUBO_GAIN_SHIFT,
				max_bw);
			return (cubo_u32)cubo_clamp(g, 128ULL, 1024ULL);
		}
		if (cubo_is_delay_elevated(c, params, srtt_us))
			return CUBO_HOLD_GAIN;
		return params->probe_gain;
	}
}

cubo_u32 cubo_core_cwnd_gain_q8(const struct cubo_state *c,
				const struct cubo_params *params)
{
	switch (c->phase) {
	case CUBO_PHASE_FAST_START:
		return params->startup_gain;
	case CUBO_PHASE_REF_RTT:
		return CUBO_GAIN_UNIT / 2U;
	case CUBO_PHASE_ACTIVE_PROBE:
	default:
		return CUBO_GAIN_UNIT + 32U; /* ~1.125x headroom */
	}
}

enum cubo_flat_loss_state {
	CUBO_FLAT_LOSS_IDLE,
	CUBO_FLAT_LOSS_SKIP_PARTIAL,
	CUBO_FLAT_LOSS_MEASURE,
	CUBO_FLAT_LOSS_COOLDOWN,
	CUBO_FLAT_LOSS_PLATEAU,
	CUBO_FLAT_LOSS_REPROBE,
	CUBO_FLAT_LOSS_SHORT_HOLD,
};

#define CUBO_PROBE_STEP_SHIFT 12U
#define CUBO_PROBE_STEP_MASK (3U << CUBO_PROBE_STEP_SHIFT)

static void cubo_set_probe_step(struct cubo_state *c, cubo_u32 step)
{
	c->flags = (c->flags & ~CUBO_PROBE_STEP_MASK) |
		   ((step & 3U) << CUBO_PROBE_STEP_SHIFT);
}

static void cubo_cancel_probe(struct cubo_state *c)
{
	if (c->flags & CUBO_FLAG_PROBE_ACTIVE) {
		c->target_rate = c->safe_rate;
		c->flags &= ~(cubo_u16)(CUBO_FLAG_PROBE_ACTIVE |
					CUBO_FLAG_HOLD_PROBE |
					CUBO_FLAG_PROBE_WAIT);
		if (c->phase == CUBO_PHASE_ACTIVE_PROBE &&
		    c->flat_loss_state == CUBO_FLAT_LOSS_IDLE)
			c->probe_done_ms = 0U;
		cubo_set_probe_step(c, 0U);
	}
}

#define CUBO_FLAT_LOSS_COOLDOWN_MS 1000U
#define CUBO_PLATEAU_HOLD_MS 1000U
#define CUBO_SHORT_RTT_US 2000U
#define CUBO_SHORT_RTT_LOSS_CAP_PCT 103U

static inline cubo_u32 cubo_deadline_ms(cubo_u32 now_ms, cubo_u32 delta_ms)
{
	cubo_u32 deadline = now_ms + delta_ms;

	return deadline ? deadline : 1U;
}

static void cubo_clear_flat_loss_trial(struct cubo_state *c)
{
	if (c->flat_loss_state != CUBO_FLAT_LOSS_IDLE &&
	    c->phase != CUBO_PHASE_REF_RTT &&
	    !(c->flags & CUBO_FLAG_PROBE_ACTIVE)) {
		c->probe_done_ms = 0U;
		c->flags &= ~(cubo_u16)CUBO_FLAG_PROBE_WAIT;
	}
	c->flat_loss_state = CUBO_FLAT_LOSS_IDLE;
	c->plateau_rounds = 0U;
	c->plateau_backoff = 0U;
	c->short_loss_backoff = 0U;
	c->short_loss_clean = 0U;
	c->flags &= ~(cubo_u16)CUBO_FLAG_RECOVERING_DIP;
}

static cubo_u32 cubo_round_loss_bp(const struct cubo_state *c)
{
	cubo_u32 total = (cubo_u32)c->round_delivered + c->round_losses;

	return total > 0U ? (cubo_u32)c->round_losses * 10000U / total : 0U;
}

static void cubo_finish_flat_loss_round(struct cubo_state *c,
				      const struct cubo_ack_in *in)
{
	cubo_u32 loss_bp;

	if (in->ca_state == CUBO_CA_CWR)
		return;

	if (c->flat_loss_state == CUBO_FLAT_LOSS_SKIP_PARTIAL) {
		c->flat_loss_baseline = cubo_max(c->flat_loss_baseline,
						cubo_round_loss_bp(c));
		c->flat_loss_state = CUBO_FLAT_LOSS_MEASURE;
		return;
	}
	if (c->flat_loss_state != CUBO_FLAT_LOSS_MEASURE ||
	    c->round_delivered == 0U || in->is_app_limited)
		return;

	loss_bp = cubo_round_loss_bp(c);
	cubo_clear_flat_loss_trial(c);
	if (loss_bp == 0U) {
		/*
		 * If baseline loss was significant (>= 1.5%) and a 1-2% dip
		 * completely eliminated loss, we were hugging a sharp policer/buffer
		 * cliff: keep the clean post-dip rate instead of oscillating back
		 * into guaranteed packet drops. Rebound only on light/isolated drops.
		 */
		if (c->flat_loss_baseline < 150U)
			c->target_rate = c->pre_dip_rate;
	} else if (loss_bp * 4U > c->flat_loss_baseline * 3U) {
		/* No 25% relative improvement. Resume the pre-trial rate. */
		c->target_rate = c->pre_dip_rate;
		c->flat_loss_state = CUBO_FLAT_LOSS_COOLDOWN;
		c->flat_loss_until_ms = cubo_deadline_ms(
			cubo_now_ms(in->now_us), CUBO_FLAT_LOSS_COOLDOWN_MS);
	}
}

static cubo_u32 cubo_plateau_pacing_rate(const struct cubo_state *c,
					 cubo_u32 pct)
{
	return (cubo_u32)cubo_min((cubo_u64)U32_MAX,
		cubo_div_u64_u32((cubo_u64)c->plateau_rate * pct, 100U));
}

static void cubo_hold_plateau(struct cubo_state *c, cubo_u32 now_ms)
{
	c->target_rate = cubo_plateau_pacing_rate(c, 101U);
	c->flat_loss_state = CUBO_FLAT_LOSS_PLATEAU;
	c->flat_loss_until_ms = cubo_deadline_ms(
		now_ms, CUBO_PLATEAU_HOLD_MS << c->plateau_backoff);
}

static bool cubo_is_short_rtt(const struct cubo_state *c)
{
	return c->min_rtt_us > 0U && c->min_rtt_us <= CUBO_SHORT_RTT_US;
}

static void cubo_recheck_plateau(struct cubo_state *c,
				 const struct cubo_ack_in *in)
{
	cubo_u32 rate = c->round_bw_hi;
	cubo_u32 now_ms = cubo_now_ms(in->now_us);
	bool expired = (cubo_s32)(now_ms - c->flat_loss_until_ms) >= 0;

	if (in->ca_state == CUBO_CA_CWR || in->rs_rtt_us <= 0)
		return;
	if (!in->is_app_limited && rate > 0U &&
	    (cubo_u64)rate * 100U < (cubo_u64)c->plateau_rate * 97U) {
		c->target_rate = cubo_plateau_pacing_rate(c, 101U);
		cubo_clear_flat_loss_trial(c);
		return;
	}

	/* Evaluate the completed round even after the re-probe timer expires.
	 * Persistent random loss can prevent any loss-free round on a WAN.
	 */
	if (!in->is_app_limited && !in->is_rwnd_limited &&
	    ((c->round_losses == 0U &&
	      (cubo_u64)rate * 200U >= (cubo_u64)c->plateau_rate * 201U) ||
	     (!cubo_is_short_rtt(c) && !cubo_is_ack_queued(c, in) &&
	      (cubo_u64)rate * 100U >= (cubo_u64)c->plateau_rate * 103U))) {
		c->target_rate = rate;
		cubo_clear_flat_loss_trial(c);
		c->flags &= ~(cubo_u16)CUBO_FLAG_HAS_FLAT_LOSS;
		cubo_set_probe_step(c, 0U);
		return;
	}

	if (c->flat_loss_state == CUBO_FLAT_LOSS_REPROBE) {
		if (expired || c->round_losses > 0U || in->is_app_limited) {
			if (!in->is_app_limited && c->plateau_backoff < 3U)
				c->plateau_backoff++;
			cubo_hold_plateau(c, now_ms);
		}
	} else if (expired && !in->is_app_limited && !in->is_rwnd_limited &&
		   in->ca_state != CUBO_CA_LOSS && !cubo_is_ack_queued(c, in)) {
		c->target_rate = cubo_plateau_pacing_rate(c, cubo_is_short_rtt(c) ? 103U : 108U);
		c->flat_loss_state = CUBO_FLAT_LOSS_REPROBE;
		c->flat_loss_until_ms = cubo_deadline_ms(
			now_ms, 2U * cubo_max(in->srtt_us / 1000U, 1U));
	}
}

static void cubo_start_short_loss_hold(struct cubo_state *c,
				       const struct cubo_ack_in *in, cubo_u32 bw)
{
	cubo_u32 rtt_ms = cubo_max(c->min_rtt_us / 1000U, 1U);
	cubo_u32 hold_ms = cubo_max((2U * rtt_ms) << c->short_loss_backoff,
				    20U << c->short_loss_backoff);
	cubo_u32 anchor = (c->round_bw_hi > 0U && c->round_bw_hi < bw) ?
		cubo_max(c->round_bw_hi, (bw * 97U) / 100U) : bw;

	cubo_cancel_probe(c);
	c->target_rate = c->target_rate > 0U ? cubo_min(c->target_rate, anchor) : anchor;
	c->flat_loss_state = CUBO_FLAT_LOSS_SHORT_HOLD;
	c->plateau_rounds = 0U;
	c->short_loss_clean = 0U;
	c->clean_rounds = 0U;
	c->flags &= ~(cubo_u16)CUBO_FLAG_RECOVERING_DIP;
	c->flat_loss_until_ms = cubo_deadline_ms(cubo_now_ms(in->now_us), hold_ms);
	if (c->short_loss_backoff < 3U)
		c->short_loss_backoff++;
	cubo_set_probe_step(c, 0U);
}

static void cubo_finish_short_loss_round(struct cubo_state *c,
					const struct cubo_ack_in *in)
{
	/* Let the rate follow a shrinking pipe even during the hold. */
	if (c->round_losses > 0U && c->round_bw_hi > 0U)
		c->target_rate = cubo_min(c->target_rate,
					cubo_minmax_get(&c->max_bw));

	/* Skip the partial round that triggered the hold. */
	if (c->short_loss_clean == 0U || c->round_losses > 0U ||
	    c->round_delivered == 0U || in->is_app_limited) {
		c->short_loss_clean = 1U;
		return;
	}
	if (c->short_loss_clean < 3U)
		c->short_loss_clean++;
	if (c->short_loss_clean == 3U && in->ca_state < CUBO_CA_CWR &&
	    (cubo_s32)(cubo_now_ms(in->now_us) - c->flat_loss_until_ms) >= 0) {
		c->flat_loss_state = CUBO_FLAT_LOSS_IDLE;
		if (c->phase != CUBO_PHASE_REF_RTT) {
			c->probe_done_ms = 0U;
			c->flags &= ~(cubo_u16)CUBO_FLAG_PROBE_WAIT;
		}
		c->flags &= ~(cubo_u16)CUBO_FLAG_HAS_FLAT_LOSS;
	}
}

static void cubo_check_delivery_plateau(struct cubo_state *c,
				       const struct cubo_params *params,
				       const struct cubo_ack_in *in)
{
	cubo_u32 rounds = params->plateau_rounds == 0U ?
		CUBO_DEFAULT_PLATEAU_ROUNDS :
		cubo_clamp(params->plateau_rounds, 2U, CUBO_MAX_PLATEAU_ROUNDS);
	cubo_u32 rate = c->round_bw_hi;
	cubo_u64 pacing = in->current_pacing_rate >> CUBO_BW_SHIFT;

	if (c->flat_loss_state == CUBO_FLAT_LOSS_SHORT_HOLD) {
		cubo_finish_short_loss_round(c, in);
		return;
	}
	if (c->flat_loss_state >= CUBO_FLAT_LOSS_PLATEAU) {
		cubo_recheck_plateau(c, in);
		return;
	}

	/*
	 * Only count rounds where an upward probe sent materially more traffic
	 * than the pipe delivered, with loss and no evidence of queue growth.
	 * Allow evaluation during RECOVERING_DIP (SKIP_PARTIAL / MEASURE) so
	 * consecutive flat-loss rounds can accumulate and lock onto a policer
	 * plateau instead of resetting plateau_rounds on every loss trial.
	 */
	if ((c->flags & (CUBO_FLAG_PROBE_ACTIVE | CUBO_FLAG_CONTESTING)) ||
	    c->stall_rounds > 0U || in->is_app_limited ||
	    in->ca_state == CUBO_CA_CWR || in->ca_state == CUBO_CA_LOSS ||
	    in->rs_rtt_us <= 0 || cubo_is_ack_queued(c, in) ||
	    c->round_losses == 0U || rate == 0U ||
	    pacing < cubo_div_u64_u32((cubo_u64)rate * 103U, 100U)) {
		c->plateau_rounds = 0U;
		return;
	}

	if (c->plateau_rounds == 0U ||
	    (cubo_u64)rate * 100U < (cubo_u64)c->plateau_rate * 99U ||
	    (cubo_u64)rate * 100U > (cubo_u64)c->plateau_rate * 101U) {
		c->plateau_rate = rate;
		c->plateau_pacing_rate = (cubo_u32)cubo_min(pacing, (cubo_u64)U32_MAX);
		c->plateau_rounds = 1U;
		return;
	}
	if (c->plateau_rounds < rounds)
		c->plateau_rounds++;
	if (c->plateau_rounds < rounds ||
	    (pacing * 100U < (cubo_u64)c->plateau_pacing_rate * 103U &&
	     !(cubo_is_short_rtt(c) &&
	       pacing >= cubo_div_u64_u32((cubo_u64)rate *
					  CUBO_SHORT_RTT_LOSS_CAP_PCT, 100U))))
		return;

	rate = cubo_max(rate, c->plateau_rate);
	cubo_clear_flat_loss_trial(c);
	c->plateau_rate = rate;
	cubo_hold_plateau(c, cubo_now_ms(in->now_us));
}

static void cubo_enter_active_probe(struct cubo_state *c, cubo_u32 init_rate)
{
	cubo_u32 bw = cubo_minmax_get(&c->max_bw);

	cubo_cancel_probe(c);
	cubo_clear_flat_loss_trial(c);
	c->phase = CUBO_PHASE_ACTIVE_PROBE;
	c->target_rate = init_rate > 0 ? init_rate : bw;
	c->probe_done_ms = 0U;
	c->flags &= ~(cubo_u16)CUBO_FLAG_PROBE_WAIT;
	c->last_rtt_us = 0U;
	c->prev_srtt_us = 0U;
	c->round_bw_hi = 0U;
	c->clean_rounds = 0U;
	c->stall_rounds = 0U;
	c->probe_rounds = 0U;
	c->cruise_lock = 0U;
	c->skim_active = 0U;
	c->skim_rounds = 0U;
	c->route_shift_rounds = 0U;
	c->flags &= ~(cubo_u16)CUBO_FLAG_CONTESTING;
}

static cubo_u32 cubo_reset_contracted_bw(struct cubo_state *c,
					 cubo_u32 new_bw_64,
					 cubo_u32 mss)
{
	cubo_u32 cur_bw = cubo_minmax_reset(&c->max_bw, c->round_cnt, new_bw_64);
	cubo_u32 new_bdp;

	cubo_cancel_probe(c);
	cubo_set_probe_step(c, 0U);
	c->target_rate = cur_bw;
	cubo_clear_flat_loss_trial(c);
	c->clean_rounds = 0U;
	c->stall_rounds = 0U;
	c->probe_rounds = 0U;
	c->cruise_lock = 0U;
	c->skim_active = 0U;
	c->skim_rounds = 0U;
	c->flags &= ~(cubo_u16)(CUBO_FLAG_HAS_FLAT_LOSS | CUBO_FLAG_CONTESTING);

	/* Cap saved_cwnd so undo_cwnd cannot resurrect a pre-collapse giant window */
	new_bdp = cubo_core_bdp_pkts(c, mss);
	if (c->saved_cwnd > new_bdp + cubo_max(new_bdp >> 2, 4U))
		c->saved_cwnd = cubo_max(CUBO_MIN_CWND,
					 new_bdp + cubo_max(new_bdp >> 2, 4U));
	return cur_bw;
}

static void cubo_update_ack_aggregation(struct cubo_state *c,
					const struct cubo_ack_in *in)
{
	cubo_u32 bw = cubo_minmax_get(&c->max_bw);
	cubo_u32 bdp;
	cubo_u32 expected;

	if (bw == 0 || in->acked_sacked <= 1U || in->rs_interval_us <= 0 ||
	    in->is_app_limited || in->is_rwnd_limited || cubo_is_short_rtt(c)) {
		if (c->extra_acked_pkts > 0U &&
		    (cubo_is_short_rtt(c) || (c->flags & CUBO_FLAG_ROUND_START)))
			c->extra_acked_pkts = cubo_is_short_rtt(c) ? 0U :
				((c->extra_acked_pkts * 3U) >> 2);
		return;
	}

	bdp = cubo_core_bdp_pkts(c, in->mss);
	expected = cubo_max(bdp / 8U, 2U);
	if (in->acked_sacked > expected) {
		cubo_u32 burst = cubo_min(in->acked_sacked - expected,
					  cubo_min(bdp >> 1, (cubo_u32)U16_MAX));

		if (burst > c->extra_acked_pkts)
			c->extra_acked_pkts = (cubo_u16)burst;
		else
			c->extra_acked_pkts = (cubo_u16)(((cubo_u32)c->extra_acked_pkts * 7U + burst) >> 3);
	} else if (c->flags & CUBO_FLAG_ROUND_START) {
		c->extra_acked_pkts = (cubo_u16)(((cubo_u32)c->extra_acked_pkts * 3U) >> 2);
	}
}

static bool cubo_on_active_probe_round(struct cubo_state *c,
				       const struct cubo_params *params,
				       const struct cubo_ack_in *in,
				       cubo_u32 mss, cubo_u32 *cur_bw)
{
	bool had_heavy_loss = c->round_losses >= 2U &&
		((cubo_u32)c->round_losses * 100U >=
		 (cubo_u32)cubo_max(c->round_delivered, (cubo_u16)1U) * 3U);

	if (c->probe_rounds < 3U)
		c->probe_rounds++;

	cubo_check_delivery_plateau(c, params, in);
	if (c->flat_loss_state == CUBO_FLAT_LOSS_SKIP_PARTIAL ||
	    c->flat_loss_state == CUBO_FLAT_LOSS_MEASURE)
		cubo_finish_flat_loss_round(c, in);

	if (c->flat_loss_state < CUBO_FLAT_LOSS_COOLDOWN) {
		if (!had_heavy_loss) {
			if (c->clean_rounds < 15U)
				c->clean_rounds++;
			if (c->clean_rounds >= 8U &&
			    !cubo_is_delay_elevated(c, params, in->srtt_us) &&
			    cubo_is_delay_flat(c, in->srtt_us))
				c->flags &= ~(cubo_u16)CUBO_FLAG_CONTESTING;
		} else {
			c->clean_rounds = 0U;
		}

		if (c->round_losses > 0U && cubo_is_delay_flat(c, in->srtt_us))
			c->flags |= CUBO_FLAG_HAS_FLAT_LOSS;
		else if (c->round_losses == 0U && c->clean_rounds >= 2U)
			c->flags &= ~(cubo_u16)CUBO_FLAG_HAS_FLAT_LOSS;
	}

	/*
	 * Detect sustained non-app-limited bottleneck shrink
	 * (e.g., 100 Mbps -> 20 Mbps on a deep buffer without loss).
	 * On sub-2ms paths without loss, transient 5-20ms endpoint/VM scheduling
	 * pauses span dozens of packet-timed rounds with zero drops; require
	 * actual packet loss on short-RTT paths before wiping max_bw.
	 */
	if (in->is_rwnd_limited) {
		c->stall_rounds = 0U;
		return false;
	}
	if (in->is_app_limited || c->round_bw_hi == 0U || *cur_bw == 0U ||
	    (c->flags & CUBO_FLAG_CONTESTING))
		return false;

	{
		cubo_u32 bdp34 = (cubo_core_bdp_pkts(c, mss) * 3U) >> 2;
		bool pipe_loaded = in->cwnd >= bdp34 &&
			(c->round_delivered >= cubo_max(bdp34 >> 1, 4U) ||
			 in->packets_in_flight >= cubo_max(bdp34 >> 1, 4U) ||
			 c->round_losses > 0U) &&
			(!cubo_is_short_rtt(c) || c->round_losses > 0U);

		if (!pipe_loaded || c->round_bw_hi >= ((*cur_bw * 3U) >> 2)) {
			c->stall_rounds = 0U;
			return false;
		}

		if (c->stall_rounds < 3U)
			c->stall_rounds++;
		if (c->stall_rounds >= 3U ||
		    (c->stall_rounds >= 2U && cubo_is_ack_queued(c, in))) {
			*cur_bw = cubo_reset_contracted_bw(c, c->round_bw_hi, mss);
			return true;
		}
	}

	return false;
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

/*
 * Update packet-timed rounds, delivery rate samples, and sudden bottleneck
 * contraction detection. Returns true if bottleneck capacity shrank sharply.
 */
static bool cubo_update_measurements(struct cubo_state *c,
				     const struct cubo_params *params,
				     const struct cubo_ack_in *in)
{
	cubo_u32 mss = cubo_safe_mss(in->mss);
	cubo_u32 cur_bw = cubo_minmax_get(&c->max_bw);
	cubo_u32 bw_sample;
	bool bw_contracted = false;

	c->flags &= ~(cubo_u16)CUBO_FLAG_ROUND_START;

	/* Packet-timed RTT round boundary */
	if ((cubo_s32)(in->prior_delivered - c->next_rtt_delivered) >= 0) {
		c->next_rtt_delivered = in->delivered;
		c->round_cnt++;
		c->flags |= CUBO_FLAG_ROUND_START;

		if (c->phase == CUBO_PHASE_ACTIVE_PROBE)
			bw_contracted = cubo_on_active_probe_round(
				c, params, in, mss, &cur_bw);

		if (c->phase != CUBO_PHASE_FAST_START) {
			c->round_bw_hi = 0U;
			c->round_delivered = 0U;
			c->round_losses = 0U;
		}
	}

	/* Delivery-rate samples may include packets counted by earlier ACKs. */
	if (in->acked_sacked > 0U) {
		cubo_u32 d = (cubo_u32)c->round_delivered +
			cubo_min(in->acked_sacked, (cubo_u32)U16_MAX);
		c->round_delivered = (cubo_u16)cubo_min(d, (cubo_u32)U16_MAX);
	}
	if (in->rs_losses > 0) {
		cubo_u32 l = (cubo_u32)c->round_losses + (cubo_u32)in->rs_losses;
		c->round_losses = (cubo_u16)cubo_min(l, (cubo_u32)U16_MAX);
	}

	cubo_update_ack_aggregation(c, in);

	if (in->rs_delivered == 0 || in->rs_interval_us <= 0)
		return bw_contracted;

	bw_sample = cubo_sample_bw_64(c, in, mss, cur_bw);
	if (!in->is_app_limited && bw_sample > c->round_bw_hi)
		c->round_bw_hi = bw_sample;

	/*
	 * Immediate contraction reset ONLY on genuine sudden link collapse
	 * (e.g., 100M -> 20M shallow buffer where >= 1/2 of sent flight drops
	 * at once and delivery plunges < 50% of max_bw), guarded by probe_rounds
	 * so it can never cascade across consecutive rounds when sharing a queue.
	 */
	if (c->phase >= CUBO_PHASE_ACTIVE_PROBE &&
	    c->probe_rounds >= 3U &&
	    !in->is_app_limited &&
	    cur_bw > 0U &&
	    cubo_is_ack_queued(c, in) &&
	    bw_sample < (cur_bw >> 1) &&
	    ((in->rs_losses >= 8 &&
	      (cubo_u32)in->rs_losses * 2U >= in->rs_delivered) ||
	     (c->round_losses >= 8U &&
	      c->round_delivered >= 20U &&
	      (cubo_u32)c->round_losses * 2U >= (cubo_u32)c->round_delivered))) {
		(void)cubo_reset_contracted_bw(c, bw_sample, mss);
		return true;
	}

	if (!in->is_app_limited || bw_sample >= cur_bw) {
		cubo_u32 prev_max = cur_bw;
		cubo_u32 new_max = cubo_minmax_running_max(
			&c->max_bw, CUBO_BW_WIN_ROUNDS,
			c->round_cnt, bw_sample);

		/* Keep the legacy recovery path for lossy and contested flows, and
		 * adopt proven lossless unqueued delivery gains immediately.
		 */
		if (c->phase == CUBO_PHASE_ACTIVE_PROBE &&
		    !(c->flags & CUBO_FLAG_PROBE_ACTIVE) &&
		    c->flat_loss_state == CUBO_FLAT_LOSS_IDLE &&
		    (c->target_rate == 0U ||
		     (c->flags & (CUBO_FLAG_CONTESTING | CUBO_FLAG_HAS_FLAT_LOSS)) ||
		     (new_max > prev_max && !cubo_is_ack_queued(c, in) && in->rs_losses == 0)) &&
		    new_max > c->target_rate && in->ca_state < CUBO_CA_CWR) {
			c->target_rate = new_max;
			if (new_max > prev_max && cubo_is_delay_flat(c, in->srtt_us) &&
			    c->clean_rounds < 15U)
				c->clean_rounds++;
		}
	}

	return bw_contracted;
}

static void cubo_update_min_rtt(struct cubo_state *c,
				const struct cubo_params *params,
				const struct cubo_ack_in *in,
				cubo_u32 now_ms)
{
	cubo_u32 srtt = in->srtt_us;
	cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
	cubo_s32 age = 0;
	bool watchdog_expired = false;
	bool timely_due = false;

	if (c->flags & CUBO_FLAG_HAS_RTT) {
		cubo_u32 interval = params->probe_rtt_interval_ms;

		age = (cubo_s32)(now_ms - c->min_rtt_stamp_ms);
		/*
		 * Late-joiner anti-lock-in: if a flow has not verified its
		 * baseline yet and is already experiencing losses, probe min_rtt
		 * early (2.5s) in case handshake sampled an already-full queue.
		 */
		if (!(c->flags & CUBO_FLAG_RTT_VERIFIED) &&
		    (c->flags & (CUBO_FLAG_HAS_FLAT_LOSS | CUBO_FLAG_CONTESTING)))
			interval = cubo_min(interval, CUBO_TIMELY_RTT_CHECK_MS);
		watchdog_expired = age >= (cubo_s32)interval;
		timely_due = age >= (cubo_s32)cubo_min(interval,
						       CUBO_TIMELY_RTT_CHECK_MS);
	}

	if (in->rs_rtt_us > 0) {
		cubo_u32 rtt = (cubo_u32)in->rs_rtt_us;

		if (!(c->flags & CUBO_FLAG_HAS_RTT) || rtt < c->min_rtt_us) {
			c->min_rtt_us = rtt;
			c->min_rtt_stamp_ms = now_ms;
			c->route_shift_rounds = 0U;
			c->skim_active = 0U;
			c->skim_rounds = 0U;
			c->flags |= CUBO_FLAG_HAS_RTT;
			return;
		}

		/*
		 * Opportunistic zero-cost piggyback refresh:
		 * Whenever flight naturally dips below ~85% BDP (app pause,
		 * burst boundary, post-recovery drain, or active micro-skim)
		 * or RTT is already sitting right on the propagation floor,
		 * refresh min_rtt in-place so the 15s REF_RTT watchdog almost
		 * never needs to fire.
		 */
		if (c->phase != CUBO_PHASE_REF_RTT &&
		    c->flat_loss_state == CUBO_FLAT_LOSS_IDLE &&
		    c->round_losses == 0U && in->rs_losses == 0 &&
		    !(c->flags & CUBO_FLAG_CONTESTING)) {
			bool near_floor = rtt <= c->min_rtt_us +
				cubo_max(c->min_rtt_us >> 4, 1000U);
			bool underloaded_pipe = bdp >= CUBO_MIN_CWND &&
				(in->is_app_limited || c->skim_active) &&
				in->packets_in_flight <= ((bdp * 7U) >> 3);

			if (near_floor && (timely_due || watchdog_expired)) {
				c->min_rtt_us = rtt;
				c->min_rtt_stamp_ms = now_ms;
				c->route_shift_rounds = 0U;
				c->skim_active = 0U;
				c->skim_rounds = 0U;
				c->flags |= CUBO_FLAG_RTT_VERIFIED;
				return;
			}
			if (underloaded_pipe && timely_due) {
				/*
				 * Pipe flight is already below BDP: this RTT
				 * reflects the true unqueued propagation path
				 * (including upward route shifts) with zero
				 * throughput sacrifice!
				 */
				c->min_rtt_us = rtt;
				c->min_rtt_stamp_ms = now_ms;
				c->route_shift_rounds = 0U;
				c->skim_active = 0U;
				c->skim_rounds = 0U;
				c->flags |= CUBO_FLAG_RTT_VERIFIED;
				return;
			}
		}

		/*
		 * Event-driven upward route-shift detector:
		 * If RTT steps above min_rtt with rock-steady variance for 3
		 * consecutive clean rounds while not over-probing, trigger an
		 * iso-throughput micro-skim immediately instead of waiting 15s.
		 */
		if ((c->flags & CUBO_FLAG_ROUND_START) &&
		    c->phase == CUBO_PHASE_ACTIVE_PROBE &&
		    !(c->flags & (CUBO_FLAG_PROBE_ACTIVE | CUBO_FLAG_CONTESTING)) &&
		    c->round_losses == 0U && srtt > 0U &&
		    !cubo_is_delay_flat(c, srtt)) {
			cubo_u32 diff = rtt > srtt ? (rtt - srtt) : (srtt - rtt);

			if (diff <= cubo_max(srtt >> 4, 500U)) {
				if (c->route_shift_rounds < 3U)
					c->route_shift_rounds++;
			} else {
				c->route_shift_rounds = 0U;
			}
		}
	} else if (!(c->flags & CUBO_FLAG_HAS_RTT) && srtt > 0) {
		c->min_rtt_us = srtt;
		c->min_rtt_stamp_ms = now_ms;
		c->flags |= CUBO_FLAG_HAS_RTT;
		return;
	}

	/*
	 * Timely iso-throughput micro-skim (replaces periodic 0.75x cuts):
	 * Only arm micro-skim when we actually have excess self-inflicted
	 * packets queued in flight (> BDP + cushion). While excess queue > 0,
	 * pacing at 0.961x drains ONLY the standing buffer while the bottleneck
	 * link still transmits at 100.0% wire capacity!
	 * Conversely, if flight is ALREADY <= BDP + cushion yet RTT stayed
	 * rock-steady above min_rtt for 3+ clean rounds, there is no self-queue
	 * left to drain -> propagation baseline shifted upward, calibrate in-place!
	 */
	if (c->phase == CUBO_PHASE_ACTIVE_PROBE &&
	    !c->skim_active &&
	    !(c->flags & (CUBO_FLAG_CONTESTING | CUBO_FLAG_PROBE_ACTIVE)) &&
	    c->flat_loss_state == CUBO_FLAT_LOSS_IDLE &&
	    in->ca_state < CUBO_CA_CWR &&
	    !cubo_is_delay_flat(c, srtt) &&
	    !watchdog_expired) {
		bool has_self_queue = bdp >= CUBO_MIN_CWND &&
			in->packets_in_flight > bdp + cubo_max(bdp >> 2, 4U) &&
			(cubo_u64)in->packets_in_flight * (cubo_u64)c->min_rtt_us >
			(cubo_u64)bdp * (cubo_u64)srtt +
			(cubo_u64)cubo_max(bdp >> 3, 2U) * (cubo_u64)c->min_rtt_us;

		if (has_self_queue && (timely_due || c->route_shift_rounds >= 3U)) {
			c->skim_active = 1U;
			c->skim_rounds = 0U;
		} else if (!has_self_queue && timely_due &&
			   c->route_shift_rounds >= 3U &&
			   in->rs_rtt_us > 0 && c->round_losses == 0U &&
			   in->rs_losses == 0) {
			c->min_rtt_us = (cubo_u32)in->rs_rtt_us;
			c->min_rtt_stamp_ms = now_ms;
			c->route_shift_rounds = 0U;
			c->flags |= CUBO_FLAG_RTT_VERIFIED;
			return;
		}
	}

	if (c->skim_active) {
		bool has_self_queue = bdp >= CUBO_MIN_CWND &&
			in->packets_in_flight > bdp + cubo_max(bdp >> 3, 4U);

		/*
		 * Safety invariant: NEVER keep skimming if self-queue already
		 * drained down to BDP cushion or if delivery rate started dipping!
		 */
		if ((c->flags & CUBO_FLAG_CONTESTING) ||
		    in->ca_state >= CUBO_CA_CWR ||
		    !has_self_queue ||
		    cubo_is_delay_flat(c, srtt)) {
			if ((cubo_is_delay_flat(c, srtt) ||
			     (!has_self_queue && c->route_shift_rounds >= 3U)) &&
			    in->rs_rtt_us > 0 &&
			    !(c->flags & CUBO_FLAG_CONTESTING) &&
			    in->ca_state < CUBO_CA_CWR) {
				c->min_rtt_us = (cubo_u32)in->rs_rtt_us;
				c->min_rtt_stamp_ms = now_ms;
				c->flags |= CUBO_FLAG_RTT_VERIFIED;
			}
			c->skim_active = 0U;
			c->skim_rounds = 0U;
			c->route_shift_rounds = 0U;
		} else if (c->flags & CUBO_FLAG_ROUND_START) {
			if (c->skim_rounds == 0U) {
				c->skim_rounds = 1U;
			} else {
				c->skim_active = 0U;
				c->skim_rounds = 0U;
				c->route_shift_rounds = 0U;
			}
		}
	}

	/*
	 * Watchdog fallback (default 15s): only enters full REF_RTT if standing
	 * queue or unverified RTT persisted all the way past probe_rtt_interval_ms
	 * without any natural or micro-skim refresh.
	 */
	if (watchdog_expired && c->phase == CUBO_PHASE_ACTIVE_PROBE &&
	    c->flat_loss_state == CUBO_FLAT_LOSS_IDLE &&
	    in->ca_state < CUBO_CA_CWR &&
	    !(c->flags & CUBO_FLAG_IDLE_RESTART) &&
	    (!cubo_is_delay_flat(c, srtt) ||
	     !(c->flags & CUBO_FLAG_RTT_VERIFIED))) {
		c->saved_cwnd = in->cwnd;
		cubo_cancel_probe(c);
		c->skim_active = 0U;
		c->skim_rounds = 0U;
		c->cruise_lock = 0U;
		c->phase = CUBO_PHASE_REF_RTT;
		c->flags &= ~(cubo_u16)(CUBO_FLAG_REF_RTT_ARMED |
				       CUBO_FLAG_REF_RTT_DRAINED |
				       CUBO_FLAG_REF_RTT_ABORTED);
		c->ref_rtt_done_ms = cubo_deadline_ms(now_ms, 1000U);
		c->ref_rtt_min_us = 0U;
	}
}

static void cubo_check_fast_start_done(struct cubo_state *c,
				       const struct cubo_params *params,
				       const struct cubo_ack_in *in)
{
	cubo_u32 cur_bw;
	bool heavy_queued_loss;
	bool severe_queue;
	bool plateau = false;

	if (c->phase != CUBO_PHASE_FAST_START)
		return;

	cur_bw = cubo_minmax_get(&c->max_bw);

	/* Explicit ECN / CWR during FAST_START must exit exponential ramp immediately */
	if (in->ca_state == CUBO_CA_CWR && cur_bw > 0U) {
		cubo_u32 keep = 100U - cubo_min(params->cong_loss_pct, 50U);
		cubo_u32 init_rate = cubo_is_ack_queued(c, in) ?
			(cubo_u32)cubo_div_u64_u32((cubo_u64)cur_bw * keep, 100U) :
			cur_bw;

		c->round_delivered = 0U;
		c->round_losses = 0U;
		cubo_enter_active_probe(c, init_rate);
		c->flags |= CUBO_FLAG_EPISODE_CUT;
		return;
	}

	/*
	 * Immediate mid-round exit on sub-2ms paths when a burst overflow or
	 * visible standing queue already appeared, instead of waiting for the
	 * rest of a 2.77x overshot flight to drop.
	 */
	if (!(c->flags & CUBO_FLAG_ROUND_START)) {
		if (cubo_is_short_rtt(c) && cur_bw > 0U && c->round_cnt >= 2U &&
		    ((in->rs_losses > 0 && (c->round_losses >= 4U || cubo_is_ack_queued(c, in))) ||
		     (c->round_cnt >= 4U && cubo_is_ack_queued(c, in) &&
		      in->rs_rtt_us > (cubo_s32)(c->min_rtt_us * 2U)))) {
			cubo_u32 init_rate = cur_bw;
			if (in->rs_losses > 0 && cubo_is_ack_queued(c, in)) {
				cubo_u32 keep = 100U - cubo_min(params->cong_loss_pct, 50U);
				init_rate = (cubo_u32)cubo_div_u64_u32(
					(cubo_u64)cur_bw * (cubo_u64)keep, 100U);
			}
			c->round_delivered = 0U;
			c->round_losses = 0U;
			cubo_enter_active_probe(c, init_rate);
		}
		return;
	}

	heavy_queued_loss = (c->round_losses >= 4U &&
		((cubo_u32)c->round_losses * 100U >=
		 (cubo_u32)cubo_max(c->round_delivered, (cubo_u16)1U) * 5U) &&
		!cubo_is_delay_flat(c, in->srtt_us)) ||
		/* An RTT sample can show queue growth ahead of smoothed RTT. */
		(cubo_is_ack_queued(c, in) && c->round_losses >= 8U &&
		 ((cubo_u32)c->round_losses * 100U >=
		  (cubo_u32)cubo_max(c->round_delivered, (cubo_u16)1U) * 15U)) ||
		/* Hard policer / shallow sub-2.5ms path dropping heavily at flat RTT */
		(cubo_is_short_rtt(c) && c->round_cnt >= 3U &&
		 c->round_losses >= 8U &&
		 ((cubo_u32)c->round_losses * 100U >=
		  (cubo_u32)cubo_max(c->round_delivered, (cubo_u16)1U) * 10U));

	severe_queue = c->round_cnt >= 4U &&
		(c->flags & CUBO_FLAG_HAS_RTT) &&
		c->min_rtt_us > 0 &&
		in->srtt_us > ((c->min_rtt_us * 9U) >> 2) &&
		(in->srtt_us - c->min_rtt_us) > 35000U;

	/* Sparse control traffic cannot establish a delivery plateau. */
	if (cur_bw > 0U && !in->is_app_limited &&
	    (in->is_cwnd_limited ||
	     (cubo_u64)in->packets_in_flight + c->round_delivered >= CUBO_MIN_CWND ||
	     cubo_is_ack_queued(c, in) || c->round_losses > 0U)) {
		cubo_u64 thresh = ((cubo_u64)c->fast_base_bw * 5ULL) >> 2;

		if ((cubo_u64)cur_bw >= thresh) {
			c->fast_base_bw = cur_bw;
			c->stall_rounds = 0U;
		} else {
			if (c->stall_rounds < 3U)
				c->stall_rounds++;
			/*
			 * 2 flat rounds + visible queue confirms pipe is full early;
			 * 3 flat rounds if RTT is completely flat (tolerates jitter).
			 */
			if (c->stall_rounds >= 3U ||
			    (c->stall_rounds >= CUBO_FAST_FLAT_ROUNDS &&
			     !cubo_is_delay_flat(c, in->srtt_us)))
				plateau = true;
		}
	}

	c->round_delivered = 0U;
	c->round_losses = 0U;

	if (plateau || heavy_queued_loss || severe_queue) {
		cubo_u32 init_rate = cur_bw;

		if (heavy_queued_loss && cur_bw > 0U && cubo_is_ack_queued(c, in)) {
			cubo_u32 keep = 100U - cubo_min(params->cong_loss_pct, 50U);
			init_rate = (cubo_u32)cubo_div_u64_u32(
				(cubo_u64)cur_bw * (cubo_u64)keep, 100U);
		}
		cubo_enter_active_probe(c, init_rate);
	}
}

static void cubo_reset_ref_rtt_state(struct cubo_state *c)
{
	c->phase = CUBO_PHASE_ACTIVE_PROBE;
	c->flags &= ~(cubo_u16)(CUBO_FLAG_REF_RTT_ARMED |
			       CUBO_FLAG_REF_RTT_DRAINED);
	c->last_rtt_us = 0U;
	c->prev_srtt_us = 0U;
	if (c->flat_loss_state == CUBO_FLAT_LOSS_IDLE) {
		c->probe_done_ms = 0U;
		c->flags &= ~(cubo_u16)CUBO_FLAG_PROBE_WAIT;
	}
}

static void cubo_run_ref_rtt(struct cubo_state *c,
			     const struct cubo_params *params,
			     const struct cubo_ack_in *in,
			     cubo_u32 now_ms,
			     cubo_u32 *cwnd_inout)
{
	cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
	cubo_u32 probe_target = cubo_max(CUBO_MIN_CWND, bdp >> 1);

	if (in->packets_in_flight <= probe_target)
		c->flags |= CUBO_FLAG_REF_RTT_DRAINED;

	if ((c->flags & CUBO_FLAG_REF_RTT_DRAINED) && in->rs_rtt_us > 0) {
		cubo_u32 rtt = (cubo_u32)in->rs_rtt_us;

		if (c->ref_rtt_min_us == 0U || rtt < c->ref_rtt_min_us)
			c->ref_rtt_min_us = rtt;
	}

	if (!(c->flags & CUBO_FLAG_REF_RTT_ARMED)) {
		bool drain_timed_out = (cubo_s32)(now_ms - c->ref_rtt_done_ms) >= 0;

		if ((c->flags & CUBO_FLAG_REF_RTT_DRAINED) || drain_timed_out) {
			cubo_u32 rtt_ms = in->srtt_us > 0 ?
				(in->srtt_us + 999U) / 1000U : 10U;
			c->ref_rtt_done_ms = cubo_deadline_ms(
				now_ms,
				cubo_max(params->probe_rtt_duration_ms, rtt_ms));
			c->flags |= CUBO_FLAG_REF_RTT_ARMED;
		}
		*cwnd_inout = cubo_max(probe_target,
				       cubo_min(*cwnd_inout,
						in->packets_in_flight + in->acked_sacked));
		return;
	}

	if ((cubo_s32)(now_ms - c->ref_rtt_done_ms) >= 0) {
		if ((c->flags & CUBO_FLAG_REF_RTT_DRAINED) &&
		    c->ref_rtt_min_us > 0U) {
			c->min_rtt_us = c->ref_rtt_min_us;
			c->flags |= CUBO_FLAG_HAS_RTT;
		} else if (in->rs_rtt_us > 0 &&
			   (cubo_u32)in->rs_rtt_us < c->min_rtt_us) {
			c->min_rtt_us = (cubo_u32)in->rs_rtt_us;
		}
		c->min_rtt_stamp_ms = now_ms;
		c->flags |= CUBO_FLAG_RTT_VERIFIED;
		cubo_reset_ref_rtt_state(c);
		*cwnd_inout = cubo_max(*cwnd_inout, c->saved_cwnd);
	} else {
		*cwnd_inout = probe_target;
	}
}

/*
 * Advance c->target_rate continuously whenever data is actively flowing.
 */
static void cubo_run_bandwidth_probe(struct cubo_state *c,
				     const struct cubo_params *params,
				     const struct cubo_ack_in *in,
				     bool feedback_ok, bool hold_probe)
{
	static const cubo_u8 steps[] = { 2U, 4U, 8U, 16U };
	cubo_u32 step = (c->flags & CUBO_PROBE_STEP_MASK) >> CUBO_PROBE_STEP_SHIFT;
	cubo_u32 now_ms = cubo_now_ms(in->now_us);
	cubo_u32 rtt_ms = cubo_max(in->srtt_us / 1000U, 1U);
	cubo_u32 cur_bw = cubo_minmax_get(&c->max_bw);
	bool expired = (c->flags & CUBO_FLAG_PROBE_ACTIVE) ?
		((cubo_s32)(now_ms - c->probe_done_ms) >= 0) :
		(!(c->flags & CUBO_FLAG_PROBE_WAIT) ||
		 (cubo_s32)(now_ms - c->probe_done_ms) >= 0);

	if (c->flags & CUBO_FLAG_PROBE_ACTIVE) {
		if (!expired &&
		    feedback_ok && !in->is_app_limited && in->rs_rtt_us > 0 &&
		    in->rs_delivered > 0 && in->rs_interval_us > 0 &&
		    (cubo_s32)(in->prior_delivered - c->probe_delivered) >= 0) {
			cubo_u32 sample = cubo_sample_bw_64(
				c, in, cubo_safe_mss(in->mss), cur_bw);
			cubo_u32 validated = cubo_min(sample, c->target_rate);

			if (validated > c->safe_rate &&
			    (cubo_u64)(validated - c->safe_rate) * 2ULL >=
			    (cubo_u64)(c->target_rate - c->safe_rate)) {
				cubo_cancel_probe(c);
				c->target_rate = validated;
				c->short_loss_backoff = 0U;
				c->cruise_lock = 0U;
				if (hold_probe) {
					c->probe_done_ms = cubo_deadline_ms(
						now_ms, 2U * rtt_ms);
					c->flags |= CUBO_FLAG_PROBE_WAIT;
				} else {
					cubo_set_probe_step(c, cubo_min(step + 1U,
							(cubo_u32)sizeof(steps) - 1U));
				}
				return;
			}
		}

		/*
		 * Knee-seeking cruise lock:
		 * If an upward probe encountered rising queue delay (!feedback_ok)
		 * without losses while already utilizing >= 96% of solo capacity
		 * (i.e. NOT squeezed by a competing neighbor!), the extra probed
		 * packets went straight into the router buffer instead of wire
		 * throughput. Lock onto the knee and stop blind probing!
		 */
		if (!feedback_ok && in->rs_losses == 0 && !in->is_app_limited &&
		    !(c->flags & CUBO_FLAG_CONTESTING) &&
		    c->probe_rounds >= 2U && cur_bw > 0U &&
		    cubo_is_ack_queued(c, in)) {
			cubo_u32 latest_bw = (in->rs_delivered > 0 && in->rs_interval_us > 0) ?
				cubo_sample_bw_64(c, in, cubo_safe_mss(in->mss), cur_bw) :
				c->round_bw_hi;

			if (latest_bw > 0U &&
			    (cubo_u64)latest_bw * 100ULL < (cubo_u64)cur_bw * 92ULL &&
			    in->srtt_us > c->prev_srtt_us && c->prev_srtt_us > 0U) {
				/* Queue is rising while our delivery share dropped -> contested! */
				cubo_cancel_probe(c);
				c->flags |= CUBO_FLAG_CONTESTING;
				c->cruise_lock = 0U;
				return;
			}
			cubo_cancel_probe(c);
			c->target_rate = cur_bw;
			c->cruise_lock = 1U;
			return;
		}

		if (expired || !feedback_ok || in->is_app_limited) {
			cubo_cancel_probe(c);
			c->probe_done_ms = cubo_deadline_ms(
				now_ms, (hold_probe ? 8U : 1U) * rtt_ms);
			c->flags |= CUBO_FLAG_PROBE_WAIT;
		}
		return;
	}

	if (feedback_ok && !in->is_app_limited && in->rs_rtt_us > 0 && expired) {
		cubo_u32 pct = hold_probe ? 2U : steps[step];
		cubo_u32 gain;
		cubo_u64 candidate;

		if (c->min_rtt_us < 80000U || in->ca_state != CUBO_CA_OPEN ||
		    c->round_losses || cubo_is_ack_queued(c, in))
			pct = cubo_min(pct, 8U);
		gain = cubo_min(pct,
				       ((cubo_max(params->probe_gain, CUBO_GAIN_UNIT + 1U) -
					 CUBO_GAIN_UNIT) * 100ULL + 255U) >> CUBO_GAIN_SHIFT);
		candidate = c->target_rate +
			cubo_max(cubo_div_u64_u32((cubo_u64)c->target_rate * gain, 100U),
				 1ULL);

		if (in->max_pacing_rate > 0U)
			candidate = cubo_min(candidate, in->max_pacing_rate >> CUBO_BW_SHIFT);
		candidate = cubo_min(candidate, (cubo_u64)U32_MAX);
		if (candidate <= c->target_rate)
			return;

		/*
		 * Keep each probe in flight for at most two RTTs.
		 * Samples must start at or after the delivery watermark.
		 */
		c->safe_rate = c->target_rate;
		c->target_rate = (cubo_u32)candidate;
		c->probe_delivered = in->delivered;
		c->plateau_rounds = 0U;
		c->probe_done_ms = cubo_deadline_ms(now_ms, 2U * rtt_ms);
		c->flags |= CUBO_FLAG_PROBE_ACTIVE | CUBO_FLAG_PROBE_WAIT;
		if (hold_probe)
			c->flags |= CUBO_FLAG_HOLD_PROBE;
	}
}

static void cubo_advance_active_probe(struct cubo_state *c,
				      const struct cubo_params *params,
				      const struct cubo_ack_in *in)
{
	cubo_u32 cur_bw = cubo_minmax_get(&c->max_bw);
	cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
	cubo_u32 acked = in->acked_sacked;
	cubo_u32 gain_delta;
	cubo_u32 flight_ref;
	cubo_u32 inc;
	cubo_u64 num;
	cubo_u64 next_rate;
	cubo_u64 cap;
	bool active_flow;
	bool delay_flat;
	bool delay_elevated;
	bool stable_hold;

	if (c->target_rate == 0U && cur_bw > 0U)
		c->target_rate = cur_bw;
	if (c->target_rate == 0U)
		return;

	if (in->ca_state == CUBO_CA_CWR) {
		/* Treat TCP CWR as an explicit congestion episode. */
		cubo_cancel_probe(c);
		c->cruise_lock = 0U;
		c->skim_active = 0U;
		if (!(c->flags & CUBO_FLAG_EPISODE_CUT) ||
		    c->flat_loss_state != CUBO_FLAT_LOSS_IDLE) {
			cubo_u32 anchor = (c->flags & CUBO_FLAG_RECOVERING_DIP) ?
				c->pre_dip_rate : c->target_rate;
			cubo_u32 keep = 100U - cubo_min(params->cong_loss_pct, 70U);

			c->target_rate = (cubo_u32)cubo_max(1ULL,
				cubo_div_u64_u32((cubo_u64)anchor * keep, 100U));
			cubo_clear_flat_loss_trial(c);
			c->flags |= CUBO_FLAG_EPISODE_CUT;
			cubo_set_probe_step(c, 0U);
		}
		return;
	}

	delay_flat = !cubo_is_ack_queued(c, in);

	if (cubo_is_short_rtt(c) && delay_flat && cur_bw > 0U &&
	    c->flat_loss_state < CUBO_FLAT_LOSS_PLATEAU &&
	    (in->rs_losses > 0 || in->ca_state == CUBO_CA_RECOVERY)) {
		if (c->flat_loss_state != CUBO_FLAT_LOSS_SHORT_HOLD)
			cubo_start_short_loss_hold(c, in, cur_bw);
		return;
	}

	if ((c->flags & CUBO_FLAG_RECOVERING_DIP) ||
	    c->flat_loss_state >= CUBO_FLAT_LOSS_PLATEAU)
		return;

	/* Pause probing while the link is shrinking or TCP is recovering. */
	if (c->stall_rounds > 0U || in->ca_state >= CUBO_CA_RECOVERY)
		cubo_cancel_probe(c);
	if (c->stall_rounds > 0U)
		return;

	active_flow = !in->is_app_limited ||
		      in->is_cwnd_limited ||
		      in->packets_in_flight >= cubo_max(bdp >> 1, 2U);
	delay_elevated = cubo_is_delay_elevated(c, params, in->srtt_us);

	/* Permit a small measurement while elevated delay has stopped rising. */
	stable_hold = in->ca_state == CUBO_CA_OPEN && c->clean_rounds >= 3U &&
		      c->round_losses == 0U && in->rs_losses == 0 &&
		      in->srtt_us <= c->prev_srtt_us && in->rs_rtt_us > 0 &&
		      (cubo_u32)in->rs_rtt_us <= in->srtt_us;

	if (c->flags & CUBO_FLAG_PROBE_ACTIVE) {
		bool hold_probe = (c->flags & CUBO_FLAG_HOLD_PROBE) != 0;

		cubo_run_bandwidth_probe(c, params, in,
					 hold_probe ? stable_hold :
						      (delay_flat && in->rs_losses == 0),
					 hold_probe);
		return;
	}

	if (!active_flow || acked == 0U)
		return;

	/*
	 * Detect competing neighbor flow stuffing the router queue:
	 * 1) Classic elevated-queue climb past 2x min_rtt; OR
	 * 2) Cruise-lock / skim external push sentinel: while we locked our own
	 *    rate at <= 1.0x cur_bw (not probing upward), RTT is STILL pushed
	 *    upward significantly or our delivered bandwidth share starts being
	 *    squeezed (< 94% cur_bw) on a queued bottleneck! Immediately break
	 *    backoff and engage aggressive bandwidth reclamation.
	 */
	if (c->probe_rounds >= 2U && c->prev_srtt_us > 0U) {
		bool heavy_climb = delay_elevated &&
			in->rs_rtt_us > (cubo_s32)in->srtt_us &&
			in->srtt_us > cubo_max(c->min_rtt_us << 1, c->min_rtt_us + 1500U) &&
			in->srtt_us > c->prev_srtt_us + cubo_max(c->min_rtt_us >> 3, 1000U);
		/*
		 * External queue push / share-squeeze sentinel:
		 * When our own rate is held <= cur_bw (cruise_lock / skim / steady),
		 * a solo queue MUST be draining or flat with ~100% cur_bw delivery.
		 * If RTT instead climbs actively (rs_rtt > srtt && srtt rising) OR
		 * a rising/bloated queue squeezes our delivered rate below 92% of
		 * cur_bw while flight is genuinely backed by queue, fight back!
		 */
		bool external_push = !delay_flat &&
			(c->cruise_lock || c->skim_active || c->target_rate <= cur_bw) &&
			((in->rs_rtt_us > (cubo_s32)in->srtt_us &&
			  in->srtt_us > c->prev_srtt_us + cubo_max(c->min_rtt_us >> 4, 500U)) ||
			 (in->srtt_us > c->prev_srtt_us &&
			  c->round_bw_hi > 0U && cur_bw > 0U &&
			  (cubo_u64)c->round_bw_hi * 100ULL < (cubo_u64)cur_bw * 92ULL));

		if (heavy_climb || external_push) {
			c->flags |= CUBO_FLAG_CONTESTING;
			c->cruise_lock = 0U;
			c->skim_active = 0U;
			c->skim_rounds = 0U;
		}
	}

	/*
	 * Buffer-full knee cruise lock & passive sentinels (uncontested):
	 * Instead of repeatedly probing into a full buffer or cutting throughput:
	 * - Cruise right at 1.00x cur_bw while pacing skims excess standing queue
	 *   down to a tiny cushion at full wire throughput;
	 * - Wake up immediately ONLY when a passive sentinel fires:
	 *   (a) Capacity expansion / queue underflow: standing queue drained flat
	 *       back to min_rtt floor, or delivery spontaneously exceeded cur_bw!
	 *   (b) Stable high-RTT floor check (when hold_delay_pct external baseline shifted).
	 */
	if (c->cruise_lock && !(c->flags & CUBO_FLAG_CONTESTING)) {
		if (cur_bw > 0U)
			c->target_rate = cur_bw;

		if (delay_flat ||
		    (c->round_bw_hi > cur_bw + cubo_max(cur_bw >> 6, 1U))) {
			/* Queue drained flat or pipe expanded -> unlock & probe immediately! */
			c->cruise_lock = 0U;
			cubo_set_probe_step(c, 0U);
			if (delay_flat && in->ca_state < CUBO_CA_CWR)
				cubo_run_bandwidth_probe(c, params, in,
							 in->rs_losses == 0, false);
			return;
		}
		if ((delay_elevated || c->clean_rounds >= 10U) &&
		    stable_hold && (c->flags & CUBO_FLAG_ROUND_START)) {
			cubo_run_bandwidth_probe(c, params, in, true, true);
		} else if (c->clean_rounds >= 12U &&
			   (c->flags & CUBO_FLAG_ROUND_START) &&
			   in->rs_losses == 0) {
			c->cruise_lock = 0U;
			cubo_set_probe_step(c, 0U);
			cubo_run_bandwidth_probe(c, params, in, true, true);
		}
		return;
	}

	/*
	 * Smart steady-pressure hold (only when alone / uncontested):
	 * If RTT is significantly elevated AND no neighbor is contesting the
	 * queue, lock onto cur_bw to drain bloat without losing throughput.
	 */
	if (delay_elevated && !(c->flags & CUBO_FLAG_CONTESTING)) {
		if (cur_bw > 0U && c->target_rate > cur_bw)
			c->target_rate = cur_bw;
		c->cruise_lock = 1U;
		if (stable_hold && (c->flags & CUBO_FLAG_ROUND_START))
			cubo_run_bandwidth_probe(c, params, in, true, true);
		return;
	}

	if (delay_flat && in->ca_state < CUBO_CA_CWR &&
	    c->flat_loss_state != CUBO_FLAT_LOSS_COOLDOWN &&
	    !(c->flags & (CUBO_FLAG_CONTESTING | CUBO_FLAG_HAS_FLAT_LOSS))) {
		if (!c->skim_active)
			cubo_run_bandwidth_probe(c, params, in, in->rs_losses == 0, false);
		return;
	}

	/*
	 * Self-inflicted standing queue below hold_delay_pct (1.25x..2.25x min_rtt):
	 * If we already built a visible standing queue (> max(6 pkts, 20% BDP))
	 * without losses, without contest, and without throughput scaling over
	 * cur_bw, engage cruise_lock instead of blindly pushing the buffer to overflow!
	 */
	if (!delay_flat && !(c->flags & (CUBO_FLAG_CONTESTING | CUBO_FLAG_HAS_FLAT_LOSS)) &&
	    in->ca_state == CUBO_CA_OPEN && c->probe_rounds >= 3U && cur_bw > 0U &&
	    in->packets_in_flight > bdp + cubo_max(bdp / 5U, 6U) &&
	    c->round_bw_hi > 0U && c->round_bw_hi <= cur_bw) {
		c->target_rate = cur_bw;
		c->cruise_lock = 1U;
		return;
	}

	if (in->ca_state >= CUBO_CA_CWR &&
	    (!delay_flat || in->ca_state == CUBO_CA_LOSS))
		return;

	gain_delta = params->probe_gain > CUBO_GAIN_UNIT ?
		(params->probe_gain - CUBO_GAIN_UNIT) : 16U;
	flight_ref = cubo_max(cubo_max(in->cwnd, bdp), 4U);

	if ((c->flags & CUBO_FLAG_CONTESTING) && !delay_flat) {
		/*
		 * Contested standing queue (aggressive bandwidth dominance):
		 * Push +12 MSS per RTT (with a ~4.7% multiplicative floor on
		 * high-BDP fat pipes) paired with gentle cong_loss_pct backoff.
		 * Against CUBIC/Reno/BBR neighbors, cubo aggressively claims
		 * bottleneck share while sibling cubo flows still converge to
		 * symmetric 50:50 equilibrium by Chiu-Jain AIMD symmetry.
		 */
		cubo_u32 base_rtt = c->min_rtt_us > 0U ?
			c->min_rtt_us : cubo_max(in->srtt_us, 1000U);
		cubo_u64 twelve_pkts_bw = cubo_div_u64_u32(
			(cubo_u64)cubo_safe_mss(in->mss) * CUBO_BW_USEC_NUM *
			12ULL * (cubo_u64)acked,
			base_rtt);

		inc = (cubo_u32)cubo_div_u64_u32(twelve_pkts_bw, flight_ref);
		/* On >1Gbps links where 12 pkts is small, keep a ~+4.7% floor */
		num = ((cubo_u64)c->target_rate * 12ULL *
		       (cubo_u64)acked) >> CUBO_GAIN_SHIFT;
		inc = cubo_max(inc, (cubo_u32)cubo_div_u64_u32(num, flight_ref));
	} else {
		if (c->flat_loss_state == CUBO_FLAT_LOSS_COOLDOWN ||
		    (delay_flat && (c->flags & CUBO_FLAG_HAS_FLAT_LOSS))) {
			/* After an ineffective rate dip, scale recovery by RTT. */
			gain_delta = 6U;
			if (c->flat_loss_state == CUBO_FLAT_LOSS_COOLDOWN &&
			    delay_flat && in->ca_state < CUBO_CA_LOSS)
				gain_delta = cubo_clamp(c->min_rtt_us / 5000U, 6U, 24U);
		}

		num = ((cubo_u64)c->target_rate * (cubo_u64)gain_delta *
		       (cubo_u64)acked) >> CUBO_GAIN_SHIFT;
		inc = (cubo_u32)cubo_div_u64_u32(num, flight_ref);
	}
	if (inc == 0U)
		inc = 1U;

	next_rate = cubo_min((cubo_u64)c->target_rate + inc, (cubo_u64)U32_MAX);
	if (cur_bw == 0U) {
		c->target_rate = (cubo_u32)next_rate;
		return;
	}

	if (c->flags & CUBO_FLAG_CONTESTING) {
		cubo_u32 base_rtt = c->min_rtt_us > 0U ? c->min_rtt_us : 10000U;
		cubo_u64 add_room = cubo_div_u64_u32(
			(cubo_u64)cubo_safe_mss(in->mss) * CUBO_BW_USEC_NUM * 24ULL,
			base_rtt);

		cap = cubo_max(((cubo_u64)cur_bw * 346ULL) >> CUBO_GAIN_SHIFT,
			       (cubo_u64)cur_bw + add_room);
	} else if (!delay_flat) {
		cap = ((cubo_u64)cur_bw * params->probe_gain) >> CUBO_GAIN_SHIFT;
	} else if (cubo_is_short_rtt(c) && (c->flags & CUBO_FLAG_HAS_FLAT_LOSS)) {
		cap = cubo_div_u64_u32((cubo_u64)cur_bw *
				       CUBO_SHORT_RTT_LOSS_CAP_PCT, 100U);
	} else {
		cap = cubo_max(((cubo_u64)cur_bw * 328ULL) >> CUBO_GAIN_SHIFT,
			       (cubo_u64)c->target_rate);
	}

	c->target_rate = (cubo_u32)cubo_min(next_rate, cubo_min(cap, (cubo_u64)U32_MAX));
}

static cubo_u32 cubo_compute_target_cwnd(const struct cubo_state *c,
					 const struct cubo_ack_in *in)
{
	cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
	cubo_u32 rate = cubo_max(c->target_rate, cubo_minmax_get(&c->max_bw));
	cubo_u32 base_rtt = (c->flags & CUBO_FLAG_HAS_RTT) && c->min_rtt_us > 0 ?
		c->min_rtt_us : in->srtt_us;
	cubo_u32 eff_rtt = base_rtt;
	cubo_u32 target_pkts;
	cubo_u32 headroom;

	/*
	 * Accommodate moderate standing queue in cwnd (up to 1.85x min_rtt, or
	 * 4.0x when actively contesting a shared bottleneck) so pacing rate is
	 * not prematurely cwnd-starved when sharing a queue. When uncontested
	 * in cruise_lock / micro-skim, tighten eff_rtt toward 1.15x base_rtt so
	 * excess bufferbloat drains smoothly while maintaining 100% wire rate.
	 */
	if (in->srtt_us > base_rtt && base_rtt > 0U) {
		cubo_u32 mult_q8;

		if (c->flags & CUBO_FLAG_CONTESTING)
			mult_q8 = cubo_is_short_rtt(c) ? 576U : 1152U;
		else if (c->cruise_lock || c->skim_active)
			mult_q8 = 294U; /* ~1.15x base_rtt tight knee cushion */
		else
			mult_q8 = cubo_is_short_rtt(c) ? 358U : 474U;
		cubo_u32 max_eff = (cubo_u32)(((cubo_u64)base_rtt *
					       (cubo_u64)mult_q8) >> CUBO_GAIN_SHIFT);
		eff_rtt = cubo_min(in->srtt_us, max_eff);
	}

	target_pkts = cubo_rate_to_pkts(rate, eff_rtt, in->mss);
	headroom = cubo_max(4U, (c->flags & CUBO_FLAG_CONTESTING) ?
			    ((target_pkts * 3U) >> 3) : (target_pkts >> 3)) +
		   c->extra_acked_pkts;

	return cubo_max(CUBO_MIN_CWND, cubo_max(bdp, target_pkts + headroom));
}

static void cubo_update_pacing_rate(const struct cubo_state *c,
				    const struct cubo_params *params,
				    const struct cubo_ack_in *in,
				    cubo_u32 new_cwnd,
				    cubo_u64 *pacing_out)
{
	cubo_u32 max_bw = cubo_minmax_get(&c->max_bw);
	cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
	cubo_u32 ref_rtt = in->srtt_us > 0 ? in->srtt_us :
		((c->flags & CUBO_FLAG_HAS_RTT) ? c->min_rtt_us :
		 (cubo_u32)USEC_PER_MSEC);
	cubo_u64 rate = 0ULL;

	switch (c->phase) {
	case CUBO_PHASE_FAST_START: {
		cubo_u32 start_gain = params->startup_gain;
		cubo_u64 bw_rate;
		cubo_u64 cwnd_rate;

		if (cubo_is_short_rtt(c) && max_bw > 0U &&
		    (bdp >= 32U || !cubo_is_delay_flat(c, in->srtt_us)))
			start_gain = cubo_min(start_gain, 512U);

		bw_rate = cubo_bw_to_rate_bps(
			max_bw, start_gain, in->max_pacing_rate);
		cwnd_rate = cubo_cwnd_to_rate_bps(
			new_cwnd, in->mss, ref_rtt,
			start_gain, in->max_pacing_rate);

		/*
		 * Once real delivery samples are established, prevent unbacked
		 * cwnd growth from pushing pacing_rate 10x+ past wire capacity
		 * on sub-2ms policed links.
		 */
		if (max_bw > 0U && c->round_cnt >= 2U && bw_rate > 0ULL) {
			cubo_u64 max_cwnd_pace = bw_rate << 1;

			if (!c->fast_base_bw && !cubo_is_ack_queued(c, in) &&
			    in->ca_state < CUBO_CA_CWR) {
				cubo_u64 initial = cubo_cwnd_to_rate_bps(
					cubo_min(new_cwnd, c->saved_cwnd), in->mss,
					ref_rtt, start_gain, in->max_pacing_rate);

				max_cwnd_pace = cubo_max(max_cwnd_pace, initial);
			}
			if (cwnd_rate > max_cwnd_pace)
				cwnd_rate = max_cwnd_pace;
		}
		rate = cubo_max(bw_rate, cwnd_rate);
		if (in->current_pacing_rate > rate &&
		    (max_bw == 0U || c->round_cnt < 2U))
			rate = in->current_pacing_rate;
		break;
	}
	case CUBO_PHASE_REF_RTT:
		if (max_bw > 0U)
			rate = cubo_bw_to_rate_bps(max_bw, CUBO_REF_RTT_GAIN,
						   in->max_pacing_rate);
		else
			rate = cubo_cwnd_to_rate_bps(new_cwnd, in->mss, ref_rtt,
						     CUBO_REF_RTT_GAIN,
						     in->max_pacing_rate);
		break;
	case CUBO_PHASE_ACTIVE_PROBE:
	default: {
		cubo_u32 eff_rate = c->target_rate > 0U ? c->target_rate : max_bw;
		cubo_u32 gain_q8 = CUBO_GAIN_UNIT;

		/*
		 * If bandwidth appears to be shrinking with queue buildup, or if
		 * excess startup/deep-buffer self-queue exceeds 2x min_rtt while
		 * fully utilizing the link, apply gentle 0.95x relief so standing
		 * queue drains smoothly without hurting bottleneck utilization.
		 */
		if (c->stall_rounds > 0U && !cubo_is_delay_flat(c, in->srtt_us) &&
		    c->round_bw_hi > 0U) {
			eff_rate = c->round_bw_hi;
		} else if (!(c->flags & (CUBO_FLAG_CONTESTING | CUBO_FLAG_PROBE_ACTIVE)) &&
			   in->ca_state == CUBO_CA_OPEN &&
			   (c->skim_active ||
			    (c->cruise_lock &&
			     (in->srtt_us > c->prev_srtt_us ||
			      in->rs_rtt_us > (cubo_s32)in->srtt_us) &&
			     in->packets_in_flight > bdp + cubo_max(bdp >> 2, 4U) &&
			     !cubo_is_delay_flat(c, in->srtt_us))) &&
			   (c->round_bw_hi == 0U ||
			    (cubo_u64)c->round_bw_hi >= (((cubo_u64)max_bw * 243ULL) >> 8))) {
			/*
			 * Iso-throughput queue drain & timely RTT micro-skim:
			 * Pace at ~0.961x while active micro-skim is running or
			 * while standing queue is still climbing above cushion,
			 * never overriding an active upward bandwidth probe!
			 */
			gain_q8 = CUBO_SKIM_DRAIN_GAIN;
		} else if (!(c->flags & (CUBO_FLAG_CONTESTING | CUBO_FLAG_PROBE_ACTIVE)) &&
			   in->ca_state == CUBO_CA_OPEN &&
			   (c->flags & CUBO_FLAG_HAS_RTT) && c->min_rtt_us > 0U &&
			   in->srtt_us > (c->min_rtt_us << 1) &&
			   (in->srtt_us - c->min_rtt_us) > 20000U &&
			   (c->round_bw_hi == 0U ||
			    (cubo_u64)c->round_bw_hi >= (((cubo_u64)max_bw * 236ULL) >> 8))) {
			gain_q8 = CUBO_GENTLE_RELIEF_GAIN;
		} else if (!(c->flags & CUBO_FLAG_CONTESTING) &&
			   (c->probe_rounds < 3U || in->srtt_us > c->prev_srtt_us ||
			    in->rs_rtt_us > (cubo_s32)in->srtt_us) &&
			   in->packets_in_flight > bdp + (bdp >> 2) + 4U &&
			   !cubo_is_delay_flat(c, in->srtt_us) &&
			   in->ca_state < CUBO_CA_CWR &&
			   (cubo_u64)c->round_bw_hi >= (((cubo_u64)max_bw * 243ULL) >> 8)) {
			/* Drain residual FAST_START queue overshoot smoothly */
			gain_q8 = 218U; /* ~0.85x while excess flight > 1.25 BDP */
		}

		if (eff_rate > 0U)
			rate = cubo_bw_to_rate_bps(eff_rate, gain_q8,
						   in->max_pacing_rate);
		else
			rate = cubo_cwnd_to_rate_bps(new_cwnd, in->mss, ref_rtt,
						     params->probe_gain,
						     in->max_pacing_rate);
		break;
	}
	}

	if (in->max_pacing_rate > 0 && rate > in->max_pacing_rate)
		rate = in->max_pacing_rate;

	*pacing_out = cubo_max(rate, 1ULL);
}

void cubo_core_init(struct cubo_state *c, cubo_u64 now_us, cubo_u32 srtt_us,
		    cubo_u32 cwnd, cubo_u32 mss, cubo_u64 max_pacing_rate,
		    const struct cubo_params *params,
		    cubo_u64 *init_pacing_rate_out)
{
	cubo_u32 rtt = srtt_us > 0 ? srtt_us : (cubo_u32)USEC_PER_MSEC;

	cubo_memset(c, 0, sizeof(*c));
	cubo_set_probe_step(c, 0U);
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

static cubo_u32 cubo_update_cwnd(struct cubo_state *c,
				 const struct cubo_params *params,
				 const struct cubo_ack_in *in,
				 cubo_u32 now_ms, bool bw_contracted)
{
	cubo_u32 cwnd = in->cwnd;
	cubo_u32 acked = in->acked_sacked;
	cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
	cubo_u32 max_bw = cubo_minmax_get(&c->max_bw);

	if (in->ca_state == CUBO_CA_LOSS) {
		if (acked > 0U && cwnd < in->ssthresh)
			cwnd = cubo_min(cwnd + acked, in->ssthresh);
		return cwnd;
	}

	if (in->ca_state == CUBO_CA_RECOVERY || in->ca_state == CUBO_CA_CWR) {
		cubo_u32 target;
		bool queued_or_shrunk;

		if (c->phase == CUBO_PHASE_FAST_START) {
			target = max_bw == 0U ? (cwnd + acked) :
				((cubo_u32)(((cubo_u64)bdp *
					     params->startup_gain) >> CUBO_GAIN_SHIFT) + 4U);

			if (cwnd >= target)
				return cwnd;
			if (cubo_is_delay_flat(c, in->srtt_us))
				return cubo_min(cwnd + acked, target);
			return cubo_min(target,
					cubo_max(cwnd, in->packets_in_flight + acked));
		}

		target = cubo_max(in->ssthresh, CUBO_MIN_CWND);
		if (in->ssthresh >= CUBO_INFINITE_SSTHRESH) {
			/*
			 * Direct ECN / CWR entry in Linux TCP may not invoke
			 * icsk_ca_ops->ssthresh() when snd_ssthresh is still
			 * TCP_INFINITE_SSTHRESH. Bound target window cleanly!
			 */
			cubo_u32 base_win = c->saved_cwnd >= CUBO_MIN_CWND ?
				c->saved_cwnd : cwnd;
			cubo_u32 cong_keep = 100U - cubo_min(params->cong_loss_pct, 70U);

			target = cubo_max(CUBO_MIN_CWND,
				(cubo_u32)cubo_div_u64_u32(
					(cubo_u64)base_win * cong_keep, 100U));
		}
		queued_or_shrunk = bw_contracted || cubo_is_ack_queued(c, in);

		if (bw_contracted) {
			cubo_u32 cap = cubo_max(bdp, CUBO_MIN_CWND);

			target = cubo_min(target, cap);
			cwnd = cubo_min(cwnd, cap);
		} else if (cubo_is_short_rtt(c)) {
			/* Give retransmissions one BDP of flight plus burst room. */
			target = cubo_min(target, bdp + cubo_max(bdp >> 3, 4U));
		} else if (!queued_or_shrunk) {
			target = cubo_max(target, cubo_compute_target_cwnd(c, in));
		}

		if (cwnd > target && acked > 0U) {
			cubo_u32 gap = cwnd - target;
			cubo_u32 flight = cubo_max(in->packets_in_flight, 1U);
			cubo_u32 dec = cubo_max(1U,
				(cubo_u32)cubo_div_u64_u32(
					(cubo_u64)acked * (cubo_u64)gap, flight));

			cwnd = (cwnd > target + dec) ? (cwnd - dec) : target;
		} else if (!queued_or_shrunk && cwnd < target && acked > 0U) {
			cwnd = cubo_min(cwnd + acked, target);
		}
		return cwnd;
	}

	if (c->phase == CUBO_PHASE_REF_RTT) {
		cubo_run_ref_rtt(c, params, in, now_ms, &cwnd);
		return cwnd;
	}

	if (c->phase == CUBO_PHASE_FAST_START) {
		bool pipe_active;
		cubo_u32 target;

		if (acked == 0U)
			return cwnd;

		if (max_bw > 0U && bdp > CUBO_MIN_CWND &&
		    cubo_is_delay_flat(c, in->srtt_us) && cwnd < bdp)
			cwnd = bdp;

		pipe_active = !in->is_app_limited || in->is_cwnd_limited ||
			      in->packets_in_flight >= (cwnd >> 1);
		if (max_bw == 0U || (in->delivered <= 20U && pipe_active)) {
			target = pipe_active ? (cwnd + acked) : cwnd;
		} else {
			cubo_u32 gain_q8 = params->startup_gain;

			/*
			 * Taper FAST_START cwnd gain from 2.77x down to 2.0x on
			 * sub-2ms paths once queuing begins or flight is already >32 pkts,
			 * matching standard slow-start burst bounds on shallow switches.
			 */
			if (cubo_is_short_rtt(c) &&
			    (bdp >= 32U || !cubo_is_delay_flat(c, in->srtt_us)))
				gain_q8 = cubo_min(gain_q8, 512U);
			target = (cubo_u32)(((cubo_u64)bdp *
				gain_q8) >> CUBO_GAIN_SHIFT) + 4U;
		}
		if (cwnd < target)
			cwnd = cubo_min(cwnd + acked, target);
		return cwnd;
	}

	/*
	 * CUBO_PHASE_ACTIVE_PROBE cwnd tracking & RTO self-healing:
	 * Keep cwnd smoothly tracking target_rate's required flight
	 * (plus ACK aggregation headroom), and immediately self-heal
	 * to BDP if a tail-loss RTO reset cwnd on an unqueued pipe.
	 */
	{
		cubo_u32 target_cwnd = cubo_compute_target_cwnd(c, in);

		if (acked > 0U && max_bw > 0U && c->stall_rounds == 0U &&
		    cubo_is_delay_flat(c, in->srtt_us) && cwnd < bdp)
			cwnd = cubo_max(CUBO_MIN_CWND, bdp);

		if (acked > 0U &&
		    (in->is_cwnd_limited ||
		     (!in->is_app_limited && !in->is_rwnd_limited &&
		      in->packets_in_flight >= (cwnd >> 1)))) {
			if (cwnd < target_cwnd) {
				cwnd = cubo_min(cwnd + acked, target_cwnd);
			} else if (cwnd > target_cwnd +
				   ((c->cruise_lock || c->skim_active) ?
				    cubo_max(bdp >> 3, 4U) :
				    cubo_max(bdp >> 1, 8U))) {
				/* Trim stale excess cwnd gently so future bursts are bounded */
				cwnd -= cubo_min(acked, cwnd - target_cwnd);
			}
		} else if (in->is_rwnd_limited && cwnd > target_cwnd) {
			cwnd = target_cwnd;
		}
	}

	return cwnd;
}

void cubo_core_on_ack(struct cubo_state *c, const struct cubo_params *params,
		      const struct cubo_ack_in *in, struct cubo_ack_out *out)
{
	cubo_u32 now_ms = cubo_now_ms(in->now_us);
	cubo_u32 cwnd;
	bool bw_contracted;

	if (c->round_cnt == 0U && c->next_rtt_delivered == 0U)
		c->next_rtt_delivered = in->delivered;

	if (c->flat_loss_state != CUBO_FLAT_LOSS_IDLE &&
	    in->ca_state != CUBO_CA_CWR &&
	    (cubo_is_ack_queued(c, in) ||
	     (c->flat_loss_state == CUBO_FLAT_LOSS_COOLDOWN &&
	      (cubo_s32)(now_ms - c->flat_loss_until_ms) >= 0)))
		cubo_clear_flat_loss_trial(c);

	bw_contracted = cubo_update_measurements(c, params, in);

	if (c->flags & CUBO_FLAG_REF_RTT_ABORTED) {
		c->min_rtt_stamp_ms = now_ms;
		c->flags &= ~(cubo_u16)CUBO_FLAG_REF_RTT_ABORTED;
	}
	if (c->phase == CUBO_PHASE_REF_RTT && in->ca_state >= CUBO_CA_CWR) {
		cubo_reset_ref_rtt_state(c);
		c->saved_cwnd = in->cwnd;
		c->min_rtt_stamp_ms = now_ms;
	}

	if (c->phase == CUBO_PHASE_ACTIVE_PROBE && in->rs_rtt_us > 0)
		c->last_rtt_us = (cubo_u32)in->rs_rtt_us;

	cubo_update_min_rtt(c, params, in, now_ms);

	if ((c->flags & CUBO_FLAG_IDLE_RESTART) && in->acked_sacked > 0U)
		c->flags &= ~(cubo_u16)CUBO_FLAG_IDLE_RESTART;

	cubo_check_fast_start_done(c, params, in);

	if (c->phase == CUBO_PHASE_ACTIVE_PROBE) {
		if (!bw_contracted)
			cubo_advance_active_probe(c, params, in);
		if (in->rs_rtt_us > 0)
			c->last_rtt_us = (cubo_u32)in->rs_rtt_us;
	}

	cwnd = cubo_update_cwnd(c, params, in, now_ms, bw_contracted);
	if (in->cwnd_clamp > 0U)
		cwnd = cubo_clamp(cwnd, CUBO_MIN_CWND, in->cwnd_clamp);
	else
		cwnd = cubo_max(cwnd, CUBO_MIN_CWND);

	c->ca_state_prev = in->ca_state;
	if (in->ca_state < CUBO_CA_CWR)
		c->flags &= ~(cubo_u16)CUBO_FLAG_EPISODE_CUT;

	out->cwnd = cwnd;
	cubo_update_pacing_rate(c, params, in, cwnd, &out->pacing_rate);
	if (c->phase == CUBO_PHASE_ACTIVE_PROBE)
		c->prev_srtt_us = in->srtt_us;

	/* A lossy but unqueued path can stay in Recovery for many rounds.
	 * Probe from measured delivery, without raising the saved target or
	 * bypassing the congestion window. Re-evaluate on every ACK.
	 */
	if (!bw_contracted && c->phase == CUBO_PHASE_ACTIVE_PROBE &&
	    in->ca_state == CUBO_CA_RECOVERY && (c->flags & CUBO_FLAG_HAS_RTT) &&
	    in->rs_rtt_us > 0 && in->acked_sacked && !in->is_app_limited &&
	    !in->is_rwnd_limited && !c->stall_rounds && !cubo_is_ack_queued(c, in) &&
	    !cubo_is_short_rtt(c) && c->flat_loss_state < CUBO_FLAT_LOSS_PLATEAU) {
		cubo_u32 gain = cubo_min(params->probe_gain, CUBO_GAIN_UNIT + 32U);
		cubo_u64 rate = cubo_bw_to_rate_bps(cubo_minmax_get(&c->max_bw),
						   gain, in->max_pacing_rate);

		if (rate > out->pacing_rate)
			out->pacing_rate = rate;
	}
}

cubo_u32 cubo_core_ssthresh(struct cubo_state *c, const struct cubo_params *params,
			    cubo_u32 cwnd, cubo_u32 mss, cubo_u32 srtt_us,
			    cubo_u8 ca_state)
{
	cubo_u32 bdp = cubo_core_bdp_pkts(c, mss);
	cubo_u32 max_bw = cubo_minmax_get(&c->max_bw);
	cubo_u32 flat_keep = 100U - cubo_clamp(params->flat_loss_pct, 1U, 2U);
	cubo_u32 cong_keep = 100U - cubo_min(params->cong_loss_pct, 70U);
	bool delay_flat = ((c->flags & CUBO_FLAG_HAS_RTT) &&
			   c->min_rtt_us > 0U && srtt_us > 0U &&
			   c->stall_rounds == 0U &&
			   cubo_is_delay_flat(c, srtt_us));

	(void)ca_state;

	if (c->phase == CUBO_PHASE_REF_RTT) {
		cubo_reset_ref_rtt_state(c);
		c->saved_cwnd = cwnd;
		c->flags |= CUBO_FLAG_REF_RTT_ABORTED;
	}

	if (c->phase == CUBO_PHASE_FAST_START) {
		if (cubo_is_delay_flat(c, srtt_us))
			return cubo_max(CUBO_MIN_CWND, cubo_max(cwnd, bdp));
		return cubo_max(CUBO_MIN_CWND,
				(cubo_u32)cubo_div_u64_u32(
					(cubo_u64)cwnd * (cubo_u64)cong_keep, 100U));
	}

	if (delay_flat && c->flat_loss_state != CUBO_FLAT_LOSS_IDLE)
		return cubo_max(CUBO_MIN_CWND, cwnd);

	if (delay_flat && c->phase == CUBO_PHASE_ACTIVE_PROBE &&
	    cubo_is_short_rtt(c) && max_bw > 0U) {
		cubo_cancel_probe(c);
		c->target_rate = c->target_rate > 0U ?
			cubo_min(c->target_rate, max_bw) : max_bw;
		return cubo_max(CUBO_MIN_CWND, cwnd);
	}

	cubo_cancel_probe(c);
	if (!(c->flags & CUBO_FLAG_EPISODE_CUT) ||
	    (!delay_flat && c->flat_loss_state != CUBO_FLAT_LOSS_IDLE)) {
		cubo_u32 cur_rate = c->target_rate > 0U ? c->target_rate : max_bw;

		cubo_set_probe_step(c, 0U);

		if (delay_flat && c->phase == CUBO_PHASE_ACTIVE_PROBE) {
			c->pre_dip_rate = cur_rate;
			c->flat_loss_baseline = cubo_round_loss_bp(c);
			c->plateau_rounds = 0U;
			c->target_rate = (cubo_u32)cubo_max(1ULL,
				cubo_div_u64_u32((cubo_u64)cur_rate * flat_keep, 100U));
			c->flat_loss_state = CUBO_FLAT_LOSS_SKIP_PARTIAL;
			c->flags |= CUBO_FLAG_RECOVERING_DIP | CUBO_FLAG_HAS_FLAT_LOSS;
			c->clean_rounds = 0U;
		} else if (!delay_flat) {
			cubo_u32 anchor = (max_bw > 0U && max_bw < cur_rate) ?
				max_bw : cur_rate;

			c->target_rate = (cubo_u32)cubo_div_u64_u32(
				(cubo_u64)anchor * cong_keep, 100U);
			cubo_clear_flat_loss_trial(c);
			if (c->probe_rounds >= 2U && !cubo_is_short_rtt(c))
				c->flags |= CUBO_FLAG_CONTESTING;
			c->clean_rounds = 0U;
		}
		c->flags |= CUBO_FLAG_EPISODE_CUT;
	}

	if (delay_flat)
		return cubo_max(CUBO_MIN_CWND, cwnd);

	/*
	 * Avoid double cwnd cut when transitioning from an already-cut CWR
	 * episode into Recovery within the same congestion window.
	 */
	{
		cubo_u32 base_cwnd = ((c->flags & CUBO_FLAG_EPISODE_CUT) &&
				      c->ca_state_prev >= CUBO_CA_CWR &&
				      c->saved_cwnd > cwnd) ?
			c->saved_cwnd : cwnd;

		c->cruise_lock = 0U;
		c->skim_active = 0U;
		return cubo_max(CUBO_MIN_CWND,
				(cubo_u32)cubo_div_u64_u32(
					(cubo_u64)base_cwnd * (cubo_u64)cong_keep, 100U));
	}
}

void cubo_core_on_state_change(struct cubo_state *c, cubo_u8 new_state,
			       cubo_u32 cwnd)
{
	if (c->phase == CUBO_PHASE_REF_RTT && new_state >= CUBO_CA_CWR) {
		cubo_reset_ref_rtt_state(c);
		c->saved_cwnd = cwnd;
		c->flags |= CUBO_FLAG_REF_RTT_ABORTED;
	}
	if (new_state == CUBO_CA_LOSS) {
		if (c->ca_state_prev < CUBO_CA_CWR)
			c->saved_cwnd = cwnd;
		else
			c->saved_cwnd = cubo_max(c->saved_cwnd, cwnd);
	} else if (new_state == CUBO_CA_RECOVERY || new_state == CUBO_CA_CWR) {
		if (c->ca_state_prev < CUBO_CA_CWR)
			c->saved_cwnd = cwnd;
	} else if (new_state < CUBO_CA_CWR) {
		c->flags &= ~(cubo_u16)CUBO_FLAG_EPISODE_CUT;
	}
	c->ca_state_prev = new_state;
}

void cubo_core_on_tx_start(struct cubo_state *c, const struct cubo_params *params,
			   cubo_u8 is_app_limited, cubo_u32 mss,
			   cubo_u64 max_pacing_rate,
			   cubo_u64 current_pacing_rate,
			   cubo_u64 *pacing_rate_out)
{
	cubo_u32 bw_64;

	(void)mss;

	if (!is_app_limited)
		return;

	cubo_cancel_probe(c);
	c->flags |= CUBO_FLAG_IDLE_RESTART;
	bw_64 = cubo_minmax_get(&c->max_bw);
	if (c->phase == CUBO_PHASE_FAST_START) {
		if (pacing_rate_out) {
			cubo_u64 startup_rate = bw_64 > 0U ?
				cubo_bw_to_rate_bps(bw_64, params->startup_gain,
						    max_pacing_rate) : 0ULL;
			*pacing_rate_out = cubo_max(current_pacing_rate,
						    startup_rate);
		}
		return;
	}

	if (pacing_rate_out) {
		cubo_u32 rate_64 = c->target_rate > 0U ? c->target_rate : bw_64;

		if (rate_64 > 0U)
			*pacing_rate_out = cubo_bw_to_rate_bps(
				rate_64, CUBO_GAIN_UNIT, max_pacing_rate);
		else
			*pacing_rate_out = current_pacing_rate;
	}
}

cubo_u32 cubo_core_undo_cwnd(struct cubo_state *c, cubo_u32 cwnd,
			     cubo_u32 prior_cwnd)
{
	cubo_u32 restored;

	cubo_cancel_probe(c);
	/* Also undo any spurious loss rate cut */
	if (c->flags & CUBO_FLAG_RECOVERING_DIP) {
		c->target_rate = cubo_max(c->target_rate, c->pre_dip_rate);
		cubo_clear_flat_loss_trial(c);
	} else {
		cubo_u32 max_bw = cubo_minmax_get(&c->max_bw);
		if (max_bw > c->target_rate)
			c->target_rate = max_bw;
	}
	/*
	 * Only trust saved_cwnd up to a sane multiple of prior_cwnd when
	 * prior_cwnd is valid, preventing stale ancient saved_cwnd resurrection.
	 */
	restored = cubo_max(cwnd, prior_cwnd);
	if (c->saved_cwnd > restored) {
		if (prior_cwnd == 0U || c->saved_cwnd <= (prior_cwnd << 1))
			restored = c->saved_cwnd;
	}
	return restored;
}
