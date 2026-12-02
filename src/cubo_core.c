/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * cubo_core.c - Core fixed-point state machine for the cubo congestion control
 *
 * Design overview:
 *   1. STARTUP  : BBR-style exponential opening (pacing_gain = 2.885x) that
 *                 tolerates isolated random loss while measuring bottleneck BW
 *                 and propagation min_rtt. Exits on 3-round bandwidth plateau
 *                 or genuine queue-backed congestion loss.
 *   2. DRAIN    : Brief drain (0.50x pacing) to flush startup queue down to ~1 BDP
 *                 without cutting cwnd below BDP.
 *   3. CRUISE   : Steady-state paced CUBIC (RFC 9438 curve + fast convergence +
 *                 TCP friendliness) anchored at BDP with:
 *                 - Smooth pacing headroom (+6.25% when queue is low) so CUBIC
 *                   probing reaches wire capacity without micro-burst drops.
 *                 - BDP floor protection on non-queued random loss.
 *                 - BDP catchup when path bandwidth increases.
 *                 - Optional soft delay brake to curb multi-100ms bufferbloat.
 *   4. PROBE_RTT: Lightweight periodic min_rtt refresh (0.75x pacing, >= BDP/2
 *                 inflight) triggered only when standing queue is present.
 */
#include "cubo_core.h"

static inline cubo_u32 cubo_now_ms(cubo_u64 now_us)
{
	cubo_u32 ms = (cubo_u32)cubo_div_u64_u32(now_us, (cubo_u32)USEC_PER_MSEC);
	/* Reserve 0 as sentinel for unset epoch_start_ms */
	return ms ? ms : 1U;
}

static inline bool cubo_after_u32(cubo_u32 a, cubo_u32 b)
{
	return (cubo_s32)(b - a) < 0;
}

cubo_u32 cubo_cbrt64(cubo_u64 x)
{
	cubo_u64 lo, hi, ans = 0;
	cubo_u32 bits = 0;
	cubo_u64 tmp = x;

	if (x == 0)
		return 0;

	while (tmp > 0) {
		bits++;
		tmp >>= 1;
	}

	lo = 1ULL << ((bits - 1U) / 3U);
	hi = 1ULL << ((bits + 2U) / 3U);
	if (hi > 2642245ULL)
		hi = 2642245ULL;
	if (lo > hi)
		lo = hi;

	while (lo <= hi) {
		cubo_u64 mid = lo + ((hi - lo) >> 1);
		cubo_u64 cube = mid * mid * mid;

		if (cube == x)
			return (cubo_u32)mid;
		if (cube < x) {
			ans = mid;
			lo = mid + 1ULL;
		} else {
			if (mid == 0)
				break;
			hi = mid - 1ULL;
		}
	}

	return (cubo_u32)ans;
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

static cubo_u64 cubo_bw_to_rate_bps(cubo_u32 bw_64bps, cubo_u32 gain_q8,
				    cubo_u64 max_pacing_rate)
{
	cubo_u64 bps = ((cubo_u64)bw_64bps) << CUBO_BW_SHIFT;
	cubo_u64 rate;

	/* Guard against u64 overflow if bw_64bps is enormous */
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

cubo_u64 cubo_core_bw_bps(const struct cubo_state *c)
{
	return ((cubo_u64)cubo_minmax_get(&c->bw)) << CUBO_BW_SHIFT;
}

cubo_u32 cubo_core_bdp_pkts(const struct cubo_state *c, cubo_u32 mss)
{
	cubo_u32 bw_64 = cubo_minmax_get(&c->bw);
	cubo_u32 safe_mss = cubo_safe_mss(mss);
	cubo_u64 bps;
	cubo_u64 bdp_bytes;
	cubo_u64 pkts;

	if (bw_64 == 0 || c->min_rtt_us == 0)
		return 4U;

	bps = ((cubo_u64)bw_64) << CUBO_BW_SHIFT;
	if (bps <= (~0ULL / (cubo_u64)c->min_rtt_us)) {
		bdp_bytes = cubo_div_u64(bps * (cubo_u64)c->min_rtt_us,
					 (cubo_u64)USEC_PER_SEC);
	} else {
		bdp_bytes = cubo_div_u64(bps, (cubo_u64)USEC_PER_SEC) *
			    (cubo_u64)c->min_rtt_us;
	}

	pkts = cubo_div_u64_u32(bdp_bytes + safe_mss - 1ULL, safe_mss);
	if (pkts < 2ULL)
		return 2U;
	if (pkts > (cubo_u64)U32_MAX)
		return U32_MAX;
	return (cubo_u32)pkts;
}

static bool cubo_is_queue_low(const struct cubo_state *c, cubo_u32 srtt_us)
{
	cubo_u32 thresh_us;

	if (!(c->flags & CUBO_FLAG_HAS_RTT) || c->min_rtt_us == 0 || srtt_us == 0)
		return true;
	thresh_us = (c->min_rtt_us * 5U) / 4U;
	if (srtt_us <= thresh_us)
		return true;
	/*
	 * After a transient queue burst drains, EWMA srtt takes several RTTs
	 * to decay; trust the instantaneous RTT sample in CRUISE while srtt falls.
	 */
	if (c->mode == CUBO_CRUISE &&
	    c->last_rtt_us > 0 && c->last_rtt_us <= thresh_us &&
	    c->prev_srtt_us > 0 && srtt_us <= c->prev_srtt_us)
		return true;
	return false;
}

static bool cubo_is_ack_queued(const struct cubo_state *c,
			       const struct cubo_ack_in *in)
{
	if (!cubo_is_queue_low(c, in->srtt_us))
		return true;
	if ((c->flags & CUBO_FLAG_HAS_RTT) && c->min_rtt_us > 0 &&
	    in->rs_rtt_us > 0 &&
	    (cubo_u32)in->rs_rtt_us > ((c->min_rtt_us * 5U) / 4U))
		return true;
	return false;
}

static bool cubo_is_delay_braked(const struct cubo_state *c,
				 const struct cubo_params *params,
				 cubo_u32 srtt_us)
{
	cubo_u64 thresh_us;

	if (params->delay_brake_pct == 0 || !(c->flags & CUBO_FLAG_HAS_RTT) ||
	    c->min_rtt_us == 0 || srtt_us <= c->min_rtt_us)
		return false;

	thresh_us = cubo_div_u64_u32((cubo_u64)c->min_rtt_us *
				     (cubo_u64)params->delay_brake_pct, 100U);
	if ((cubo_u64)srtt_us <= thresh_us)
		return false;

	return (srtt_us - c->min_rtt_us) > CUBO_DELAY_BRAKE_MIN_QUEUE_US;
}

cubo_u32 cubo_core_pacing_gain_q8(const struct cubo_state *c,
				  const struct cubo_params *params,
				  cubo_u32 srtt_us)
{
	switch (c->mode) {
	case CUBO_STARTUP:
		return params->startup_gain;
	case CUBO_DRAIN:
		return CUBO_DRAIN_GAIN;
	case CUBO_PROBE_RTT:
		return CUBO_PROBE_RTT_GAIN;
	case CUBO_CRUISE:
	default:
		if (c->ca_state_prev >= CUBO_CA_CWR &&
		    !cubo_is_queue_low(c, srtt_us))
			return CUBO_RECOVERY_GAIN;
		if (cubo_is_delay_braked(c, params, srtt_us))
			return CUBO_STEADY_GAIN;
		if (cubo_is_queue_low(c, srtt_us) &&
		    c->bw_drop_cnt == 0U &&
		    c->ca_state_prev != CUBO_CA_LOSS)
			return params->probe_gain;
		return CUBO_STEADY_GAIN;
	}
}

cubo_u32 cubo_core_cwnd_gain_q8(const struct cubo_state *c,
				const struct cubo_params *params)
{
	switch (c->mode) {
	case CUBO_STARTUP:
		return params->startup_gain;
	case CUBO_DRAIN:
		return CUBO_GAIN_UNIT;
	case CUBO_PROBE_RTT:
		return CUBO_GAIN_UNIT / 2U;
	case CUBO_CRUISE:
	default:
		return CUBO_GAIN_UNIT;
	}
}

static void cubo_enter_cruise(struct cubo_state *c, cubo_u32 cwnd, cubo_u32 mss)
{
	cubo_u32 bdp = cubo_core_bdp_pkts(c, mss);
	cubo_u32 anchor = cubo_max(cwnd, bdp);

	c->mode = CUBO_CRUISE;
	c->epoch_start_ms = 0;
	c->ack_cnt = 0;
	c->last_rtt_us = 0;
	c->prev_srtt_us = 0;
	c->round_bw_hi = 0;
	c->bw_drop_cnt = 0;
	c->tcp_cwnd = anchor;
	if (c->last_max_cwnd < anchor)
		c->last_max_cwnd = anchor;
}

static void cubo_enter_drain(struct cubo_state *c, cubo_u32 cwnd,
			     cubo_u32 mss, cubo_u32 srtt_us, cubo_u32 now_ms)
{
	cubo_u32 bdp = cubo_core_bdp_pkts(c, mss);
	cubo_u32 drain_ms = srtt_us > 0 ?
		cubo_max(10U, ((srtt_us / 1000U) * CUBO_MAX_DRAIN_ROUNDS)) : 50U;

	c->mode = CUBO_DRAIN;
	c->probe_rtt_done_ms = now_ms + drain_ms;
	if (c->last_max_cwnd == 0)
		c->last_max_cwnd = cubo_max(bdp, cwnd);
}

static bool cubo_update_bw_and_round(struct cubo_state *c,
				     const struct cubo_ack_in *in)
{
	cubo_u32 mss = cubo_safe_mss(in->mss);
	cubo_u32 cur_bw = cubo_minmax_get(&c->bw);
	cubo_u64 delivered_bytes;
	cubo_u64 bw_sample;
	bool bw_contracted = false;

	c->flags &= (cubo_u8)~CUBO_FLAG_ROUND_START;

	/* Packet-timed round detection */
	if ((cubo_s32)(in->prior_delivered - c->next_rtt_delivered) >= 0) {
		c->next_rtt_delivered = in->delivered;
		c->round_cnt++;
		c->flags |= CUBO_FLAG_ROUND_START;

		/* Detect sustained non-loss bandwidth contraction in CRUISE */
		if (c->mode == CUBO_CRUISE && !in->is_app_limited &&
		    in->cwnd >= ((cubo_core_bdp_pkts(c, mss) * 4U) / 5U) &&
		    c->round_bw_hi > 0U && cur_bw > 0U) {
			if (c->round_bw_hi < ((cur_bw * 3U) / 4U)) {
				c->bw_drop_cnt++;
				if (c->bw_drop_cnt >= 3U) {
					cur_bw = cubo_minmax_reset(&c->bw,
								   c->round_cnt,
								   c->round_bw_hi);
					c->bw_drop_cnt = 0U;
					bw_contracted = true;
				}
			} else {
				c->bw_drop_cnt = 0U;
			}
		}
		if (c->mode >= CUBO_CRUISE)
			c->round_bw_hi = 0U;
		if (c->mode != CUBO_STARTUP) {
			c->round_delivered = 0U;
			c->round_losses = 0U;
		}
	}

	/* Accumulate per-round delivery/loss telemetry */
	if (in->rs_delivered > 0) {
		cubo_u32 d = (cubo_u32)c->round_delivered + in->rs_delivered;
		c->round_delivered = (cubo_u16)cubo_min(d, (cubo_u32)U16_MAX);
	}
	if (in->rs_losses > 0) {
		cubo_u32 l = (cubo_u32)c->round_losses + (cubo_u32)in->rs_losses;
		c->round_losses = (cubo_u16)cubo_min(l, (cubo_u32)U16_MAX);
	}

	if (in->rs_delivered == 0 || in->rs_interval_us <= 0)
		return bw_contracted;

	delivered_bytes = (cubo_u64)in->rs_delivered * (cubo_u64)mss;
	bw_sample = cubo_div_u64_u32(delivered_bytes * CUBO_BW_USEC_NUM,
				     (cubo_u32)in->rs_interval_us);
	if (bw_sample == 0 && delivered_bytes > 0)
		bw_sample = 1ULL;
	if (bw_sample > (cubo_u64)U32_MAX)
		bw_sample = (cubo_u64)U32_MAX;

	if (c->mode >= CUBO_CRUISE && !in->is_app_limited) {
		if ((cubo_u32)bw_sample > c->round_bw_hi)
			c->round_bw_hi = (cubo_u32)bw_sample;

		/*
		 * If heavy queue-backed congestion loss (>= 5% and >= 4 pkts)
		 * occurs alongside a large delivery rate drop (< 70% of filter),
		 * reset stale BtlBw immediately instead of waiting 10 rounds.
		 */
		if (cur_bw > 0U &&
		    cubo_is_ack_queued(c, in) &&
		    (cubo_u32)bw_sample < ((cur_bw * 7U) / 10U) &&
		    ((in->rs_losses >= 4 &&
		      (cubo_u32)in->rs_losses * 100U >=
		      cubo_max(in->rs_delivered, 1U) * 5U) ||
		     (c->round_losses >= 4U &&
		      c->round_delivered >= 20U &&
		      (cubo_u32)c->round_losses * 100U >=
		      (cubo_u32)c->round_delivered * 5U))) {
			cubo_minmax_reset(&c->bw, c->round_cnt,
					  (cubo_u32)bw_sample);
			c->bw_drop_cnt = 0U;
			return true;
		}
	}

	/* Ignore app-limited samples unless they establish a higher delivery rate */
	if (!in->is_app_limited || (cubo_u32)bw_sample >= cur_bw) {
		cubo_minmax_running_max(&c->bw, CUBO_BW_WIN_ROUNDS,
					c->round_cnt, (cubo_u32)bw_sample);
	}

	return bw_contracted;
}

static void cubo_update_min_rtt(struct cubo_state *c,
				const struct cubo_params *params,
				const struct cubo_ack_in *in,
				cubo_u32 now_ms)
{
	cubo_u32 srtt = in->srtt_us;
	bool expired = false;

	if (c->flags & CUBO_FLAG_HAS_RTT) {
		cubo_s32 age = (cubo_s32)(now_ms - c->min_rtt_stamp_ms);
		expired = age >= (cubo_s32)params->probe_rtt_interval_ms;
	}

	if (in->rs_rtt_us > 0) {
		cubo_u32 rtt = (cubo_u32)in->rs_rtt_us;

		if (!(c->flags & CUBO_FLAG_HAS_RTT) || rtt <= c->min_rtt_us) {
			c->min_rtt_us = rtt;
			c->min_rtt_stamp_ms = now_ms;
			c->flags |= CUBO_FLAG_HAS_RTT;
			return;
		}

		/*
		 * If min_rtt expired and current RTT is already near the old min,
		 * gently refresh the filter without disrupting CRUISE throughput.
		 */
		if (c->mode != CUBO_PROBE_RTT &&
		    expired && rtt <= ((c->min_rtt_us * 5U) / 4U)) {
			c->min_rtt_us = rtt;
			c->min_rtt_stamp_ms = now_ms;
			return;
		}
	} else if (!(c->flags & CUBO_FLAG_HAS_RTT) && srtt > 0) {
		c->min_rtt_us = srtt;
		c->min_rtt_stamp_ms = now_ms;
		c->flags |= CUBO_FLAG_HAS_RTT;
		return;
	}

	/*
	 * Trigger lightweight PROBE_RTT only if min_rtt is stale AND standing
	 * queue delay looks meaningfully elevated.
	 */
	if (expired && c->mode == CUBO_CRUISE &&
	    in->ca_state < CUBO_CA_CWR &&
	    !(c->flags & CUBO_FLAG_IDLE_RESTART) &&
	    srtt > ((c->min_rtt_us * 5U) / 4U)) {
		c->saved_cwnd = in->cwnd;
		c->mode = CUBO_PROBE_RTT;
		c->flags &= (cubo_u8)~(CUBO_FLAG_PROBE_RTT_ARMED |
				       CUBO_FLAG_PROBE_RTT_DRAINED |
				       CUBO_FLAG_PROBE_RTT_ABORTED);
		c->probe_rtt_done_ms = now_ms + 1000U; /* Max drain wait fallback */
		c->probe_rtt_min_us = 0U;
	}
}

static void cubo_check_startup_done(struct cubo_state *c,
				    const struct cubo_ack_in *in,
				    cubo_u32 now_ms)
{
	cubo_u32 cur_bw;
	bool heavy_loss;
	bool severe_queue;

	if (c->mode != CUBO_STARTUP || !(c->flags & CUBO_FLAG_ROUND_START))
		return;

	cur_bw = cubo_minmax_get(&c->bw);

	/* Heavy loss (>=5% in round with >=4 lost pkts) + elevated queue */
	heavy_loss = c->round_losses >= 4U &&
		     ((cubo_u32)c->round_losses * 100U >=
		      (cubo_u32)cubo_max(c->round_delivered, (cubo_u16)1U) * 5U) &&
		     !cubo_is_queue_low(c, in->srtt_us);

	/* Sustained queue explosion (>= 2.5x min_rtt) after initial rounds */
	severe_queue = c->round_cnt >= 4U &&
		       (c->flags & CUBO_FLAG_HAS_RTT) &&
		       c->min_rtt_us > 0 &&
		       in->srtt_us > ((c->min_rtt_us * 5U) / 2U) &&
		       (in->srtt_us - c->min_rtt_us) > CUBO_DELAY_BRAKE_MIN_QUEUE_US;

	/* Check 25% bandwidth plateau rule (BBR full_bw check) */
	if (cur_bw > 0 && !in->is_app_limited) {
		cubo_u64 thresh = ((cubo_u64)c->full_bw * 5ULL) >> 2;

		if ((cubo_u64)cur_bw >= thresh) {
			c->full_bw = cur_bw;
			c->full_bw_cnt = 0;
		} else {
			c->full_bw_cnt++;
			if (c->full_bw_cnt >= CUBO_FULL_BW_ROUNDS)
				c->flags |= CUBO_FLAG_FULL_BW_REACHED;
		}
	}

	c->round_delivered = 0;
	c->round_losses = 0;

	if ((c->flags & CUBO_FLAG_FULL_BW_REACHED) || heavy_loss || severe_queue) {
		cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);

		if (heavy_loss)
			c->last_max_cwnd = cubo_max(bdp,
						    (in->cwnd * CUBO_BETA_CUBIC) >> 10);
		else
			c->last_max_cwnd = cubo_max(bdp, in->cwnd);

		cubo_enter_drain(c, in->cwnd, in->mss, in->srtt_us, now_ms);
	}
}

static void cubo_check_drain_done(struct cubo_state *c,
				  const struct cubo_ack_in *in,
				  cubo_u32 now_ms,
				  cubo_u32 *cwnd_inout)
{
	cubo_u32 bdp;
	bool timed_out;

	if (c->mode != CUBO_DRAIN)
		return;

	bdp = cubo_core_bdp_pkts(c, in->mss);
	timed_out = (cubo_s32)(now_ms - c->probe_rtt_done_ms) >= 0;

	if (in->packets_in_flight <= bdp || timed_out) {
		cubo_u32 anchor = cubo_max(bdp, 4U);

		if (timed_out && in->packets_in_flight > anchor)
			anchor = cubo_min(*cwnd_inout, in->packets_in_flight);
		*cwnd_inout = anchor;
		cubo_enter_cruise(c, anchor, in->mss);
	}
}

static void cubo_reset_probe_rtt_state(struct cubo_state *c)
{
	c->mode = CUBO_CRUISE;
	c->flags &= (cubo_u8)~(CUBO_FLAG_PROBE_RTT_ARMED |
			       CUBO_FLAG_PROBE_RTT_DRAINED);
	c->last_rtt_us = 0U;
	c->prev_srtt_us = 0U;
	c->epoch_start_ms = 0;
}

static void cubo_check_probe_rtt_done(struct cubo_state *c,
				      const struct cubo_params *params,
				      const struct cubo_ack_in *in,
				      cubo_u32 now_ms,
				      cubo_u32 *cwnd_inout)
{
	cubo_u32 bdp;
	cubo_u32 probe_target;
	cubo_u32 rtt_ms;

	if (c->mode != CUBO_PROBE_RTT)
		return;

	bdp = cubo_core_bdp_pkts(c, in->mss);
	probe_target = cubo_max(4U, bdp / 2U);

	if (in->packets_in_flight <= probe_target)
		c->flags |= CUBO_FLAG_PROBE_RTT_DRAINED;

	/*
	 * Record the lowest valid RTT observed only after inflight has
	 * drained down to probe_target so permanent path RTT increases can
	 * safely establish a new baseline without locking onto queued delay.
	 */
	if ((c->flags & CUBO_FLAG_PROBE_RTT_DRAINED) && in->rs_rtt_us > 0) {
		cubo_u32 rtt = (cubo_u32)in->rs_rtt_us;

		if (c->probe_rtt_min_us == 0U || rtt < c->probe_rtt_min_us)
			c->probe_rtt_min_us = rtt;
	}

	if (!(c->flags & CUBO_FLAG_PROBE_RTT_ARMED)) {
		bool drain_timed_out = (cubo_s32)(now_ms - c->probe_rtt_done_ms) >= 0;

		if ((c->flags & CUBO_FLAG_PROBE_RTT_DRAINED) || drain_timed_out) {
			rtt_ms = in->srtt_us > 0 ? (in->srtt_us + 999U) / 1000U : 10U;
			c->probe_rtt_done_ms = now_ms +
				cubo_max(params->probe_rtt_duration_ms, rtt_ms);
			c->flags |= CUBO_FLAG_PROBE_RTT_ARMED;
		}
		/* Step down gently toward probe_target */
		*cwnd_inout = cubo_max(probe_target,
				       cubo_min(*cwnd_inout,
						in->packets_in_flight + in->acked_sacked));
		return;
	}

	if ((cubo_s32)(now_ms - c->probe_rtt_done_ms) >= 0) {
		if ((c->flags & CUBO_FLAG_PROBE_RTT_DRAINED) &&
		    c->probe_rtt_min_us > 0U) {
			c->min_rtt_us = c->probe_rtt_min_us;
			c->flags |= CUBO_FLAG_HAS_RTT;
		} else if (in->rs_rtt_us > 0 && (cubo_u32)in->rs_rtt_us < c->min_rtt_us) {
			c->min_rtt_us = (cubo_u32)in->rs_rtt_us;
		}
		c->min_rtt_stamp_ms = now_ms;
		cubo_reset_probe_rtt_state(c);
		*cwnd_inout = cubo_max(*cwnd_inout, c->saved_cwnd);
	} else {
		*cwnd_inout = probe_target;
	}
}

static cubo_u32 cubo_cubic_update(struct cubo_state *c,
				  const struct cubo_params *params,
				  const struct cubo_ack_in *in,
				  cubo_u32 now_ms)
{
	cubo_u32 cwnd = in->cwnd;
	cubo_u32 acked = cubo_max(in->acked_sacked, 1U);
	cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
	cubo_u64 elapsed_ms;
	cubo_u64 rtt_us;
	cubo_u64 t_ticks;
	cubo_u64 offs;
	cubo_u64 cube;
	cubo_u64 delta;
	cubo_u32 bic_target;
	cubo_u32 target;
	cubo_u32 cnt;

	c->ack_cnt += acked;

	if (c->epoch_start_ms == 0) {
		c->epoch_start_ms = now_ms;
		c->ack_cnt = acked;
		c->tcp_cwnd = cwnd;

		if (c->last_max_cwnd <= cwnd) {
			c->bic_K = 0;
			c->bic_origin_point = cwnd;
		} else {
			cubo_u64 diff = (cubo_u64)(c->last_max_cwnd - cwnd);
			cubo_u64 cube_factor = (1ULL << 40) / (cubo_u64)CUBO_C_CUBIC;

			c->bic_K = cubo_cbrt64(cube_factor * diff);
			c->bic_origin_point = c->last_max_cwnd;
		}
	}

	elapsed_ms = (cubo_u64)(cubo_u32)(now_ms - c->epoch_start_ms);
	rtt_us = (c->flags & CUBO_FLAG_HAS_RTT) ? (cubo_u64)c->min_rtt_us :
		 (cubo_u64)in->srtt_us;
	/* t_ticks in 1/1024 sec, looking ahead by ~1 RTT as in RFC 9438 */
	t_ticks = cubo_div_u64((elapsed_ms * 1000ULL + rtt_us) << CUBO_HZ_SHIFT,
			       1000000ULL);

	if (t_ticks < (cubo_u64)c->bic_K)
		offs = (cubo_u64)c->bic_K - t_ticks;
	else
		offs = t_ticks - (cubo_u64)c->bic_K;

	if (offs > 1048576ULL)
		offs = 1048576ULL;

	cube = (offs * offs * offs) >> 20;
	delta = (cube * (cubo_u64)CUBO_C_CUBIC) >> 20;

	if (t_ticks < (cubo_u64)c->bic_K) {
		bic_target = (cubo_u64)c->bic_origin_point > delta ?
			(cubo_u32)((cubo_u64)c->bic_origin_point - delta) : 1U;
	} else {
		cubo_u64 sum = (cubo_u64)c->bic_origin_point + delta;
		bic_target = sum > (cubo_u64)U32_MAX ? U32_MAX : (cubo_u32)sum;
	}

	target = bic_target;

	/* Synergy: if BDP rose above current cwnd and pipe isn't queued, catch up */
	if (cwnd < bdp && cubo_is_queue_low(c, in->srtt_us))
		target = cubo_max(target, bdp);

	if (target > cwnd)
		cnt = cubo_max(cwnd / (target - cwnd), 2U);
	else
		cnt = 100U * cubo_max(cwnd, 1U);

	/* RFC 9438 TCP-friendliness: ensure Reno-equivalent minimum growth */
	if (params->tcp_friendliness) {
		cubo_u32 reno_delta = cubo_max((cwnd * 15U) >> 3, 1U);

		while (c->ack_cnt >= reno_delta) {
			c->ack_cnt -= reno_delta;
			c->tcp_cwnd++;
		}
		if (c->tcp_cwnd > cwnd) {
			cubo_u32 max_cnt = cubo_max(cwnd / (c->tcp_cwnd - cwnd), 2U);
			if (cnt > max_cnt)
				cnt = max_cnt;
		}
	}

	/* Soft delay brake: avoid runaway multi-100ms bufferbloat when pipe is full */
	if (cubo_is_delay_braked(c, params, in->srtt_us))
		cnt = cubo_max(cnt, 4U * cubo_max(cwnd, 1U));

	return cnt;
}

static void cubo_advance_cwnd_cnt(cubo_u32 *cwnd, cubo_u32 *cwnd_cnt,
				  cubo_u32 acked, cubo_u32 cnt)
{
	cubo_u32 total;
	cubo_u32 inc;

	if (cnt == 0)
		cnt = 1U;

	/* Discard oversized remainder accumulated under a much larger prior cnt */
	if (*cwnd_cnt >= cnt)
		*cwnd_cnt = 0U;

	total = *cwnd_cnt + acked;
	if (total >= cnt) {
		inc = cubo_min(total / cnt, acked);
		*cwnd += inc;
		*cwnd_cnt = total % cnt;
	} else {
		*cwnd_cnt = total;
	}
}

static void cubo_update_pacing_rate(const struct cubo_state *c,
				    const struct cubo_params *params,
				    const struct cubo_ack_in *in,
				    cubo_u32 new_cwnd,
				    cubo_u64 *pacing_out)
{
	cubo_u32 bw_64 = cubo_minmax_get(&c->bw);
	cubo_u32 gain = cubo_core_pacing_gain_q8(c, params, in->srtt_us);
	cubo_u32 ref_rtt = in->srtt_us > 0 ? in->srtt_us :
			   ((c->flags & CUBO_FLAG_HAS_RTT) ? c->min_rtt_us :
			    (cubo_u32)USEC_PER_MSEC);
	cubo_u64 bw_rate = cubo_bw_to_rate_bps(bw_64, gain, in->max_pacing_rate);
	cubo_u64 cwnd_rate = cubo_cwnd_to_rate_bps(new_cwnd, in->mss, ref_rtt,
						   gain, in->max_pacing_rate);
	cubo_u64 rate;

	switch (c->mode) {
	case CUBO_STARTUP:
		rate = cubo_max(bw_rate, cwnd_rate);
		if (in->current_pacing_rate > rate)
			rate = in->current_pacing_rate;
		break;
	case CUBO_DRAIN:
	case CUBO_PROBE_RTT:
		rate = bw_rate > 0 ? bw_rate : cwnd_rate;
		break;
	case CUBO_CRUISE:
	default:
		/*
		 * Allow CUBIC probing to open pacing rate gradually when queue
		 * is low and no recent loss/contraction occurred, capped at
		 * 1.25x BtlBw so excess post-shrink cwnd cannot burst the pipe.
		 */
		if (in->ca_state == CUBO_CA_LOSS ||
		    (in->ca_state >= CUBO_CA_CWR && cubo_is_ack_queued(c, in))) {
			rate = bw_rate > 0 ?
				cubo_min(bw_rate, cwnd_rate) : cwnd_rate;
		} else if (bw_rate > 0 &&
			   (c->bw_drop_cnt > 0U ||
			    (cubo_is_ack_queued(c, in) &&
			     new_cwnd > 2U * cubo_core_bdp_pkts(c, in->mss)))) {
			rate = bw_rate;
		} else {
			rate = cubo_max(bw_rate, cwnd_rate);
			if (bw_rate > 0) {
				cubo_u64 ceiling = (bw_rate * 5ULL) >> 2;
				if (rate > ceiling)
					rate = ceiling;
			}
		}
		break;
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
	c->mode = CUBO_STARTUP;
	c->min_rtt_stamp_ms = cubo_now_ms(now_us);
	if (srtt_us > 0) {
		c->min_rtt_us = srtt_us;
		c->flags |= CUBO_FLAG_HAS_RTT;
	}
	c->saved_cwnd = cwnd;
	c->tcp_cwnd = cwnd;

	if (init_pacing_rate_out) {
		*init_pacing_rate_out = cubo_cwnd_to_rate_bps(
			cubo_max(cwnd, 2U), mss, rtt,
			params->startup_gain, max_pacing_rate);
	}
}

void cubo_core_on_ack(struct cubo_state *c, const struct cubo_params *params,
		      const struct cubo_ack_in *in, struct cubo_ack_out *out)
{
	cubo_u32 now_ms = cubo_now_ms(in->now_us);
	cubo_u32 cwnd = in->cwnd;
	cubo_u32 cwnd_cnt = in->cwnd_cnt;
	cubo_u32 acked = in->acked_sacked;
	bool bw_contracted;

	/* Initialize round tracking lazily on first ACK */
	if (c->round_cnt == 0 && c->next_rtt_delivered == 0)
		c->next_rtt_delivered = in->delivered;

	bw_contracted = cubo_update_bw_and_round(c, in);

	/*
	 * If PROBE_RTT was aborted by loss/CWR/ECN (either via on_state_change
	 * or directly on this ACK), exit PROBE_RTT before updating min_rtt or
	 * handling recovery so stale saved_cwnd is never restored afterwards.
	 */
	if (c->flags & CUBO_FLAG_PROBE_RTT_ABORTED) {
		c->min_rtt_stamp_ms = now_ms;
		c->flags &= (cubo_u8)~CUBO_FLAG_PROBE_RTT_ABORTED;
	}
	if (c->mode == CUBO_PROBE_RTT && in->ca_state >= CUBO_CA_CWR) {
		cubo_reset_probe_rtt_state(c);
		c->saved_cwnd = cwnd;
		c->min_rtt_stamp_ms = now_ms;
	}

	if (c->mode == CUBO_CRUISE && in->rs_rtt_us > 0)
		c->last_rtt_us = (cubo_u32)in->rs_rtt_us;

	cubo_update_min_rtt(c, params, in, now_ms);

	/* Clear idle-restart marker and reset CUBIC epoch cleanly */
	if ((c->flags & CUBO_FLAG_IDLE_RESTART) && acked > 0) {
		c->flags &= (cubo_u8)~CUBO_FLAG_IDLE_RESTART;
		if (c->mode == CUBO_CRUISE && c->epoch_start_ms != 0) {
			c->last_max_cwnd = cubo_max(c->last_max_cwnd, cwnd);
			c->epoch_start_ms = 0;
		}
	}

	if (c->mode == CUBO_STARTUP) {
		cubo_check_startup_done(c, in, now_ms);
	} else if (c->mode == CUBO_DRAIN) {
		cubo_check_drain_done(c, in, now_ms, &cwnd);
	}

	/* Handle cwnd update according to TCP CA state and cubo mode */
	if (in->ca_state == CUBO_CA_LOSS) {
		/* RTO recovery: Slow Start up to snd_ssthresh */
		if (acked > 0 && cwnd < in->ssthresh)
			cwnd = cubo_min(cwnd + acked, in->ssthresh);
	} else if (in->ca_state == CUBO_CA_RECOVERY ||
		   in->ca_state == CUBO_CA_CWR) {
		if (c->mode == CUBO_STARTUP) {
			/*
			 * During STARTUP, isolated random loss with low queue should
			 * not stall pipe opening; use packet conservation only when
			 * queuing delay is elevated.
			 */
			cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
			cubo_u32 target = (cubo_u32)(((cubo_u64)bdp *
				params->startup_gain) >> CUBO_GAIN_SHIFT) + 4U;
			if (cubo_minmax_get(&c->bw) == 0)
				target = cwnd + acked;
			if (cubo_is_queue_low(c, in->srtt_us)) {
				if (cwnd < target)
					cwnd = cubo_min(cwnd + acked, target);
			} else if (cwnd < target) {
				cwnd = cubo_min(target,
						cubo_max(cwnd, in->packets_in_flight + acked));
			}
		} else {
			/*
			 * Smooth PRR-style proportional drain toward snd_ssthresh.
			 * If bottleneck bandwidth contracted well below cwnd,
			 * re-anchor target and W_max at new BDP to avoid repeated
			 * shallow-buffer tail drops.
			 */
			cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
			cubo_u32 target = cubo_max(in->ssthresh, CUBO_MIN_CWND);
			cubo_u32 floor_cap = bdp + (bdp >> 2) + 4U;
			bool queued_or_shrunk = bw_contracted ||
						cubo_is_ack_queued(c, in);

			if (bw_contracted && c->mode == CUBO_CRUISE) {
				cubo_u32 cap = cubo_max(bdp, 4U);

				cwnd_cnt = 0U;
				target = cubo_min(target, cap);
				cwnd = cubo_min(cwnd, cap);
				c->last_max_cwnd = cap;
				c->tcp_cwnd = cap;
				c->epoch_start_ms = 0;
			} else if (c->last_max_cwnd > 0U &&
				   target > c->last_max_cwnd &&
				   (cubo_is_ack_queued(c, in) ||
				    cwnd > c->last_max_cwnd)) {
				target = cubo_max(c->last_max_cwnd, 2U);
			}

			if (!queued_or_shrunk && in->ca_state != CUBO_CA_LOSS &&
			    c->mode == CUBO_CRUISE && bdp > 2U &&
			    target < floor_cap)
				target = floor_cap;

			if (cwnd > target && acked > 0) {
				cubo_u32 gap = cwnd - target;
				cubo_u32 flight = cubo_max(in->packets_in_flight, 1U);
				cubo_u32 dec = (cubo_u32)cubo_div_u64_u32(
					(cubo_u64)acked * (cubo_u64)gap, flight);
				cwnd_cnt = 0U;
				if (dec == 0)
					dec = 1U;
				cwnd = (cwnd > target + dec) ? (cwnd - dec) : target;
			} else if (c->mode == CUBO_CRUISE &&
				   !queued_or_shrunk &&
				   in->ca_state != CUBO_CA_LOSS &&
				   acked > 0 &&
				   (in->is_cwnd_limited || !in->is_app_limited)) {
				/* Keep probing along CUBIC curve during non-queued SACK repair */
				cubo_u32 cnt = cubo_cubic_update(c, params, in, now_ms);
				cubo_advance_cwnd_cnt(&cwnd, &cwnd_cnt, acked, cnt);
			} else {
				cwnd_cnt = 0U;
			}
		}
	} else if (c->mode == CUBO_PROBE_RTT) {
		cubo_check_probe_rtt_done(c, params, in, now_ms, &cwnd);
	} else if (c->mode == CUBO_STARTUP) {
		if (acked > 0) {
			cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
			cubo_u32 target;

			if (cubo_minmax_get(&c->bw) > 0U &&
			    bdp > CUBO_MIN_CWND &&
			    cubo_is_queue_low(c, in->srtt_us) &&
			    cwnd < bdp)
				cwnd = bdp;

			if (cubo_minmax_get(&c->bw) == 0 ||
			    (in->delivered <= 20U &&
			     (!in->is_app_limited || in->is_cwnd_limited ||
			      in->packets_in_flight >= (cwnd >> 1)))) {
				target = (!in->is_app_limited ||
					  in->is_cwnd_limited ||
					  in->packets_in_flight >= (cwnd >> 1)) ?
					(cwnd + acked) : cwnd;
			} else {
				target = (cubo_u32)(((cubo_u64)bdp *
					params->startup_gain) >> CUBO_GAIN_SHIFT) + 4U;
			}
			if (cwnd < target)
				cwnd = cubo_min(cwnd + acked, target);
		}
	} else if (c->mode == CUBO_DRAIN) {
		/* Keep cwnd bounded smoothly around BDP during brief DRAIN */
		cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
		cwnd = cubo_max(cwnd, cubo_max(bdp, CUBO_MIN_CWND));
	} else {
		/*
		 * CUBO_CRUISE native BDP self-healing & paced CUBIC probing:
		 * If a tail-loss RTO or kernel reset crushed cwnd far below
		 * measured pipe capacity while queuing delay is low, pacing
		 * makes it safe to immediately re-anchor at 1.0 * BDP
		 * instead of stalling in a low-cwnd RTO spiral.
		 */
		cubo_u32 bdp = cubo_core_bdp_pkts(c, in->mss);
		cubo_u32 heal_floor = cubo_max(CUBO_MIN_CWND, bdp);
		cubo_u32 cong_ceil = cubo_min(in->ssthresh,
					      cubo_max(bdp, CUBO_MIN_CWND));

		if (acked > 0 &&
		    cubo_minmax_get(&c->bw) > 0U &&
		    c->bw_drop_cnt == 0U &&
		    cubo_is_queue_low(c, in->srtt_us) &&
		    cwnd < heal_floor) {
			cwnd = heal_floor;
			cwnd_cnt = 0U;
			c->epoch_start_ms = 0;
		} else if (acked > 0 &&
			   in->ssthresh < CUBO_INFINITE_SSTHRESH &&
			   cwnd < cong_ceil &&
			   (in->is_cwnd_limited || !in->is_app_limited)) {
			cwnd = cubo_min(cwnd + acked, cong_ceil);
			cwnd_cnt = 0U;
			c->epoch_start_ms = 0;
		} else if (acked > 0 && (in->is_cwnd_limited || !in->is_app_limited)) {
			bool fresh_epoch = (c->epoch_start_ms == 0);
			cubo_u32 cnt = cubo_cubic_update(c, params, in, now_ms);

			if (fresh_epoch)
				cwnd_cnt = 0U;
			cubo_advance_cwnd_cnt(&cwnd, &cwnd_cnt, acked, cnt);
		}
	}

	/* Clamp cwnd safely (>= 4 segments preserves 3-SACK fast recovery) */
	if (in->cwnd_clamp > 0)
		cwnd = cubo_clamp(cwnd, CUBO_MIN_CWND, in->cwnd_clamp);
	else
		cwnd = cubo_max(cwnd, CUBO_MIN_CWND);

	if (c->mode == CUBO_CRUISE) {
		if (in->rs_rtt_us > 0)
			c->last_rtt_us = (cubo_u32)in->rs_rtt_us;
		c->prev_srtt_us = in->srtt_us;
	}
	c->ca_state_prev = in->ca_state;
	if (in->ca_state < CUBO_CA_CWR)
		c->flags &= (cubo_u8)~CUBO_FLAG_CONG_REDUCED;

	out->cwnd = cwnd;
	out->cwnd_cnt = cwnd_cnt;
	cubo_update_pacing_rate(c, params, in, cwnd, &out->pacing_rate);
}

cubo_u32 cubo_core_ssthresh(struct cubo_state *c, const struct cubo_params *params,
			    cubo_u32 cwnd, cubo_u32 mss, cubo_u32 srtt_us,
			    cubo_u8 ca_state)
{
	cubo_u32 bdp = cubo_core_bdp_pkts(c, mss);
	cubo_u32 cubic_ss;
	cubo_u32 bdp_floor;
	bool queue_low = ((c->flags & CUBO_FLAG_HAS_RTT) &&
			  c->min_rtt_us > 0 &&
			  c->bw_drop_cnt == 0U &&
			  cubo_is_queue_low(c, srtt_us));

	(void)ca_state;
	if (c->mode == CUBO_STARTUP) {
		/*
		 * Mild isolated loss during STARTUP should not crush the pipe
		 * before startup completes; leave heavy-loss exit to round logic.
		 */
		if (cubo_is_queue_low(c, srtt_us))
			return cubo_max(CUBO_MIN_CWND, cubo_max(cwnd, bdp));
	}

	/* Update CUBIC W_max once per congestion episode; preserve curve on non-queued drops */
	if (!(c->flags & CUBO_FLAG_CONG_REDUCED)) {
		if (!queue_low) {
			if (params->fast_convergence && cwnd < c->last_max_cwnd) {
				c->last_max_cwnd = (cwnd * (CUBO_BETA_SCALE + CUBO_BETA_CUBIC)) /
						   (2U * CUBO_BETA_SCALE);
			} else {
				c->last_max_cwnd = cwnd;
			}
			c->epoch_start_ms = 0;
		} else {
			cubo_u32 anchor = (bdp > CUBO_MIN_CWND) ? bdp : cwnd;
			if (c->last_max_cwnd < anchor)
				c->last_max_cwnd = anchor;
		}
		c->flags |= CUBO_FLAG_CONG_REDUCED;
	}

	cubic_ss = cubo_max(CUBO_MIN_CWND,
			    (cwnd * CUBO_BETA_CUBIC) / CUBO_BETA_SCALE);

	/*
	 * BDP+headroom floor on non-queued loss: prevents random wireless/WAN
	 * packet loss from collapsing cwnd/BtlBw in a downward spiral.
	 */
	if (queue_low && bdp > CUBO_MIN_CWND) {
		cubo_u32 bdp_headroom = bdp + (bdp >> 2) + 4U;
		bdp_floor = cubo_min(cwnd, bdp_headroom);
		return cubo_max(cubic_ss, cubo_max(CUBO_MIN_CWND, bdp_floor));
	}

	return cubic_ss;
}

void cubo_core_on_state_change(struct cubo_state *c, cubo_u8 new_state,
			       cubo_u32 cwnd)
{
	if (c->mode == CUBO_PROBE_RTT && new_state >= CUBO_CA_CWR) {
		cubo_reset_probe_rtt_state(c);
		c->saved_cwnd = cwnd;
		c->flags |= CUBO_FLAG_PROBE_RTT_ABORTED;
	}
	if (new_state == CUBO_CA_LOSS) {
		c->epoch_start_ms = 0;
		c->saved_cwnd = cubo_max(c->saved_cwnd, cwnd);
	} else if (new_state == CUBO_CA_RECOVERY || new_state == CUBO_CA_CWR) {
		if (c->ca_state_prev < CUBO_CA_CWR)
			c->saved_cwnd = cwnd;
	} else if (new_state < CUBO_CA_CWR) {
		if (c->ca_state_prev >= CUBO_CA_CWR &&
		    c->mode == CUBO_CRUISE &&
		    cwnd < c->saved_cwnd)
			c->epoch_start_ms = 0;
		c->flags &= (cubo_u8)~CUBO_FLAG_CONG_REDUCED;
	}
	c->ca_state_prev = new_state;
}

void cubo_core_on_tx_start(struct cubo_state *c, cubo_u8 is_app_limited,
			   cubo_u32 mss, cubo_u64 max_pacing_rate,
			   cubo_u64 current_pacing_rate,
			   cubo_u64 *pacing_rate_out)
{
	cubo_u32 bw_64;

	if (!is_app_limited)
		return;

	c->flags |= CUBO_FLAG_IDLE_RESTART;
	bw_64 = cubo_minmax_get(&c->bw);
	if (c->mode == CUBO_STARTUP) {
		if (pacing_rate_out) {
			cubo_u64 startup_rate = bw_64 > 0 ?
				cubo_bw_to_rate_bps(bw_64, CUBO_STARTUP_GAIN,
						     max_pacing_rate) : 0ULL;
			*pacing_rate_out = cubo_max(current_pacing_rate,
						    startup_rate);
		}
		(void)mss;
		return;
	}
	if (c->mode == CUBO_DRAIN) {
		if (pacing_rate_out)
			*pacing_rate_out = current_pacing_rate;
		(void)mss;
		return;
	}
	if (bw_64 > 0 && pacing_rate_out) {
		cubo_u64 rate = cubo_bw_to_rate_bps(bw_64, CUBO_GAIN_UNIT,
						     max_pacing_rate);
		if (rate > 0)
			*pacing_rate_out = rate;
	} else if (pacing_rate_out) {
		*pacing_rate_out = current_pacing_rate;
	}
	(void)mss;
}

cubo_u32 cubo_core_undo_cwnd(struct cubo_state *c, cubo_u32 cwnd,
			     cubo_u32 prior_cwnd)
{
	cubo_u32 restored = cubo_max(cwnd, cubo_max(prior_cwnd, c->saved_cwnd));

	return cubo_max(restored, c->last_max_cwnd);
}
