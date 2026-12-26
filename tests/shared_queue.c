// SPDX-License-Identifier: GPL-2.0-only
/* Deterministic fluid FIFO, one aggregate delivery event per propagation RTT.
 * Each packet is 10000 bits. Dropped packets re-enter the send budget first.
 */
#include "cubo_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned min(unsigned a, unsigned b)
{
	return a < b ? a : b;
}
static int compare(const void *x, const void *y)
{
	unsigned a = *(const unsigned *)x, b = *(const unsigned *)y;
	return (a > b) - (a < b);
}

enum scenario { STANDARD, DRIFT, PUBLIC_WAN };

static int run(unsigned initial, unsigned final, unsigned limit, unsigned loss,
	       enum scenario mode)
{
	int drift = mode == DRIFT;
	unsigned random_drops = 0, served = 0;
	cubo_u64 credit = 0;
	struct cubo_state s;
	struct cubo_input a = {.mss = 1250, .cwnd = 10};
	struct cubo_output o = {0};
	unsigned q = 0, peak = 0, pending = 0, retrans = 0, sent = 0, received = 0, service = 0;
	unsigned seed = 7, time = 0, change = 0, streak = 0, start = 0, scale = 0, exit = 0,
		 drops = 0;
	unsigned stamp[1300], total[1300], rtts[1300], part[5] = {0}, count = 0;
	struct {
		unsigned sent, retry, peak_tx, peak_q, delivered, rounds, loss_rounds, dropped;
	} segment[3] = {0};
	unsigned char *attempts = NULL;
	unsigned unique = 0, repeated = 0, violations = 0;
	int trace = initial < final && getenv("CUBO_TRACE");
	double floor12 = 10000;
	cubo_init(&s, &a);
	while (time < 60000) {
		unsigned ms = drift ? (time < 10000 ? 50 : 62) : 100;
		unsigned cap = time < 15000 ? initial : final;
		if (mode != PUBLIC_WAN && time >= 15000 && !change) {
			change = count;
			streak = 0;
		}
		unsigned slots = cap * ms / 10;
		unsigned budget = o.pacing_rate ? o.pacing_rate * ms / 1250000 : a.cwnd;
		/* Carry fractional packet credit only. A closed window cannot
		 * accumulate a backlog of whole packets for a later burst. */
		if (mode == PUBLIC_WAN && o.pacing_rate) {
			credit += o.pacing_rate * ms;
			budget = credit / 1250000;
			credit %= 1250000;
		}
		unsigned tx = min(budget, a.cwnd > q ? a.cwnd - q : 0);
		unsigned retry = min(tx, pending);
		unsigned queued = q;
		pending -= retry;
		retrans += retry;
		sent += tx;
		unsigned rx = min(q + tx, slots);
		unsigned lost = q + tx - rx > limit ? q + tx - rx - limit : 0;
		q = q + tx - rx - lost;
		if ((change || initial == final) && q > peak)
			peak = q;
		if (initial < final) {
			unsigned k = !change ? 0 : count - change < 5 ? 1 : 2;
			segment[k].sent += tx;
			segment[k].retry += retry;
			segment[k].delivered += rx;
			segment[k].rounds++;
			segment[k].loss_rounds += !!lost;
			segment[k].dropped += lost;
			if (tx > segment[k].peak_tx)
				segment[k].peak_tx = tx;
			if (q > segment[k].peak_q)
				segment[k].peak_q = q;
			violations += tx > budget || (tx && tx + queued > a.cwnd);
			/* No random loss here. Retry FIFO first, then new data.
			 * Track prior retries only for packets still pending. */
			if (lost || retry) {
				unsigned size = pending + retry + lost;
				unsigned char *buf = realloc(attempts, size);
				if (!buf)
					abort();
				attempts = buf;
				for (unsigned i = 0; i < retry; i++) {
					unique += attempts[i] == 0;
					repeated += attempts[i] == 1;
				}
				for (unsigned i = 0; i < lost; i++) {
					unsigned pos = tx - lost + i;
					attempts[pending + retry + i] =
						pos < retry ? min(2, attempts[pos] + 1) : 0;
				}
				memmove(attempts, attempts + retry, pending + lost);
			}
			if (trace)
				printf("ms=%u phase=%u step=%u B=%.2f comp=%u tx=%u retry=%u rx=%u lost=%u q=%u cwnd=%u\n",
				       time, s.phase, s.step + 1, o.bandwidth * 0.000512,
				       o.compensated, tx, retry, rx, lost, q, a.cwnd);
		}
		unsigned noise = 0;
		for (unsigned i = 0; i < rx && loss; i++) {
			seed = 1664525U * seed + 1013904223U;
			noise += seed % 100 < loss;
		}
		served += rx;
		random_drops += noise;
		rx -= noise;
		lost += noise;
		pending += lost;
		if (change || mode == PUBLIC_WAN)
			drops += lost;
		/* Split events spanning a segment boundary. */
		unsigned end = min(time + ms, 60000);
		unsigned edge = (time / 12000 + 1) * 12000;
		unsigned kept = rx * (end - time) / ms;
		unsigned first = rx * (min(edge, end) - time) / ms;
		part[time / 12000] += first;
		if (edge < end)
			part[edge / 12000] += kept - first;
		time += ms;
		received += rx;
		service += slots;
		a.now = time * 1000;
		a.rtt = ms * 1000 + (initial < final ? 0 : q * 10000 / cap);
		a.srtt = a.srtt ? (7 * a.srtt + a.rtt) / 8 : a.rtt;
		a.prior = a.delivered;
		a.delivered += rx;
		a.acked = a.sample = rx;
		a.lost = lost;
		a.inflight = q + rx;
		a.ack_span = ms * 1000;
		a.sample_lost = a.lost;
		a.pacing_rate = o.pacing_rate;
		if (mode != PUBLIC_WAN || rx || lost)
			cubo_on_ack(&s, &a, &o);
		a.cwnd = o.cwnd;
		if (initial > final && change && !exit &&
		    o.bandwidth * 512ULL < initial * 900000ULL)
			exit = count - change;
		streak = 10 * rx >= 9 * slots ? streak + 1 : 0;
		if (streak == 5) {
			if (!change && !start)
				start = count - 3;
			if (change && !scale)
				scale = count - change - 3;
		}
		stamp[count] = time;
		total[count] = received;
		rtts[count++] = a.srtt;
		if (time >= 12000) {
			unsigned k = 0;
			while (stamp[k] <= time - 12000)
				k++;
			double before = k ? total[k - 1] : 0;
			unsigned t = k ? stamp[k - 1] : 0;
			before += (total[k] - before) * (time - 12000 - t) / (stamp[k] - t);
			double rate = (received - before) / 1200;
			if (rate < floor12)
				floor12 = rate;
		}
	}
	free(attempts);
	if (initial < final) {
		for (unsigned k = 0; k < 3; k++)
			printf("scale segment=%s retry=%u/%u rx=%u dropped=%u loss_rounds=%u/%u peak_Mbps=%.1f peak_q=%u\n",
			       k == 0 ? "before" : k == 1 ? "first5" : "later",
			       segment[k].retry, segment[k].sent, segment[k].delivered,
			       segment[k].dropped,
			       segment[k].loss_rounds, segment[k].rounds,
			       segment[k].peak_tx / 10.0, segment[k].peak_q);
		printf("scale repeated=%u unique_retried=%u pending=%u budget_violations=%u\n",
		       repeated, unique, pending, violations);
	}
	qsort(rtts, count, sizeof(*rtts), compare);
	double rate = received * 10.0 / time, overhead = 100.0 * retrans / sent;
	/* exit counts completed rounds before the boundary ACK. */
	if (mode == PUBLIC_WAN) {
		/* BENCHMARK stability and packet accounting. No throughput target
		 * is specified for these bandwidth/loss pairs. */
		int pass = sent == received + drops + q && drops == retrans + pending &&
			   received + random_drops == served;
		unsigned best = 0, sum = 0;
		for (unsigned i = 0; i < 5; i++) {
			if (!part[i] || 2 * part[i] <= best)
				pass = 0;
			if (part[i] > best)
				best = part[i];
			sum += part[i];
		}
		if (sum != received)
			pass = 0;
		printf("%s WAN stability cap=%u loss=%u%% measured=%.2f%% Mbps=%.3f "
		       "util=%.3f%% retrans=%u/%u %.2f%% fifo_drops=%u peak=%u "
		       "srtt_us=%u/%u/%u inflation=%.2f/%.2f/%.2f start90_rtt=",
		       pass ? "PASS" : "FAIL", initial, loss,
		       served ? 100.0 * random_drops / served : 0, rate,
		       100.0 * received / service, retrans, sent, overhead,
		       drops - random_drops, peak, rtts[count / 2], rtts[count * 95 / 100],
		       rtts[count * 99 / 100], rtts[count / 2] / 100000.0,
		       rtts[count * 95 / 100] / 100000.0, rtts[count * 99 / 100] / 100000.0);
		if (start)
			printf("%u", start);
		else
			printf("unreached");
		printf(" segments=");
		for (unsigned i = 0; i < 5; i++)
			printf(" %.3f", part[i] / 1200.0);
		puts("");
		return !pass;
	}
	int pass = initial < final   ? (start && start <= 8 && scale && scale <= 10)
		   : initial > final ? (exit && exit <= 2 && overhead <= 20)
		   : drift	     ? floor12 >= 75
				     : rate >= 85 && part[4] * 10 >= part[0] * 8;
	if (initial < final && (violations || overhead >= 5 ||
				sent != received + retrans + pending + q))
		pass = 0;
	for (unsigned i = 1; i < 5; i++)
		if (initial == final && part[i] * 2 < part[i - 1])
			pass = 0;
	printf("%s %u->%u fifo=%u loss=%u%% drift=%d Mbps=%.2f util=%.1f%% "
	       "start/scale=%u/%u RTT exit_rounds=%u ack_event=%u drops=%u peak=%u "
	       "retrans=%u/%u %.2f%% "
	       "srtt_us=%u/%u/%u min12=%.2f segments=",
	       pass ? "PASS" : "FAIL", initial, final, limit, loss, drift, rate,
	       100.0 * received / service, start, scale, exit, exit ? exit + 1 : 0, drops, peak,
	       retrans, sent, overhead, rtts[count / 2], rtts[count * 95 / 100],
	       rtts[count * 99 / 100], floor12);
	for (unsigned i = 0; i < 5; i++)
		printf(" %.2f", part[i] / 1200.0);
	puts("");
	return !pass;
}

static int public_wan(void)
{
	static const struct {
		unsigned mbps, loss;
	} cases[] = {{50, 10}, {100, 15}, {200, 1}, {300, 20}, {500, 30}, {1000, 50}};
	int fail = 0;
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		unsigned cap = cases[i].mbps;
		/* 100 ms at 10,000 bits/packet gives 10 packets per Mbps. */
		fail |= run(cap, cap, cap * 10, cases[i].loss, PUBLIC_WAN);
	}
	return fail;
}

static double cbrt_approx(double x)
{
	double y = x > 1.0 ? x : 1.0;
	for (int i = 0; i < 16; i++)
		y = (2.0 * y + x / (y * y)) / 3.0;
	return y;
}

/* Shallow-queue (0.25 BDP) shared bottleneck competition: CUBIC starts first (10 s)
 * to fill the pipe, then Cubo joins for 50 s (BENCHMARK T10 staggered start). */
static int compete_cubic(void)
{
	const unsigned cap = 100, ms = 100, limit = 250, slots = cap * ms / 10;
	struct cubo_state s;
	struct cubo_input a = {.mss = 1250, .cwnd = 10};
	struct cubo_output o = {0};
	unsigned q_cubo = 0, q_cubic = 0, pending_cubo = 0;
	unsigned rx_cubo_tot = 0, rx_cubic_tot = 0, sent_cubo = 0, sent_cubic = 0;
	unsigned cubic_cwnd = 10, cubic_ssthresh = 0x7fffffffU;
	double cubic_wmax = 0.0, cubic_epoch_s = 0.0, cubic_k = 0.0;
	int cubo_started = 0;
	for (unsigned time = 0; time < 60000; time += ms) {
		if (time == 10000) {
			a.now = time * 1000;
			cubo_init(&s, &a);
			cubo_started = 1;
		}
		unsigned tx_cubo = 0;
		if (cubo_started) {
			unsigned budget_cubo = o.pacing_rate ? o.pacing_rate * ms / 1250000 : a.cwnd;
			tx_cubo = min(budget_cubo, a.cwnd > q_cubo ? a.cwnd - q_cubo : 0);
			unsigned retry = min(tx_cubo, pending_cubo);
			pending_cubo -= retry;
			sent_cubo += tx_cubo;
		}
		unsigned tx_cubic = cubic_cwnd > q_cubic ? cubic_cwnd - q_cubic : 0;
		sent_cubic += tx_cubic;
		unsigned tot_in = q_cubo + tx_cubo + q_cubic + tx_cubic;
		unsigned tot_rx = min(tot_in, slots);
		unsigned tot_rem = tot_in - tot_rx;
		unsigned tot_drop = tot_rem > limit ? tot_rem - limit : 0;
		unsigned share_cubo = tot_in ? (unsigned)(((cubo_u64)(q_cubo + tx_cubo) * tot_rx + tot_in / 2) / tot_in) : 0;
		if (share_cubo > tot_rx)
			share_cubo = tot_rx;
		unsigned share_cubic = tot_rx - share_cubo;
		unsigned tx_tot = tx_cubo + tx_cubic;
		unsigned drop_cubo = tx_tot ?
				     (unsigned)(((cubo_u64)tx_cubo * tot_drop + tx_tot / 2) / tx_tot) : 0;
		if (drop_cubo > tot_drop)
			drop_cubo = tot_drop;
		unsigned drop_cubic = tot_drop - drop_cubo;
		unsigned avail_cubo = q_cubo + tx_cubo - share_cubo;
		if (drop_cubo > avail_cubo) {
			drop_cubic += drop_cubo - avail_cubo;
			drop_cubo = avail_cubo;
		}
		unsigned avail_cubic = q_cubic + tx_cubic - share_cubic;
		if (drop_cubic > avail_cubic) {
			drop_cubo += drop_cubic - avail_cubic;
			drop_cubic = avail_cubic;
		}
		q_cubo = avail_cubo - drop_cubo;
		q_cubic = avail_cubic - drop_cubic;
		if (cubo_started) {
			pending_cubo += drop_cubo;
			rx_cubo_tot += share_cubo;
			rx_cubic_tot += share_cubic;
			unsigned rtt_us = ms * 1000 + (q_cubo + q_cubic) * 10000 / cap;
			a.now = (time + ms) * 1000;
			a.rtt = rtt_us;
			a.srtt = a.srtt ? (7 * a.srtt + a.rtt) / 8 : a.rtt;
			a.prior = a.delivered;
			a.delivered += share_cubo;
			a.acked = a.sample = share_cubo;
			a.lost = drop_cubo;
			a.inflight = q_cubo + share_cubo;
			a.ack_span = ms * 1000;
			a.sample_lost = drop_cubo;
			a.pacing_rate = o.pacing_rate;
			cubo_on_ack(&s, &a, &o);
			a.cwnd = o.cwnd;
		}
		/* Simplified RFC 8312 CUBIC (beta=0.7, C=0.4). */
		double now_s = (time + ms) / 1000.0;
		if (drop_cubic) {
			cubic_wmax = cubic_cwnd < cubic_wmax ? cubic_cwnd * 0.85 : cubic_cwnd;
			cubic_cwnd = (unsigned)(cubic_cwnd * 0.7);
			if (cubic_cwnd < 4)
				cubic_cwnd = 4;
			cubic_ssthresh = cubic_cwnd;
			cubic_epoch_s = now_s;
			cubic_k = cbrt_approx(cubic_wmax * 0.3 / 0.4);
		} else if (cubic_cwnd < cubic_ssthresh) {
			cubic_cwnd += share_cubic;
		} else {
			double t = now_s - cubic_epoch_s + 0.1;
			double d = t - cubic_k;
			double target = 0.4 * d * d * d + cubic_wmax;
			double w_reno = cubic_cwnd + 1.0;
			if (target < w_reno)
				target = w_reno;
			cubic_cwnd = target > cubic_cwnd ? (unsigned)target : cubic_cwnd + 1;
		}
	}
	double mbps_cubo = rx_cubo_tot * 10.0 / 50000.0;
	double mbps_cubic = rx_cubic_tot * 10.0 / 50000.0;
	/* FLOW.md section 6 gate: Cubo >= 45 Mbps and not locked by soft_policer.
	 * Note: CUBIC share is also printed for fairness visibility (BENCHMARK T10/T12). */
	int pass = mbps_cubo >= 45.0 && !(s.flags & 64);
	printf("%s shallow compete (0.25 BDP, 100 Mbps, 50s overlap): cubo=%.2f Mbps cubic=%.2f Mbps soft=%u sent=%u/%u\n",
	       pass ? "PASS" : "FAIL", mbps_cubo, mbps_cubic, !!(s.flags & 64), sent_cubo, sent_cubic);
	return !pass;
}

int main(int argc, char **argv)
{
	if (argc == 2 && !strcmp(argv[1], "--wan"))
		return public_wan();
	if (argc != 1)
		return 2;
	int fail = run(96, 260, 400, 0, 0);
	fail |= run(260, 100, 100, 0, 0);
	fail |= run(260, 100, 400, 0, 0);
	for (unsigned i = 1; i <= 5; i += 2)
		fail |= run(100, 100, 1000, i, 0);
	fail |= run(100, 100, 400, 0, DRIFT);
	fail |= compete_cubic();
	return fail | public_wan();
}
