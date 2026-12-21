// SPDX-License-Identifier: GPL-2.0-only
// Independent FIFO with a competing ProbeBW gain cycle, not Linux BBR.
// Units: us, MSS-sized packets, B/s. Loss consumes a transmission slot.
// There is always data to send. Every successful send earns one delivery.
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <vector>

extern "C" {
#include "cubo_core.h"
}

namespace {
constexpr int mss = 1250, rtt = 40000, duration = 60000000, slice = duration / 5;
constexpr int service = 100; // 100 Mbps
constexpr unsigned init_rate = 6250000; // competitor starts at 50 Mbps

struct Packet {
	long ack, sent, last_delivery, first;
	unsigned prior, seq;
	int owner;
	bool lost;
};

// Preserve the original replay order on both libc++ and libstdc++.
// Equal ACK times stay below their parent. When removing the root,
// promote the left child on ties before reinserting the last packet.
class Events {
	std::vector<Packet> heap;

	void insert(size_t i, Packet pkt)
	{
		while (i && heap[(i - 1) / 2].ack > pkt.ack) {
			heap[i] = heap[(i - 1) / 2];
			i = (i - 1) / 2;
		}
		heap[i] = pkt;
	}

public:
	bool empty() const { return heap.empty(); }
	Packet top() const { return heap.front(); }

	void push(Packet pkt)
	{
		heap.push_back(pkt);
		insert(heap.size() - 1, pkt);
	}

	void pop()
	{
		size_t i = 0;
		while (2 * i + 1 < heap.size()) {
			size_t child = 2 * i + 1;
			if (child + 1 < heap.size() && heap[child + 1].ack < heap[child].ack)
				++child;
			heap[i] = heap[child];
			i = child;
		}
		if (i != heap.size() - 1)
			insert(i, heap.back());
		heap.pop_back();
	}
};

struct Flow {
	long next = 0, first = 0, last = 0;
	unsigned sent = 0, flight = 0, delivered = 0, lost = 0, recovery_end = 0;
	unsigned cwnd = 10, threshold = CUBO_INFINITE_SSTHRESH;
	int srtt = rtt, peak = rtt;
	cubo_u64 pace = 0;
	std::array<unsigned, 5> segments{};

	void feedback(const Packet &pkt, long now)
	{
		--flight;
		if (pkt.lost) {
			++lost;
			return;
		}
		++delivered;
		last = now;
		first = pkt.sent;
		srtt = (7 * srtt + now - pkt.sent) / 8;
		peak = std::max(peak, srtt);
		++segments[now / slice];
	}

	double mbps() const { return delivered * (8.0 * mss) / duration; }
	double mbps(int n) const { return segments[n] * (8.0 * mss) / slice; }
};

struct Peer {
	cubo_minmax filter{};
	unsigned round = 0, mark = 0, phase;

	explicit Peer(unsigned offset) : phase(offset) {
		cubo_minmax_reset(&filter, 0, init_rate);
	}

	void update(Flow &f, const Packet &pkt, long interval)
	{
		const unsigned gain[] = {125, 75, 100, 100, 100, 100, 100, 100};

		if (pkt.lost)
			return;
		if (pkt.prior >= mark) {
			mark = f.delivered;
			++round;
		}
		unsigned sample = mss * 1000000ULL * (f.delivered - pkt.prior) / interval;
		unsigned bw = cubo_minmax_running_max(&filter, 10, round, sample);
		f.cwnd = std::max(4u, bw * 2 / 31250);
		f.pace = std::max(1u, bw * gain[(round + phase) % 8] / 100);
	}
};

struct Sender {
	cubo_state c{};
	cubo_params p{};
	unsigned probes = 0, refreshes = 0;

	explicit Sender(Flow &f) {
		cubo_params_init_defaults(&p);
		cubo_core_init(&c, 0, rtt, f.cwnd, mss, 0, &p, &f.pace);
	}

	void update(Flow &f, const Packet &pkt, long interval)
	{
		if (pkt.lost && !f.recovery_end) {
			f.threshold = cubo_core_ssthresh(&c, &p, f.cwnd, mss, f.srtt, CUBO_CA_OPEN);
			f.recovery_end = f.sent;
			cubo_core_on_state_change(&c, CUBO_CA_RECOVERY, f.cwnd);
		} else if (!pkt.lost && f.recovery_end && pkt.seq >= f.recovery_end) {
			f.recovery_end = 0;
			cubo_core_on_state_change(&c, CUBO_CA_OPEN, f.cwnd);
		}
		cubo_ack_in a{};
		cubo_ack_out out{};
		a.now_us = pkt.ack;
		a.current_pacing_rate = f.pace;
		a.delivered = f.delivered;
		a.prior_delivered = pkt.prior;
		a.rs_delivered = pkt.lost ? 0 : f.delivered - pkt.prior;
		a.rs_interval_us = pkt.lost ? -1 : interval;
		a.rs_rtt_us = pkt.lost ? -1 : pkt.ack - pkt.sent;
		a.rs_losses = pkt.lost;
		a.acked_sacked = !pkt.lost;
		a.srtt_us = f.srtt;
		a.mss = mss;
		a.cwnd = f.cwnd;
		a.ssthresh = f.threshold;
		a.packets_in_flight = f.flight;
		a.ca_state = f.recovery_end ? CUBO_CA_RECOVERY : CUBO_CA_OPEN;
		a.is_cwnd_limited = f.flight + 1 >= f.cwnd;
		bool probing = c.flags & CUBO_FLAG_PROBE_ACTIVE;
		bool refreshing = c.phase == CUBO_PHASE_REF_RTT;
		cubo_core_on_ack(&c, &p, &a, &out);
		f.cwnd = out.cwnd;
		f.pace = out.pacing_rate;
		probes += !probing && (c.flags & CUBO_FLAG_PROBE_ACTIVE);
		refreshes += !refreshing && c.phase == CUBO_PHASE_REF_RTT;
	}
};

struct Result {
	Flow flows[2];
	unsigned probes, refreshes, min_rtt;
	std::array<unsigned, duration / rtt> ticks{};
};

Result simulate(unsigned seed, unsigned phase, int buffer, unsigned loss, bool shared, bool expand = false)
{
	Result result{};
	auto &flows = result.flows;
	Sender sender(flows[0]);
	Peer peer(phase);
	flows[1].next = shared ? 0 : duration;
	flows[1].cwnd = 400;
	flows[1].pace = init_rate;
	Events events;
	long now = 0, free_at = 0;
	for (;;) {
		long time = events.empty() ? duration : events.top().ack;
		int owner = -1;
		for (int k = 0; k < 2; ++k) {
			auto &f = flows[k];
			long tx = std::max(f.next, now);
			if (f.flight < f.cwnd && tx < time) {
				time = tx;
				owner = k;
			}
		}
		now = time;
		if (now >= duration)
			break;
		if (owner >= 0) {
			auto &f = flows[owner];
			if (!f.flight)
				f.first = f.last = now;
			long cost = expand && now >= slice ? service / 2 : service;
			bool lost = free_at > now + cost * buffer;
			if (!lost) {
				free_at = std::max(free_at, now) + cost;
				seed = seed * 1664525u + 1013904223u;
				lost = seed % 10000 < loss;
			}
			long ack = lost ? now + f.srtt + 3 * service : free_at + rtt;
			events.push({ack, now, f.last, f.first, f.delivered, ++f.sent, owner, lost});
			++f.flight;
			long gap = (mss * 1000000ULL + f.pace / 2) / f.pace;
			f.next = now + std::max(1L, gap);
			continue;
		}
		auto pkt = events.top();
		events.pop();
		auto &f = flows[pkt.owner];
		f.feedback(pkt, now);
		if (!pkt.owner && !pkt.lost)
			++result.ticks[now / rtt];
		long interval = std::max(pkt.sent - pkt.first, now - pkt.last_delivery);
		if (pkt.owner)
			peer.update(f, pkt, interval);
		else
			sender.update(f, pkt, interval);
	}
	result.probes = sender.probes;
	result.refreshes = sender.refreshes;
	result.min_rtt = sender.c.min_rtt_us;
	return result;
}

void report(int buffer, unsigned loss, bool shared, int id, const Result &res)
{
	std::printf("%d %u %d %d", buffer, loss, shared ? 0 : duration, id);
	for (const auto &f : res.flows) {
		std::printf(" %.3f %u %d", f.mbps(), f.lost, f.peak);
		for (int i = 0; i < 5; ++i)
			std::printf(" %.2f", f.mbps(i));
	}
	std::printf(" %u %u %u\n", res.probes, res.refreshes, res.min_rtt);
}

int sustained(const Result &res, int first, int last, unsigned target)
{
	int consecutive = 0;
	for (int i = first; i < last; ++i) {
		consecutive = res.ticks[i] >= target ? consecutive + 1 : 0;
		if (consecutive == 5)
			return i - first - 3; // first qualifying RTT, one-based
	}
	return 0;
}

int failures;

void check(bool ok, const char *name, int id, const char *metric)
{
	if (!ok) {
		std::fprintf(stderr, "FAIL %s case=%d %s\n", name, id, metric);
		++failures;
	}
}

void expansion()
{
	auto res = simulate(1, 0, 40, 0, false, true);
	int startup = sustained(res, 0, slice / rtt, 360);
	int growth = sustained(res, slice / rtt, duration / rtt, 720);

	std::printf("100->200 Mbps startup=%d expansion=%d RTT lost=%u peak=%d min=%u\n",
		    startup, growth, res.flows[0].lost, res.flows[0].peak, res.min_rtt);
	check(startup > 0 && startup <= 11, "startup", 0, "5 consecutive RTTs >= 90%");
	check(growth > 0 && growth <= 21, "expansion", 0, "5 consecutive RTTs >= 90%");
	check(res.flows[0].lost <= 863 && res.flows[0].peak <= 44100 &&
	      res.min_rtt == rtt, "expansion", 0, "drops / RTT");
}

struct Limits {
	const char *name;
	int buffer;
	unsigned loss;
	bool shared;
	int count;
	double min_rate, min_slice, min_peer, peer_slice;
	double avg_rate, avg_peer;
	unsigned max_drops;
	double avg_drops;
};

// The first eight groups pair seed i+1 with phase i. The last group crosses
// four random streams with all eight phases. Drop budgets include both flows.
constexpr Limits groups[] = {
	// name          queue loss  peer   n   per-run floors         mean floors     drops
	{"solo",           40,   0, false, 8, 99.59, 97.9,  0,  0, 99.59,  0,    309, 309},
	{"solo-deep",     400,   0, false, 8, 99.60, 98,    0,  0, 99.60,  0,    306, 306},
	{"loss",           40, 100, false, 8, 98.25, 95.4,  0,  0, 98.458, 0,   9201, 8521.75},
	{"loss-deep",     400, 100, false, 8, 98.14, 95.4,  0,  0, 98.374, 0,  12452, 11967.25},
	{"share",          40,   0, true,  8, 47.9,  42,   47, 46, 50.59, 49.15, 69881, 51311.5},
	{"share-deep",    400,   0, true,  8, 50.9,  48,   38, 32, 54.15, 45.59, 25523, 23602},
	{"share-loss",     40, 100, true,  8, 13,     9,   52, 48, 28.6,  69.7,  69000, 60406},
	{"share-loss-deep",400,100, true,  8, 49.8,  32,   36, 31, 58.2,  40,    19000, 17306},
	{"cross",          40, 100, true, 32, 13,     5.3, 50, 48, 29.6,  68.7,  78000, 59739},
};

void run(const Limits &g)
{
	double worst_tail = 1e9;
	int tail_id = -1;
	double rate = 0, peer = 0, drops = 0, worst = 1e9;
	int worst_id = -1;
	std::array<double, 5> curve{};

	for (int id = 0; id < g.count; ++id) {
		unsigned seed = (g.count == 32 ? id / 8 : id) + 1;
		auto res = simulate(seed, id % 8, g.buffer, g.loss, g.shared);
		const auto &a = res.flows[0];
		const auto &b = res.flows[1];
		report(g.buffer, g.loss, g.shared, id, res);
		check(a.mbps() >= g.min_rate && b.mbps() >= g.min_peer, g.name, id, "rate");
		check(a.lost + b.lost <= g.max_drops, g.name, id, "combined drops");
		int bound = rtt + (g.buffer + 1) * service;
		check(a.peak <= bound && b.peak <= bound && res.min_rtt >= rtt &&
		      res.min_rtt <= unsigned(g.shared && g.buffer == 40 ? bound : rtt),
		      g.name, id, "peak / min RTT");
		for (int i = 0; i < 5; ++i) {
			check(a.mbps(i) >= g.min_slice && b.mbps(i) >= g.peer_slice,
			      g.name, id, "12s slice");
			curve[i] += a.mbps(i) / g.count;
		}
		if (a.mbps(4) < worst_tail) {
			worst_tail = a.mbps(4);
			tail_id = id;
		}
		rate += a.mbps() / g.count;
		peer += b.mbps() / g.count;
		drops += (a.lost + b.lost) / double(g.count);
		if (a.mbps() < worst) {
			worst = a.mbps();
			worst_id = id;
		}
	}
	if (g.count == 32)
		check(worst_tail >= 6.8, g.name, tail_id, "worst final 12s");
	std::printf("%s worst final 12s=%.3f id=%d\n", g.name, worst_tail, tail_id);
	check(rate >= g.avg_rate && peer >= g.avg_peer, g.name, -1, "mean rate");
	check(drops <= g.avg_drops, g.name, -1, "mean combined drops");
	if (g.buffer == 40 && g.shared && g.loss) {
		const double floor[] = {41, 35, 26, 21, 18};
		for (int i = 0; i < 5; ++i)
			check(curve[i] >= floor[i], g.name, i, "mean 12s slice");
	}
	std::printf("%s mean=%.3f peer=%.3f drops=%.3f worst=%.3f id=%d slices",
		    g.name, rate, peer, drops, worst, worst_id);
	for (double x : curve)
		std::printf(" %.2f", x);
	std::puts("");
}
} // namespace

int main()
{
	expansion();
	for (const auto &g : groups)
		run(g);
	return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
