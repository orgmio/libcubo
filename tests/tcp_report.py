# SPDX-License-Identifier: GPL-2.0-only
"""Validate one-second iperf3 client samples and the actual sending socket."""
import json
import math
import re
import sys
from pathlib import Path


def validate(data, sockets):
    if "error" in data:
        raise ValueError(data["error"])
    if not re.search(r"\bcubo\b[^\n]*\bcwnd:", sockets):
        raise ValueError("no established cubo data socket in ss -tin")
    end = data["end"]
    if end.get("sender_tcp_congestion", "cubo") != "cubo":
        raise ValueError("unexpected sender congestion control")
    rates = []
    retrans = 0
    for interval in data["intervals"]:
        sample = interval["sum"]
        rate = sample["bits_per_second"] / 1e6
        if not math.isfinite(rate) or rate < 0:
            raise ValueError("invalid rate")
        if not (abs(sample["start"] - len(rates)) <= 0.5 and 0.5 <= sample["seconds"] <= 1.5):
            raise ValueError("missing or irregular one-second interval")
        rates.append(rate)
        retrans += sample["retransmits"]
    if len(rates) != 60:
        raise ValueError(f"expected 60 intervals, got {len(rates)}")

    def mean(start, stop):
        return sum(rates[start:stop]) / (stop - start)

    early, mid, late = mean(2, 6), mean(7, 15), mean(16, 23)
    slices = [mean(i, i + 12) for i in range(0, 60, 12)]
    received = end["sum_received"]["bits_per_second"] / 1e6
    mss = data["start"]["tcp_mss_default"]
    if mss <= 0:
        raise ValueError("invalid TCP MSS")
    segments = end["sum_sent"]["bytes"] / mss
    if not math.isfinite(segments) or segments <= 0 or retrans < 0:
        raise ValueError("invalid TCP counters")
    summary = (
        f"early={early:.2f} mid={mid:.2f} late={late:.2f} retransmits={retrans} "
        f"estimated_retransmit_rate={retrans / segments:.2%}"
    )
    curve = " ".join(f"{x:.2f}" for x in slices)
    if early < 45 or mid < 45 or late < 50 or late < early * 0.70:
        raise ValueError("failed original RTT shift thresholds")
    if min(slices) < 45 or slices[-1] < max(50, 0.70 * slices[0]):
        raise ValueError("sustained slowdown")
    if not math.isfinite(received) or received < 45:
        raise ValueError("receiver goodput too low")
    return f"{summary}\n12s Mbps: {curve} receiver={received:.2f}"


if __name__ == "__main__":
    root = Path(sys.argv[1])
    print(validate(json.loads((root / "client.json").read_text()), (root / "sockets.log").read_text()))
