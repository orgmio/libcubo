#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# CI smoke test (default) or BENCHMARK.md T1-T6 single-flow matrix (--matrix) for the module just built.
set -euo pipefail
mode=smoke
if [[ ${1:-} == --matrix ]]; then
    mode=matrix
    shift
fi
out=${1:?usage: tests/live_tcp.sh [--matrix] OUTPUT_DIRECTORY}
mkdir -p "$out"
sender=cubo-s-$$
router=cubo-r-$$
receiver=cubo-d-$$
namespaces=()
loaded=0
server=
client=
cleanup() {
    set +e
    for pid in "$client" "$server"; do
        if [[ -n $pid ]]; then
            kill "$pid" 2>/dev/null
            wait "$pid" 2>/dev/null
        fi
    done
    for ns in "${namespaces[@]}"; do ip netns del "$ns"; done
    if ((loaded)); then rmmod tcp_cubo; fi
}
trap cleanup EXIT
if [[ -d /sys/module/tcp_cubo ]]; then
    echo "tcp_cubo is already loaded. Cannot verify the newly built module." >&2
    exit 1
fi
insmod ./tcp_cubo.ko
loaded=1
for ns in "$sender" "$router" "$receiver"; do
    ip netns add "$ns"
    namespaces+=("$ns")
    ip -n "$ns" link set lo up
done
ip -n "$sender" link add s0 type veth peer name r0 netns "$router"
ip -n "$receiver" link add d0 type veth peer name r1 netns "$router"
configure() {
    ip -n "$1" addr add "$3/30" dev "$2"
    ip -n "$1" link set "$2" up
}
configure "$sender" s0 192.0.2.1
configure "$router" r0 192.0.2.2
configure "$router" r1 192.0.2.5
configure "$receiver" d0 192.0.2.6
ip -n "$sender" route add default via 192.0.2.2
ip -n "$receiver" route add default via 192.0.2.5
ip netns exec "$router" sysctl -qw net.ipv4.ip_forward=1
for ns in "$sender" "$receiver"; do
    ip netns exec "$ns" sysctl -qw net.core.rmem_max=33554432 net.core.wmem_max=33554432 \
        "net.ipv4.tcp_rmem=4096 131072 33554432" "net.ipv4.tcp_wmem=4096 131072 33554432"
done
ip netns exec "$sender" tc qdisc add dev s0 root fq

run_case() {
    local id=$1 cc=$2 dur=$3 rate=$4 oneway_ms=$5 limit_pkts=$6 loss=${7:-0}
    local case_dir="$out/${id}_${cc}"
    mkdir -p "$case_dir"
    local netem_args=(delay "${oneway_ms}ms" rate "${rate}mbit" limit "$limit_pkts")
    if [[ $loss != 0 ]]; then
        netem_args+=(loss random "${loss}%")
    fi
    ip netns exec "$router" tc qdisc replace dev r1 root netem "${netem_args[@]}"
    ip netns exec "$router" tc qdisc replace dev r0 root netem delay "${oneway_ms}ms"
    ip netns exec "$receiver" iperf3 -s -1 >"$case_dir/server.log" 2>&1 &
    server=$!
    for i in {1..50}; do
        if ip netns exec "$receiver" ss -Hln sport = :5201 | grep -q .; then break; fi
        sleep 0.1
    done
    ip netns exec "$sender" iperf3 -c 192.0.2.6 -C "$cc" -t "$dur" -i 1 -J >"$case_dir/report.json" &
    client=$!
    for ((i = 1; i <= dur; i++)); do
        sleep 1
        ip netns exec "$sender" ss -tin >>"$case_dir/ss.log"
    done
    ip netns exec "$router" tc -s qdisc show >"$case_dir/qdisc.log"
    wait "$client"
    client=
    wait "$server"
    server=
    grep -wq "$cc" "$case_dir/ss.log"
    python3 - "$case_dir/report.json" "$id" "$cc" <<'PY'
import json, sys
with open(sys.argv[1]) as f:
    report = json.load(f)
if 'error' in report:
    sys.exit(report['error'])
result = report['end']
if result['sender_tcp_congestion'] != sys.argv[3] or not result['sum_received']['bytes']:
    sys.exit(f"FAIL {sys.argv[2]} {sys.argv[3]} did not deliver data")
print('PASS %s %s live TCP %.3f Mbps, retransmits=%d' %
      (sys.argv[2], sys.argv[3], result['sum_received']['bits_per_second']/1e6,
       result['sum_sent']['retransmits']))
PY
}

if [[ $mode == smoke ]]; then
    run_case smoke cubo 5 100 20 350 0
    cp "$out/smoke_cubo/report.json" "$out/cubo.json"
    cp "$out/smoke_cubo/ss.log" "$out/ss.log"
    cp "$out/smoke_cubo/qdisc.log" "$out/qdisc.log"
else
    # Core BENCHMARK.md T1-T6 single-flow matrix comparing cubo / cubic / bbr.
    modprobe tcp_bbr 2>/dev/null || true
    for cc in cubo cubic bbr; do
        if ! grep -qw "$cc" /proc/sys/net/ipv4/tcp_available_congestion_control; then
            echo "SKIP unavailable congestion control: $cc" >&2
            continue
        fi
        run_case T1 "$cc" 30 100 20 175 0
        run_case T2 "$cc" 30 100 20 700 0
        run_case T3 "$cc" 60 100 50 860 1
        run_case T4 "$cc" 60 100 50 860 3
        run_case T5 "$cc" 60 100 50 860 5
        run_case T6 "$cc" 60 500 60 5200 0.5
    done
fi
