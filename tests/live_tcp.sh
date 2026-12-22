#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# CI smoke test for the module just built. Use private links and routing tables.
set -euo pipefail
out=${1:?usage: tests/live_tcp.sh OUTPUT_DIRECTORY}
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
ip netns exec "$sender" tc qdisc add dev s0 root fq
ip netns exec "$router" tc qdisc add dev r1 root netem delay 20ms rate 100mbit
ip netns exec "$router" tc qdisc add dev r0 root netem delay 20ms
ip netns exec "$receiver" iperf3 -s -1 >"$out/server.log" 2>&1 &
server=$!
for i in {1..50}; do
    if ip netns exec "$receiver" ss -Hln sport = :5201 | grep -q .; then break; fi
    sleep 0.1
done
ip netns exec "$sender" iperf3 -c 192.0.2.6 -C cubo -t 5 -i 1 -J >"$out/cubo.json" &
client=$!
for i in {1..5}; do
    sleep 1
    ip netns exec "$sender" ss -tin >>"$out/ss.log"
done
ip netns exec "$router" tc -s qdisc show >"$out/qdisc.log"
wait "$client"
client=
wait "$server"
server=
grep -wq cubo "$out/ss.log"
python3 - "$out/cubo.json" <<'PY'
import json, sys
with open(sys.argv[1]) as f:
    report = json.load(f)
if 'error' in report:
    sys.exit(report['error'])
result = report['end']
if result['sender_tcp_congestion'] != 'cubo' or not result['sum_received']['bytes']:
    sys.exit('FAIL cubo did not deliver data')
print('PASS cubo live TCP %.3f Mbps, retransmits=%d' %
      (result['sum_received']['bits_per_second']/1e6, result['sum_sent']['retransmits']))
PY
