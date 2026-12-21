#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# Run as root only on an isolated Linux CI runner, after make module.
set -euo pipefail
out=${1:?output directory required}
mkdir -p "$out"
client="cubo-client-$$"
router="cubo-router-$$"
server="cubo-server-$$"
namespaces=()
loaded=0

cleanup() {
    local status=$? pid ns
    trap - EXIT
    set +e
    for pid in $(jobs -pr); do kill "$pid" 2>/dev/null; done
    wait
    for ns in "${namespaces[@]}"; do
        ip netns del "$ns" || status=1
    done
    if ((loaded)); then
        rmmod tcp_cubo || status=1
    fi
    journalctl -k --after-cursor="$cursor" --no-pager >"$out/kernel.log" || status=1
    if grep -Eiq 'Oops|BUG:|WARNING:|UBSAN|KASAN|general protection fault|divide error|Call Trace' "$out/kernel.log"; then
        cat "$out/kernel.log"
        status=1
    fi
    exit "$status"
}

cursor=$(journalctl -k -n 1 --show-cursor --no-pager | sed -n 's/^-- cursor: //p')
test -n "$cursor"
trap cleanup EXIT
insmod ./tcp_cubo.ko
loaded=1
sysctl -n net.ipv4.tcp_available_congestion_control | grep -qw cubo

for ns in "$client" "$router" "$server"; do
    ip netns add "$ns"
    namespaces+=("$ns")
    ip -n "$ns" link set dev lo up
done
# Create both veth pairs in their destination namespaces.
ip -n "$router" link add left type veth peer name tx netns "$client"
ip -n "$router" link add right type veth peer name rx netns "$server"
configure() {
    ip -n "$1" addr add "$3/24" dev "$2"
    # Without dev, iproute2 parses tx as an abbreviation of txqueuelen.
    ip -n "$1" link set dev "$2" up
    ip netns exec "$1" ethtool -K "$2" tso off gso off gro off
}
configure "$client" tx 10.200.1.2
configure "$router" left 10.200.1.1
configure "$router" right 10.200.2.1
configure "$server" rx 10.200.2.2
ip -n "$client" route add default via 10.200.1.1
ip -n "$server" route add default via 10.200.2.1
ip netns exec "$router" sysctl -qw net.ipv4.ip_forward=1
ip netns exec "$client" tc qdisc replace dev tx root fq
shape() {
    ip netns exec "$router" tc qdisc "$1" dev right root netem \
        delay "$2" loss 1% rate 100mbit limit 500
    ip netns exec "$router" tc -s qdisc show dev right >>"$out/qdisc.log"
}
shape replace 50ms
ip netns exec "$server" iperf3 -s -1 >"$out/server.log" 2>&1 &
server_pid=$!
sleep 1
ip netns exec "$client" iperf3 -c 10.200.2.2 -C cubo -t 60 -i 1 -J >"$out/client.json" &
client_pid=$!
sleep 6
shape change 62ms
for t in 8 20 32 44 56; do
    if ((t == 8)); then sleep 2; else sleep 12; fi
    echo "t=$t" >>"$out/sockets.log"
    ip netns exec "$client" ss -tin state established >>"$out/sockets.log"
done
wait "$client_pid"
wait "$server_pid"
ip netns exec "$router" tc -s qdisc show dev right >>"$out/qdisc.log"
python3 -B tests/tcp_report.py "$out" | tee "$out/summary.log"
