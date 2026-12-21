#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/.."
work=$(mktemp -d "${TMPDIR:-/tmp}/cubo-gate.XXXXXXXX")
trap 'rm -rf "$work"' EXIT
trap 'exit 1' HUP INT TERM

cc=${CC:-cc}
cxx=${CXX:-c++}
case "${SANITIZE:-0}" in
	0) set -- -O2 ;;
	1) set -- -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all ;;
	*) echo "SANITIZE must be 0 or 1" >&2; exit 2 ;;
esac
set -- "$@" -Wall -Wextra -Werror -Iinclude
"$cc" --version | head -n 1
"$cxx" --version | head -n 1
printf 'Gate flags: %s\n' "$*"
"$cc" -std=gnu11 "$@" -c src/cubo_core.c -o "$work/core.o"

# Build the same sources in both modes. Keep going after an assertion
# so a WAN failure cannot hide the policy or competition report.
suites="test_cubo policy_gate replay_recovery shared_queue"
for name in $suites; do
	case "$name" in
		shared_queue) "$cxx" -std=c++17 "$@" "tests/$name.cpp" "$work/core.o" -o "$work/$name" ;;
		*) "$cc" -std=gnu11 "$@" "tests/$name.c" "$work/core.o" -o "$work/$name" ;;
	esac
done
failed=
for name in $suites; do
	printf '\n--- %s ---\n' "$name"
	"$work/$name" || failed="$failed $name"
done
python3 -B tests/test_tcp_report.py || failed="$failed tcp_report"
if [ -n "$failed" ]; then
	echo "Failed suites:$failed" >&2
	exit 1
fi
git diff --check
git diff --cached --check
