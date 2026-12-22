#!/bin/sh
set -eu
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
flags="-std=gnu11 -O2 -Wall -Wextra -Werror -Iinclude"
if [ "${SANITIZE:-0}" = 1 ]; then
    flags="$flags -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer"
fi
if [ "${1:-}" = "--wan" ]; then
    "${CC:-cc}" $flags src/cubo_core.c tests/shared_queue.c -o "$build/shared_queue"
    "$build/shared_queue" --wan
    exit 0
fi
status=0
for test in test_cubo replay_recovery shared_queue; do
    "${CC:-cc}" $flags src/cubo_core.c tests/$test.c -o "$build/$test"
    "$build/$test" || status=1
done
exit "$status"
