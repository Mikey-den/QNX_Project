#!/bin/sh
set -eu
cd "$(dirname "$0")"
build_dir=$(mktemp -d)
trap 'rm -rf "$build_dir"' EXIT HUP INT TERM
for test_name in test_lane_preview test_lane_tracking test_lane_acquisition; do
    "${CC:-cc}" -std=c11 -D_POSIX_C_SOURCE=200809L -Wall -Wextra -Werror -O2 "$test_name.c" lane_preview.c -lm -o "$build_dir/$test_name"
    "$build_dir/$test_name"
done
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -O2 test_auto_guard.c -o "$build_dir/test_auto_guard"
"$build_dir/test_auto_guard"
