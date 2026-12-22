#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
out=${1:-/tmp/lib_active_set_test}
mkdir -p "$out"
"${CC:-gcc}" -std=c2x -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror \
    -I .. test_lib_active_set.c ../lib_active_set.c -lm -o "$out/test_lib_active_set"
"$out/test_lib_active_set"
