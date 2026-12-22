#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
out=${1:-/tmp/lib_addm_test}
mkdir -p "$out"
"${CC:-gcc}" -std=c2x -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror \
    -I .. test_lib_addm.c ../lib_addm.c -lm -o "$out/test_lib_addm"
"$out/test_lib_addm"
