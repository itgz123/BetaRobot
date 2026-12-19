#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
binary=$(mktemp "${TMPDIR:-/tmp}/test_arbiter.XXXXXXXX")
trap 'rm -f "$binary"' EXIT
"${CC:-gcc}" -std=c11 -O2 -Wall -Wextra -Werror -pedantic \
    -DLIB_ARBITER_USED -DLIB_ARBITER_STANDALONE -I .. \
    test_arbiter.c ../lib_arbiter.c -o "$binary"
"$binary"
