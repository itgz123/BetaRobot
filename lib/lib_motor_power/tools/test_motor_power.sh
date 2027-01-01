#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
bin=$(mktemp)
trap 'rm -f "$bin"' EXIT
"${CC:-gcc}" -std=c2x -O2 -Wall -Wextra -Werror -DLIB_RLS_USED -I. -I../lib_rls -I../lib_math \
    tools/test_motor_power.c lib_motor_power.c ../lib_rls/lib_rls.c -lm -o "$bin"
"$bin"
