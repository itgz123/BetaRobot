#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
bin=$(mktemp)
trap 'rm -f "$bin"' EXIT
"${CC:-gcc}" -std=c2x -O2 -Wall -Wextra -Werror -I. tools/test_motor_dynamics.c lib_motor_dynamics.c -lm -o "$bin"
"$bin"
