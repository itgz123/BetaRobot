#!/usr/bin/env bash
# lib_ipm 主机自检；分别用 float 和 double 标量类型编译并运行。
set -u
cd "$(dirname "$0")" || exit 1
CC=${CC:-gcc}
OUT_DIR=${1:-/tmp/lib_ipm_test}
mkdir -p "$OUT_DIR" || exit 1
for mode in 0 1; do
    BIN="$OUT_DIR/test_lib_ipm_${mode}"
    "$CC" -std=c2x -O2 -Wall -Wextra -Wpedantic -Werror \
        -DLIB_IPM_USE_DOUBLE="$mode" \
        -I .. -o "$BIN" test_lib_ipm.c ../lib_ipm.c -lm || exit 1
    "$BIN" || exit 1
done
