#!/usr/bin/env bash
# test_chassis_torque_alloc.sh — lib_chassis_torque_alloc 主机端自检
#
# 用法：./test_chassis_torque_alloc.sh [输出目录]
# 说明：用主机 gcc 编译 lib + 自检；lib_chassis 只作为“无约束最小范数”对照。
set -u
cd "$(dirname "$0")" || exit 1

CC=${CC:-gcc}
lib=../..
OUT_DIR=${1:-/tmp/chassis_torque_alloc_test}
BIN="$OUT_DIR/test_chassis_torque_alloc"
mkdir -p "$OUT_DIR" || exit 1

"$CC" -std=c2x -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror \
    -I .. \
    -I "$lib/lib_ipm" \
    -I "$lib/lib_chassis" \
    -I "$lib/lib_math" \
    -o "$BIN" \
    test_chassis_torque_alloc.c \
    ../lib_chassis_torque_alloc.c \
    "$lib/lib_ipm/lib_ipm.c" \
    "$lib/lib_chassis/lib_chassis.c" \
    -lm
rc=$?
if [ $rc -ne 0 ]; then
    echo "编译失败（rc=$rc）"
    exit $rc
fi

"$BIN"
