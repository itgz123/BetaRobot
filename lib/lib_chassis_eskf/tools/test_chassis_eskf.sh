#!/usr/bin/env bash
# test_chassis_eskf.sh — lib_chassis_eskf 主机端测试
#
# 用法：./test_chassis_eskf.sh [输出目录] [轮速尺度，默认 1.0]
# 产物：输出目录/generic_sim.csv、test_chassis_eskf.log
set -u
cd "$(dirname "$0")" || exit 1

CC=${CC:-gcc}
OUT_DIR=${1:-/tmp/chassis_eskf_generic}
WHEEL_SCALE=${2:-1.0}
mkdir -p "$OUT_DIR" || exit 1
BIN="$OUT_DIR/test_chassis_eskf"

"$CC" -O2 -Wall -Wextra -std=c11 \
    -DLIB_ESKF_USED -DLIB_ESKF_STANDALONE -DLIB_MATH_TRIG_LUT_STANDALONE \
    -I .. \
    -I ../../lib_chassis \
    -I ../../lib_imu_preproc \
    -I ../../lib_math \
    -I ../../lib_kf \
    -I ../../lib_kf/lib_eskf \
    -o "$BIN" \
    test_chassis_eskf.c \
    ../lib_chassis_eskf.c \
    ../../lib_chassis/lib_chassis.c \
    ../../lib_kf/lib_eskf/lib_eskf.c \
    -lm
rc=$?
if [ $rc -ne 0 ]; then
    echo "编译失败（rc=$rc）"
    exit $rc
fi

"$BIN" "$OUT_DIR/generic_sim.csv" "$WHEEL_SCALE" 2>&1 | tee "$OUT_DIR/test_chassis_eskf.log"
rc1=${PIPESTATUS[0]}

if [ $rc1 -ne 0 ]; then
    echo "测试失败（rc=$rc1）"
    exit $rc1
fi
echo "==> PASS（输出：$OUT_DIR）"
exit 0
