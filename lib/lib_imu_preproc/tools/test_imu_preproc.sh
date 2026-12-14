#!/usr/bin/env bash
# test_imu_preproc.sh — lib_imu_preproc（标定→安装/杆臂→质量指标）PC 端测试
#
# 用法：./test_imu_preproc.sh
#   -DLIB_IMU_PREPROC_STANDALONE     跳过 app_cfg.h（PC 端不引入工程配置）；
#   -DLIB_IMU_PREPROC_USED           打开模块实现（与固件 app_cfg.h 同一开关）；
#   -DLIB_MATH_TRIG_LUT_STANDALONE   lib_math 伞形头同样跳过 app_cfg.h。
# 依赖：lib_math（向量/矩阵/四元数内联）与标准 <math.h>。
# 注意：② 的数学（R/α/杆臂）已集成在本模块内，**不再依赖 lib_imu_transform**。
# 输出：test_imu_preproc.log，退出码 0=PASS / 非 0=FAIL。
set -u
cd "$(dirname "$0")" || exit 1

CC=${CC:-gcc}
LOG=test_imu_preproc.log
BIN=test_imu_preproc

$CC -O2 -Wall -Wextra -std=c11 \
    -DLIB_IMU_PREPROC_USED -DLIB_IMU_PREPROC_STANDALONE \
    -DLIB_MATH_TRIG_LUT_STANDALONE \
    -I .. -I ../../lib_math \
    -o "$BIN" test_imu_preproc.c ../lib_imu_preproc.c -lm
rc=$?
if [ $rc -ne 0 ]; then
    echo "编译失败（rc=$rc）"
    rm -f "$BIN"
    exit $rc
fi

./"$BIN" > "$LOG" 2>&1
rc=$?
rm -f "$BIN"

cat "$LOG"
if [ $rc -eq 0 ]; then
    echo "==> PASS（日志：$(pwd)/$LOG）"
else
    echo "==> FAIL（rc=$rc，日志：$(pwd)/$LOG）"
fi
exit $rc
