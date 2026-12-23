#!/usr/bin/env bash
# test_comm_proto_ext.sh — PC 端 comm_proto_ext（扩展缩短汉明码 + CRC8 帧协议）集成检验
#
# 用法：./test_comm_proto_ext.sh
#   直接编译真实实现（comm_proto_ext.c + comm_proto.c + lib_hamming*.c + lib_crc*.c），
# 输出：test_comm_proto_ext.log，退出码 0=PASS / 非 0=FAIL。
set -u
cd "$(dirname "$0")" || exit 1

LOG=test_comm_proto_ext.log
ROOT=../../../..

gcc -DDRV_COMM_USED -DLIB_HAMMING_USED -DLIB_CRC_USED -DLIB_CRC_TABLES_USED -O2 -Wall -Wextra -std=c11 \
    -I . \
    -I .. \
    -I "$ROOT/lib/lib_hamming" \
    -I "$ROOT/lib/lib_crc" \
    -o test_comm_proto_ext \
    test_comm_proto_ext.c \
    ../comm_proto.c ../comm_proto_raw.c ../comm_proto_custom.c ../comm_proto_ext.c \
    "$ROOT/lib/lib_hamming/lib_hamming.c" "$ROOT/lib/lib_hamming/lib_hamming_ext.c" \
    "$ROOT/lib/lib_crc/lib_crc.c" "$ROOT/lib/lib_crc/lib_crc_tables.c"

if [ $? -ne 0 ]; then
    echo "[FAIL] 编译失败"
    exit 1
fi

./test_comm_proto_ext > "$LOG" 2>&1
rc=$?
rm -f test_comm_proto_ext   # 目录里只留源码 + 日志（对齐 lib_math/lib_hamming tools 约定）
tail -n 8 "$LOG"
echo "[log] $LOG"
if [ $rc -eq 0 ]; then
    echo "PASS"
else
    echo "FAIL"
fi
exit $rc
