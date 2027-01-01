#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
bin=$(mktemp)
trap 'rm -f "$bin"' EXIT
for capacity in 1 2 3 4 6 8; do
    flags=(-DLIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM="$capacity")
    if [ "$capacity" = 8 ]; then
        flags+=(-DLIB_IPM_MAX_VAR=18 -DLIB_IPM_MAX_EQ=18)
    fi
    "${CC:-gcc}" -std=c2x -O2 -Wall -Wextra -Werror -Wconversion -Wshadow "${flags[@]}" \
        -I. -I../lib_ipm tools/test_instances.c lib_chassis_torque_alloc.c ../lib_ipm/lib_ipm.c -lm -o "$bin"
    "$bin"
done
for precision in 0 1; do
    "${CC:-gcc}" -std=c2x -O2 -Wall -Wextra -Werror -Wconversion -Wshadow \
        -DLIB_CHASSIS_TORQUE_ALLOC_MAX_RUDDERS=0 -DLIB_IPM_USE_DOUBLE="$precision" \
        -DLIB_IPM_MAX_VAR=6 -DLIB_IPM_MAX_EQ=6 -DLIB_IPM_MAX_INEQ=13 \
        -I. -I../lib_ipm tools/test_fixed.c lib_chassis_torque_alloc.c ../lib_ipm/lib_ipm.c -lm -o "$bin"
    "$bin"
done
