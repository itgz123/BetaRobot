#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
modules=(arbiter signal input input_map interlock rearm constraint fault sequence behavior pid motor axis_pid_lite lqr)
if (($#)); then modules=("$@"); fi
for module in "${modules[@]}"; do
    name="lib_$module"
    if [[ $module == pid || $module == motor || $module == axis_pid_lite ]]; then
        sources=(-DLIB_PID_USED lib_pid/tools/test_pid.c)
        if [[ $module == motor ]]; then
            sources=(-DLIB_PID_USED -DLIB_MOTOR_USED -DLIB_MATH_USED -Ilib_motor -Ilib_format -I../bsp/bsp_log)
            sources+=(lib_motor/lib_motor.c lib_motor/tools/test_motor.c)
        elif [[ $module == axis_pid_lite ]]; then
            printf '#include <stdint.h>\nuint64_t DWT_GetTimeUs(void);\n' > "$work/bsp_dwt.h"
            sources=(-DLIB_PID_USED -DLIB_AXIS_PID_LITE_USED -DLIB_TRAJ_USED -DLIB_LQR_USED)
            sources+=(lib_axis_lite/lib_axis_pid_lite.c lib_axis_lite/tools/test_axis_pid_lite.c)
            sources+=(-Ilib_lqr lib_lqr/lib_lqr.c lib_lqr/lib_lqr_solve.c)
            sources+=(-Ilib_traj -Ilib_traj/lib_traj_jerk lib_traj/lib_traj.c lib_traj/lib_traj_jerk/lib_traj_jerk.c)
        fi
        "${CC:-gcc}" -std=c23 -O2 -Wall -Wextra -Wshadow -Wconversion -Werror -I"$work" -Ilib_axis_lite -Ilib_pid -Ilib_math -I../drv/drv_vofa \
            lib_pid/lib_pid.c "${sources[@]}" -lm -o "$work/$module"
        "$work/$module"
        printf '%s OK\n' "$name"
        continue
    fi
    directory=lib_control
    options=(-Ilib_math -D"${name^^}_USED" -D"${name^^}_STANDALONE")
    case "$module" in
        lqr) directory=lib_lqr; options+=(lib_lqr/lib_lqr_solve.c) ;;
        input|fault) options+=(-DLIB_SIGNAL_STANDALONE lib_control/lib_signal.c) ;;
    esac
    "${CC:-gcc}" -std=c11 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror "${options[@]}" \
        -I"$directory" "$directory/$name.c" "$directory/tools/test_$module.c" -lm -o "$work/$module"
    "$work/$module"
    printf '%s OK\n' "$name"
done
