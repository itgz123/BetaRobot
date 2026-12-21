#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
modules=(arbiter signal input input_map interlock rearm constraint fault sequence behavior pid axis_pid_lite axis_lite lqr)
if (($#)); then modules=("$@"); fi
for module in "${modules[@]}"; do
    name="lib_$module"
    if [[ $module == pid || $module == axis_pid_lite || $module == axis_lite ]]; then
        printf '#define LIB_PID_USED\n' > "$work/app_cfg.h"
        sources=(lib_pid/tools/test_pid.c)
        if [[ $module != pid ]]; then
            # 轴控测试在主机上运行真实的 Stage 和 Jerk 规划器，不依赖板上时钟。
            printf '#define LIB_AXIS_PID_LITE_USED\n#define LIB_TRAJ_USED\n' >> "$work/app_cfg.h"
            printf '#include <stdint.h>\nuint64_t DWT_GetTimeUs(void);\n' > "$work/bsp_dwt.h"
            sources=(lib_axis_lite/lib_axis_{pid_lite,lite,model,wave,stages}.c "lib_axis_lite/tools/test_$module.c")
            sources+=(-Ilib_traj -Ilib_traj/lib_traj_jerk lib_axis_lite/lib_axis_experiment.c lib_traj/lib_traj.c lib_traj/lib_traj_jerk/lib_traj_jerk.c)
            if [[ $module == axis_lite ]]; then
                # axis_lite 验证通用控制核及 LQR；axis_pid_lite 用模拟 DWT/VOFA 验证旧接口。
                printf '#define LIB_LQR_USED\n' >> "$work/app_cfg.h"
                sources+=(-Ilib_lqr lib_axis_lite/lib_axis_lqr_lite.c lib_lqr/lib_lqr.c)
            else
                sources+=(lib_axis_lite/lib_axis_pid_compat.c)
            fi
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
