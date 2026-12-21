# lib 层源文件（硬件无关的算法/协议模块）
# 卡尔曼族统一挂在 lib_kf/ 下：lib_kf_core.h 是共用的代数内核；
# 当前固件只使用 lib_ekf / lib_eskf，lib_lkf 保留为 PC 算法库、不参与本构建。
set(MODULE_SOURCES
    # 单轴控制：PID/LQR 共用模型、激励、阶段和限幅；旧 DWT/VOFA 接口单独放在 pid_compat。
    lib_axis_lite/lib_axis_pid_lite.c
    lib_axis_lite/lib_axis_lite.c
    lib_axis_lite/lib_axis_model.c
    lib_axis_lite/lib_axis_wave.c
    lib_axis_lite/lib_axis_experiment.c
    lib_axis_lite/lib_axis_lqr_lite.c
    lib_axis_lite/lib_axis_stages.c
    lib_axis_lite/lib_axis_pid_compat.c
    lib_chassis/lib_chassis.c
    lib_chassis_eskf/lib_chassis_eskf.c
    lib_ipm/lib_ipm.c
    lib_chassis/chassis_all_rudder/lib_chassis_all_rudder.c
    lib_chassis/chassis_half_rudder/lib_chassis_half_rudder.c
    lib_chassis/chassis_mecanum_o/lib_chassis_mecanum_o.c
    lib_chassis/chassis_mecanum_x/lib_chassis_mecanum_x.c
    lib_chassis/chassis_omni_t/lib_chassis_omni_t.c
    lib_chassis/chassis_omni_x/lib_chassis_omni_x.c
    lib_control/lib_signal.c
    lib_control/lib_input.c
    lib_control/lib_input_map.c
    lib_control/lib_arbiter.c
    lib_control/lib_interlock.c
    lib_control/lib_rearm.c
    lib_control/lib_constraint.c
    lib_control/lib_fault.c
    lib_control/lib_sequence.c
    lib_control/lib_behavior.c
    lib_crc/lib_crc.c
    lib_crc/lib_crc_tables.c
    lib_format/lib_format.c
    lib_fsm_state/lib_fsm_state.c
    lib_fsm_table/lib_fsm_table.c
    lib_hamming/lib_hamming.c
    lib_hamming/lib_hamming_ext.c
    lib_imu_preproc/lib_imu_preproc.c
    lib_kf/lib_ekf/lib_ekf.c
    lib_kf/lib_eskf/lib_eskf.c
    lib_lqr/lib_lqr.c
    lib_lqr/lib_lqr_solve.c
    lib_mahony/lib_mahony.c
    lib_malloc/lib_malloc.c
    lib_math/lib_math.c
    lib_math/lib_math_trig_lut.c
    lib_motor/lib_motor.c
    # 音频数据统一挂在 lib_music_simple/ 下：music_custom = 常用音效，其余一首歌一个目录
    # 注：lib_music/（无 simple）预留给之后基于 DAC 的方案，目前没有实现、不参与构建
    lib_music_simple/happy_birthday/happy_birthday.c
    lib_music_simple/see_you_again/see_you_again_guitar/see_you_again_guitar.c
    lib_music_simple/lib_music_simple.c
    lib_music_simple/music_custom/music_custom.c
    lib_music_simple/twinkle_star/twinkle_star.c
    lib_pid/lib_pid.c
    lib_rls/lib_rls.c
    lib_traj/lib_traj.c
    lib_traj/lib_traj_jerk/lib_traj_jerk.c
)

# lib 层头文件路径
set(MODULE_INCLUDE_DIRS
    .
    lib_axis_lite
    lib_chassis
    lib_chassis_eskf
    lib_ipm
    lib_chassis/chassis_all_rudder
    lib_chassis/chassis_half_rudder
    lib_chassis/chassis_mecanum_o
    lib_chassis/chassis_mecanum_x
    lib_chassis/chassis_omni_t
    lib_chassis/chassis_omni_x
    lib_control
    lib_crc
    lib_dh_matrix
    lib_format
    lib_fsm_state
    lib_fsm_table
    lib_hamming
    lib_imu_preproc
    lib_kf
    lib_kf/lib_ekf
    lib_kf/lib_eskf
    lib_lqr
    lib_mahony
    lib_malloc
    lib_math
    lib_motor
    lib_music_simple
    lib_music_simple/happy_birthday
    lib_music_simple/music_custom
    lib_music_simple/see_you_again/see_you_again_guitar
    lib_music_simple/twinkle_star
    lib_pid
    lib_rls
    lib_traj
    lib_traj/lib_traj_jerk
)

# lib_tflm 是"自带源清单"的模块（TFLM 的 .cc 按上游 sources.inc 挑选，
# 且三级目录带同名替换规则，没法在这里静态列全），所以单独 include 一份：
# 它在本作用域内继续往 MODULE_SOURCES / MODULE_INCLUDE_DIRS 里追加，并可读取
# ${app_dir} 做逐 app 的 LIB_TFLM_USED 门控（未定义时立即 return，见该文件）。
include("${CMAKE_CURRENT_LIST_DIR}/lib_tflm/CMakeLists.txt")

# lib_malloc 同理自带一份：lib_malloc.c 本身始终参与编译（文件体 #ifdef
# LIB_MALLOC_USED，关掉时只剩空壳），而它依赖的 umm_malloc 第三方源码按
# LIB_MALLOC_USED 门控（未定义时立即 return，不要求子模块存在）。
include("${CMAKE_CURRENT_LIST_DIR}/lib_malloc/CMakeLists.txt")
