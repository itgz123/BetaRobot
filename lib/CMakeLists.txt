betarobot_module(LIB_AXIS_PID_LITE DEPENDS LIB_PID BSP_DWT_CYCCNT VOFA_API SOURCES lib_axis_lite/lib_axis_pid_lite.c)
betarobot_module(LIB_CHASSIS DEPENDS LIB_MATH SOURCES lib_chassis/lib_chassis.c)
betarobot_module(LIB_CHASSIS_ESKF DEPENDS LIB_CHASSIS LIB_ESKF SOURCES lib_chassis_eskf/lib_chassis_eskf.c)
betarobot_module(LIB_CHASSIS_TORQUE_ALLOC DEPENDS LIB_IPM SOURCES lib_chassis_torque_alloc/lib_chassis_torque_alloc.c)
betarobot_module(LIB_IPM SOURCES lib_ipm/lib_ipm.c)
betarobot_module(LIB_CHASSIS_ALL_RUDDER DEPENDS LIB_CHASSIS SOURCES lib_chassis/chassis_all_rudder/lib_chassis_all_rudder.c)
betarobot_module(LIB_CHASSIS_HALF_RUDDER DEPENDS LIB_CHASSIS SOURCES lib_chassis/chassis_half_rudder/lib_chassis_half_rudder.c)
betarobot_module(LIB_CHASSIS_MECANUM_O DEPENDS LIB_CHASSIS SOURCES lib_chassis/chassis_mecanum_o/lib_chassis_mecanum_o.c)
betarobot_module(LIB_CHASSIS_MECANUM_X DEPENDS LIB_CHASSIS SOURCES lib_chassis/chassis_mecanum_x/lib_chassis_mecanum_x.c)
betarobot_module(LIB_CHASSIS_OMNI_T DEPENDS LIB_CHASSIS SOURCES lib_chassis/chassis_omni_t/lib_chassis_omni_t.c)
betarobot_module(LIB_CHASSIS_OMNI_X DEPENDS LIB_CHASSIS SOURCES lib_chassis/chassis_omni_x/lib_chassis_omni_x.c)
betarobot_module(LIB_SIGNAL SOURCES lib_control/lib_signal.c)
betarobot_module(LIB_INPUT DEPENDS LIB_SIGNAL SOURCES lib_control/lib_input.c)
betarobot_module(LIB_INPUT_MAP DEPENDS LIB_INPUT SOURCES lib_control/lib_input_map.c)
betarobot_module(LIB_ARBITER SOURCES lib_control/lib_arbiter.c)
betarobot_module(LIB_INTERLOCK SOURCES lib_control/lib_interlock.c)
betarobot_module(LIB_REARM SOURCES lib_control/lib_rearm.c)
betarobot_module(LIB_CONSTRAINT SOURCES lib_control/lib_constraint.c)
betarobot_module(LIB_FAULT DEPENDS LIB_SIGNAL SOURCES lib_control/lib_fault.c)
betarobot_module(LIB_SEQUENCE SOURCES lib_control/lib_sequence.c)
betarobot_module(LIB_BEHAVIOR SOURCES lib_control/lib_behavior.c)
betarobot_module(LIB_CRC SOURCES lib_crc/lib_crc.c)
betarobot_module(LIB_CRC_TABLES DEPENDS LIB_CRC SOURCES lib_crc/lib_crc_tables.c)
betarobot_module(LIB_FORMAT SOURCES lib_format/lib_format.c)
betarobot_module(LIB_FSM_STATE SOURCES lib_fsm_state/lib_fsm_state.c)
betarobot_module(LIB_FSM_TABLE SOURCES lib_fsm_table/lib_fsm_table.c)
betarobot_module(LIB_HAMMING SOURCES
    lib_hamming/lib_hamming.c
    lib_hamming/lib_hamming_ext.c)
betarobot_module(LIB_IMU_ESKF DEPENDS LIB_IMU_PREPROC LIB_ESKF SOURCES lib_imu_eskf/lib_imu_eskf.c)
betarobot_module(LIB_IMU_PREPROC DEPENDS LIB_MATH SOURCES lib_imu_preproc/lib_imu_preproc.c)
betarobot_module(LIB_EKF DEPENDS LIB_MATH SOURCES lib_kf/lib_ekf/lib_ekf.c)
betarobot_module(LIB_ESKF DEPENDS LIB_MATH SOURCES lib_kf/lib_eskf/lib_eskf.c)
betarobot_module(LIB_LQR DEPENDS LIB_MATH SOURCES
    lib_lqr/lib_lqr.c
    lib_lqr/lib_lqr_solve.c)
betarobot_module(LIB_MAHONY DEPENDS LIB_MATH SOURCES lib_mahony/lib_mahony.c)
betarobot_module(LIB_MALLOC SOURCES lib_malloc/lib_malloc.c)
betarobot_module(LIB_MATH SOURCES lib_math/lib_math.c)
betarobot_module(LIB_MATH_TRIG_LUT DEPENDS LIB_MATH SOURCES lib_math/lib_math_trig_lut.c)
betarobot_module(LIB_MOTOR_DYNAMICS SOURCES lib_motor_dynamics/lib_motor_dynamics.c)
betarobot_module(LIB_MOTOR_POWER DEPENDS LIB_RLS SOURCES lib_motor_power/lib_motor_power.c)
betarobot_module(LIB_MOTOR DEPENDS LIB_PID VOFA_API SOURCES lib_motor/lib_motor.c)
betarobot_module(LIB_MUSIC SOURCES
    lib_music_simple/happy_birthday/happy_birthday.c
    lib_music_simple/see_you_again/see_you_again_guitar/see_you_again_guitar.c
    lib_music_simple/lib_music_simple.c
    lib_music_simple/music_custom/music_custom.c
    lib_music_simple/twinkle_star/twinkle_star.c)
betarobot_module(LIB_PID DEPENDS LIB_MATH SOURCES lib_pid/lib_pid.c)
betarobot_module(LIB_RLS DEPENDS LIB_MATH SOURCES lib_rls/lib_rls.c)
betarobot_module(LIB_TRAJ SOURCES
    lib_traj/lib_traj.c
    lib_traj/lib_traj_jerk/lib_traj_jerk.c)
betarobot_module(LIB_TFLM DEPENDS BSP_DWT_CYCCNT)

set(MODULE_INCLUDE_DIRS
    .
    lib_axis_lite
    lib_chassis
    lib_chassis_eskf
    lib_chassis_torque_alloc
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
    lib_imu_eskf
    lib_imu_preproc
    lib_kf
    lib_kf/lib_ekf
    lib_kf/lib_eskf
    lib_lqr
    lib_mahony
    lib_malloc
    lib_math
    lib_motor
    lib_motor_dynamics
    lib_motor_power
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
