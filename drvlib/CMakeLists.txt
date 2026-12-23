betarobot_module(DRVLIB_BMI088_KALMAN_ESKF DEPENDS DRV_BMI088 LIB_ESKF LIB_IMU_PREPROC VOFA_API
    SOURCES drvlib_bmi088_kalman_eskf/drvlib_bmi088_kalman_eskf.c)

set(MODULE_INCLUDE_DIRS
    drvlib_bmi088_kalman_eskf
)
