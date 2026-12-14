# drvlib 层源文件（器件 + 算法联合：通信、标定、滤波一体）
set(MODULE_SOURCES
    drvlib_bmi088_kalman_eskf/drvlib_bmi088_kalman_eskf.c # BMI088 通信 + 预处理 + 四元数 ESKF（控制用）
)

# drvlib 层头文件路径
set(MODULE_INCLUDE_DIRS
    drvlib_bmi088_kalman_eskf
)
