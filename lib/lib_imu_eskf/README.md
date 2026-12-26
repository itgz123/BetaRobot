# lib_imu_eskf

六轴 IMU 姿态估计，与 `lib_chassis_eskf` 并列。`LIB_IMU_ESKF` 自动引入
`LIB_IMU_PREPROC` 和 `LIB_ESKF`，不依赖驱动、BSP 或 VOFA。底盘可将同一帧的
机体系 `gyro`、`acc`、质量指标和姿态初值交给底盘融合观测器，不要重复标定。

## 接入

使用 BMI088 的应用启用 `betarobot_use(DRV_BMI088 LIB_IMU_ESKF)`，自行注册、
配置驱动。用 `LIB_IMU_ESKF_INSTANCE_DEF(imu_eskf)` 分配静态实例，启动时检查
`LibImuEskfInit(&imu_eskf, &config)` 返回 0。每拍调用：

```c
const BMI088_Data_t sample = BMI088Read(&imu, BMI088_READ_LATEST);
LibImuEskfUpdate(&imu_eskf, sample.gyro, sample.acc, BMI088GetTemperature(&imu), sample.time_stamp_g);
const LibImuEskfData_s data = LibImuEskfGetData(&imu_eskf);
```

输入为传感器系未标定的角速度 (rad/s)、比力 (m/s²)、温度 (℃，缺失时传 `NAN`)
和陀螺时间戳 (µs)。首个可信重力方向用于初始化姿态；重复时间戳不积分。
使用姿态前检查 `data.valid`。`data.quat` 从机体系转到世界系；六轴航向没有绝对参考。
标定记录使用传感器系 `gyro_sensor`、`acc_sensor`、`bias`，由应用负责输出。

## 主机测试

在本目录执行：

```sh
cc -std=c11 -O2 -Wall -Wextra -Werror -DLIB_IMU_ESKF_USED -DLIB_IMU_PREPROC_USED -DLIB_ESKF_USED \
  -I. -I../lib_imu_preproc -I../lib_math -I../lib_kf -I../lib_kf/lib_eskf \
  tools/test_imu_eskf.c lib_imu_eskf.c ../lib_imu_preproc/lib_imu_preproc.c ../lib_kf/lib_eskf/lib_eskf.c \
  -lm -o /tmp/test_imu_eskf && /tmp/test_imu_eskf
```
