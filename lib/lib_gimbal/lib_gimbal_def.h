/**
 * @file lib_gimbal_def.h
 * @brief 外 Yaw、内 Pitch 双轴刚体前馈；基座坐标为前 X、左 Y、上 Z。
 */
#ifndef LIB_GIMBAL_DEF_H
#define LIB_GIMBAL_DEF_H

#include "lib_axis_lite_def.h"
#include "lib_math_types.h"

/** @brief 只存单轴模型之外的参数。重力一阶矩已乘 g，按坐标方向带符号，零值表示该分量不补偿。 */
typedef struct
{
    float inertia_delta;   // Pitch 总成 Ix - Iz (kg·m²)，Yaw 水平标称惯量仍填在 Axis Lite
    float yaw_gravity_x;   // 不随 Pitch 改变的前向重力一阶矩 (Nm)，含 Pitch 轴心的固定偏距贡献
    float yaw_gravity_y;   // Yaw 全部转动件的左向重力一阶矩 (Nm)，绕 Y 俯仰不改变该分量
    float pitch_gravity_x; // Pitch 总成在机械零位相对 Pitch 轴的前向重力一阶矩 (Nm)
    float pitch_gravity_z; // Pitch 总成在机械零位相对 Pitch 轴的上向重力一阶矩 (Nm)
} LibGimbalParams_s;

/** @brief 同一拍的基座 IMU 和关节观测，基座位于 Yaw 之后、Pitch 之前。 */
typedef struct
{
    quaternion_t base_to_world; // 基座到世界系的单位四元数，世界 +Z 向上
    float yaw_axis_rate;        // 去零偏基座陀螺 Z (rad/s)，绝对角速度在 Yaw 轴上的投影
    float pitch_angle;          // 相对基座机械角 (rad)，水平为零、抬头为正
    float pitch_rate;           // 相对基座机械角速度 (rad/s)，抬头为正
} LibGimbalState_s;

/** @brief 直接传给两个 AxisPidLiteCalculateWithFF 的本拍增量，不含各自原有的单轴前馈。 */
typedef struct
{
    AxisLiteExtraFF_s yaw;   // 变惯量、科氏力矩、倾斜重力矩
    AxisLiteExtraFF_s pitch; // 离心力矩
} LibGimbalFF_s;

#endif
