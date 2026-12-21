/** @file lib_axis_model.c
 *  @brief 独立重力模型和分方向摩擦模型。各阶段的前馈组合由 AxisLiteStep 处理。
 */
#include "lib_axis_lite.h"
#include "lib_math.h"
#include <math.h>

/** @brief 由实测物理角 (rad) 求输出侧重力矩 (Nm)，不含闭环、滤波或限幅。 */
float AxisLiteGravity(float angle, float gravity, float gravity_offset, float torque_bias)
{
    return gravity * Lib_Math_Cos(angle - gravity_offset) + torque_bias;
}

/**
 * @brief 按参考速度计算输出侧摩擦补偿 (Nm)，正反向分别选库仑幅值和黏性系数。
 * @param speed 输出侧参考速度 (rad/s)，不是电机实测速率；避免将反馈噪声引入前馈。
 * @note 零速和 NONE 均返回 0。线性或 tanh 只平滑库仑项，黏性项始终正比于速度。
 */
float AxisLiteFriction(const AxisLiteParams_s *params, float speed)
{
    if (!params || speed == 0.0f || params->friction_mode == AXIS_FRICTION_NONE)
        return 0.0f;
    const float coulomb = speed > 0.0f ? params->friction_coulomb_pos : -params->friction_coulomb_neg;
    const float viscous = speed > 0.0f ? params->friction_viscous_pos : params->friction_viscous_neg;
    float scale = 1.0f;
    if (params->friction_speed_deadband > 0.0f)
    {
        const float ratio = fabsf(speed) / params->friction_speed_deadband;
        scale = params->friction_mode == AXIS_FRICTION_TANH ? tanhf(ratio) : fminf(ratio, 1.0f);
    }
    return coulomb * scale + viscous * speed;
}
