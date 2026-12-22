/**
 * @file lib_gimbal.c
 * @brief 基于 Pitch 机械角的变惯量、速度耦合与基座重力投影。
 */
#include "app_cfg.h"
#ifdef LIB_GIMBAL_USED

#include "lib_gimbal.h"
#include "lib_math.h"

/** @brief J(θ) = J0 + ΔJ sin²θ；两项速度力矩共用 dJ/dθ，重力补偿取重力一阶矩与世界向上方向叉乘的 Z 分量。 */
LibGimbalFF_s LibGimbalFeedforward(const LibGimbalParams_s *params, const LibGimbalState_s *state)
{
    float sin_pitch, cos_pitch;
    Lib_Math_SinCos(state->pitch_angle, &sin_pitch, &cos_pitch);
    const float inertia_slope = 2.0f * params->inertia_delta * sin_pitch * cos_pitch;
    const float slope_rate = inertia_slope * state->yaw_axis_rate;
    const vector3_t up = Lib_Math_QuatRotateVector(Lib_Math_QuatConjugate(state->base_to_world), (vector3_t){.z = 1.0f});
    const float gravity_x = params->yaw_gravity_x + params->pitch_gravity_x * cos_pitch - params->pitch_gravity_z * sin_pitch;

    return (LibGimbalFF_s){
        .yaw = {
            .gravity_torque = gravity_x * up.y - params->yaw_gravity_y * up.x,
            .inertia_delta = params->inertia_delta * sin_pitch * sin_pitch,
            .velocity_torque = slope_rate * state->pitch_rate,
        },
        .pitch = {.velocity_torque = -0.5f * slope_rate * state->yaw_axis_rate},
    };
}

#endif
