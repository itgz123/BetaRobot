/** @file test_gimbal.c 双轴前馈的符号、投影及退化条件回归。 */
#include "lib_gimbal.h"
#include "lib_math.h"
#include <assert.h>

/** @brief 单精度解析结果比较。 */
static void CheckNear(float actual, float expected)
{
    assert(Lib_Math_Fabs(actual - expected) < 1e-5f);
}

/** @brief 机械角 45° 时 dJ/dθ = ΔJ；反向只改变速度乘积项，不改变平方项。 */
static void TestInertia(void)
{
    const LibGimbalParams_s params = {.inertia_delta = -0.01f};
    LibGimbalState_s state = {.base_to_world.w = 1.0f, .pitch_angle = M_PI / 4.0f, .pitch_rate = 2.0f, .yaw_axis_rate = 4.0f};
    LibGimbalFF_s extra = LibGimbalFeedforward(&params, &state);
    CheckNear(extra.yaw.inertia_delta, -0.005f);
    CheckNear(extra.yaw.velocity_torque, -0.08f);
    CheckNear(extra.pitch.velocity_torque, 0.08f);
    state.yaw_axis_rate = -4.0f;
    extra = LibGimbalFeedforward(&params, &state);
    CheckNear(extra.yaw.velocity_torque, 0.08f);
    CheckNear(extra.pitch.velocity_torque, 0.08f);
    state.pitch_angle = -M_PI / 4.0f;
    extra = LibGimbalFeedforward(&params, &state);
    CheckNear(extra.yaw.inertia_delta, -0.005f);
    CheckNear(extra.yaw.velocity_torque, -0.08f);
    CheckNear(extra.pitch.velocity_torque, -0.08f);
    state.pitch_angle = 0.0f;
    extra = LibGimbalFeedforward(&params, &state);
    CheckNear(extra.yaw.inertia_delta, 0.0f);
    CheckNear(extra.yaw.velocity_torque, 0.0f);
    CheckNear(extra.pitch.velocity_torque, 0.0f);
}

/** @brief 水平基座转航向不产生重力矩；分别验证横滚、俯仰与 Pitch 总成绕负 Y 轴转动的方向。 */
static void TestGravity(void)
{
    const LibGimbalParams_s params = {.yaw_gravity_x = 0.2f, .yaw_gravity_y = -0.3f, .pitch_gravity_x = 0.6f, .pitch_gravity_z = 0.1f};
    LibGimbalState_s state = {.base_to_world = Lib_Math_EulerToQuat((euler_t){.yaw = 1.2f})};
    CheckNear(LibGimbalFeedforward(&params, &state).yaw.gravity_torque, 0.0f);
    state.base_to_world = Lib_Math_EulerToQuat((euler_t){.roll = M_PI / 6.0f, .yaw = 1.2f});
    CheckNear(LibGimbalFeedforward(&params, &state).yaw.gravity_torque, 0.4f);
    state.pitch_angle = M_PI / 2.0f;
    CheckNear(LibGimbalFeedforward(&params, &state).yaw.gravity_torque, 0.05f);
    state.base_to_world = Lib_Math_EulerToQuat((euler_t){.pitch = M_PI / 6.0f});
    CheckNear(LibGimbalFeedforward(&params, &state).yaw.gravity_torque, -0.15f);
}

/** @brief App 默认零参数在非水平、两轴同时运动时也不增加任何前馈。 */
static void TestZeroParameters(void)
{
    const LibGimbalParams_s params = {0};
    const LibGimbalState_s state = {.base_to_world = Lib_Math_EulerToQuat((euler_t){.pitch = 0.1f, .roll = -0.2f}),
                                    .pitch_angle = 0.5f, .pitch_rate = 1.2f, .yaw_axis_rate = 10.0f};
    const LibGimbalFF_s extra = LibGimbalFeedforward(&params, &state);
    assert(extra.yaw.inertia_delta == 0 && extra.yaw.velocity_torque == 0 && extra.yaw.gravity_torque == 0);
    assert(extra.pitch.inertia_delta == 0 && extra.pitch.velocity_torque == 0 && extra.pitch.gravity_torque == 0);
}

/** @brief 主机回归入口。 */
int main(void)
{
    TestZeroParameters();
    TestInertia();
    TestGravity();
}
