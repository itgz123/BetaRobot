#include "lib_axis_pid_lite.h"
#include "lib_math_scalar.h"
#include "bsp_dwt.h"
#include "drv_vofa.h"
#include <assert.h>

static uint64_t now_us;
static float channels[VOFA_CHANNELS + 1];

uint64_t DWT_GetTimeUs(void)
{
    return now_us;
}

void VofaSetChannel(uint8_t channel, float value)
{
    assert(channel > 0 && channel <= VOFA_CHANNELS);
    channels[channel] = value;
}

static void CheckNear(float actual, float expected)
{
    assert(Lib_Math_Fabs(actual - expected) < 1e-5f);
}

static void TestParallelFeedback(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .stage = AXIS_LITE_STAGE_NORMAL,
        .mode = AXIS_PID_LITE_PARALLEL,
        .params = {.gear_ratio = 2.0f, .gravity = 1.0f, .inertia = 0.5f, .friction_coulomb_pos = 0.2f, .friction_viscous_pos = 0.1f},
        .pos_pid = {.kp = 3.0f},
        .vel_pid = {.kp = 2.0f},
        .error_normalize_enable = 1,
        .error_normalize_range = M_2PI,
        .vofa_enable = AXIS_PID_LITE_VOFA_BASE,
    };
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisLiteState_s state = {.speed = -2.0f};
    AxisLiteRef_s ref = {.position = 0.5f, .speed = 2.0f, .acceleration = 4.0f};
    float torque = AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(channels[10], 3.0f * 0.5f);
    CheckNear(channels[11], 2.0f * (2.0f + 1.0f));
    CheckNear(torque, (1.5f + 6.0f + 1.0f + 2.0f + 0.4f) / 2.0f);
    CheckNear(channels[12], torque);

    state.position = 2.0f * (M_PI - 0.1f);
    ref.position = -M_PI + 0.1f;
    now_us += 2000;
    torque = AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(axis.pos_pid.error, 0.2f);
    CheckNear(torque, (3.0f * 0.2f + 6.0f + axis.params.total_ff) / 2.0f);
}

static void TestIndependentIntegrals(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .stage = AXIS_LITE_STAGE_NORMAL,
        .mode = AXIS_PID_LITE_PARALLEL,
        .dt_max = 0.01f,
        .pos_pid = {.ki = 2.0f, .kd = 0.5f},
        .vel_pid = {.ki = 3.0f, .kd = 1.0f},
    };
    AxisLiteState_s state = {0};
    AxisLiteRef_s ref = {.position = 2.0f, .speed = -1.0f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.0f);
    now_us += 50000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.01f);
    CheckNear(axis.pos_pid.i_out, 0.04f);
    CheckNear(axis.vel_pid.i_out, -0.03f);

    axis.pos_pid.i_out = NAN;
    now_us += 2000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.0f);
    assert(!axis.pid_seeded && axis.pos_pid.i_out == 0.0f && axis.vel_pid.i_out == 0.0f);
    ref.position = 1.0f;
    now_us += 2000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), -0.002f);
}

static void TestModes(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .stage = AXIS_LITE_STAGE_NORMAL,
        .params.gravity = 1.0f,
        .pos_pid.kp = 4.0f,
        .vel_pid.kp = 3.0f,
    };
    AxisLiteState_s state = {.speed = 1.0f};
    AxisLiteRef_s ref = {.position = 0.5f, .speed = 2.0f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 3.0f * (4.0f * 0.5f + 2.0f - 1.0f) + 1.0f);

    config.mode = AXIS_PID_LITE_PARALLEL;
    config.stage = AXIS_LITE_STAGE_IDENTIFY_FRICTION_CV;
    config.friction_cv_params.speed = 2.0f;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 4.0f);
    CheckNear(axis.pos_pid.output, 0.0f);

    config.stage = AXIS_LITE_STAGE_TUNE;
    config.sine_params.amplitude = 0.5f;
    config.sine_params.freq = 1.0f;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 3.0f * (M_PI - 1.0f) + 1.0f);
    config.mode = (AxisPidLiteMode_e)99;
    assert(AxisPidLiteInit(&axis, &config) == -1);
}

int main(void)
{
    TestParallelFeedback();
    TestIndependentIntegrals();
    TestModes();
}
