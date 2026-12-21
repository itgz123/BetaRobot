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

static void TestTorqueLimit(AxisPidLiteMode_e mode, float gear)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .stage = AXIS_LITE_STAGE_NORMAL,
        .mode = mode,
        .params = {.gear_ratio = gear, .inertia = 0.5f},
        .pos_pid = {.kp = 1.0f},
        .vel_pid = {.kp = 1.0f, .ki = 1.0f, .integral_limit = 0.25f, .config_mask = PID_ENABLE_INTEGRAL_LIMIT},
    };
    const AxisLiteRef_s ref = {.position = 0.5f, .speed = 0.5f, .acceleration = 4.0f};
    AxisLiteState_s state = {0};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 3.0f / gear);
    axis.vel_pid.i_out = 0.1f;
    now_us += 2000;
    const float requested = AxisPidLiteCalculate(&axis, &state, &ref);
    assert(axis.vel_pid.i_out > 0.1f);
    CheckNear(AxisPidLiteLimitTorque(&axis, requested, 1.0f, 2.0f), 2.0f / gear);
    CheckNear(axis.vel_pid.i_out, 0.1f - 0.004f * 1.1f);
    state.speed = 3.0f * gear;
    now_us += 2000;
    const float recovered = AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(axis.params.inertia_ff, 2.0f);
    CheckNear(AxisPidLiteLimitTorque(&axis, recovered, 1.0f, 2.0f), recovered);
    assert(axis.vel_pid.i_term < 0.0f);
    AxisPidLiteResetFeedback(&axis);
    assert(!axis.pid_seeded && axis.vel_pid.i_out == 0.0f);
    now_us += 100000;
    AxisPidLiteCalculate(&axis, &state, &ref);
    assert(axis.vel_pid.dt == 0.0f && axis.vel_pid.i_out == 0.0f);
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

/** @brief 验证重力相位按输出侧实测角计算、常量偏置不随角度变化，等待时也生效。 */
static void TestGravityModel(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .stage = AXIS_LITE_STAGE_FIXED_TORQUE,
        .delay_ms = 500,
        .params = {.gear_ratio = 2.0f, .gravity = 1.2f, .gravity_offset = 0.3f, .torque_bias = -0.2f},
    };
    AxisLiteState_s state = {.position = 0.6f};
    const AxisLiteRef_s ref = {.position = -1.0f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.5f);
    state.position += M_PI;
    now_us += 500000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), -0.1f);
}

/** @brief 验证正反向 tanh 只平滑库仑项、零速无补偿，速度尺度为零时取符号极限。 */
static void TestFriction(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .stage = AXIS_LITE_STAGE_NORMAL,
        .params = {.friction_speed_deadband = 0.2f,
                   .friction_coulomb_pos = 0.3f,
                   .friction_coulomb_neg = 0.4f,
                   .friction_viscous_pos = 0.1f,
                   .friction_viscous_neg = 0.2f},
    };
    const AxisLiteState_s state = {.speed = -2.0f};
    AxisLiteRef_s ref = {.speed = 0.1f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.3f * tanhf(0.5f) + 0.01f);
    ref.speed = -0.1f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), -0.4f * tanhf(0.5f) - 0.02f);
    ref.speed = 0.0f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.0f);
    config.params.friction_speed_deadband = 0.0f;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    ref.speed = -0.1f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), -0.42f);
}

/** @brief NORMAL 按恒 jerk 外推，TUNE 按正弦相位提前；两者的反馈目标仍取当前拍。 */
static void TestFeedforwardDelay(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .stage = AXIS_LITE_STAGE_NORMAL,
        .params = {.feedforward_delay_s = 0.01f, .inertia = 0.5f, .friction_viscous_pos = 1.0f},
        .pos_pid.kp = 2.0f,
        .vel_pid.kp = 3.0f,
    };
    const AxisLiteState_s state = {0};
    AxisLiteRef_s ref = {.position = 0.25f, .speed = 1.0f, .acceleration = 2.0f, .jerk = 100.0f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 3.0f * 1.5f + 1.5f + 1.025f);
    CheckNear(axis.vel_pid.error, 1.5f);
    ref.jerk = 0.0f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 3.0f * 1.5f + 1.0f + 1.02f);

    config.stage = AXIS_LITE_STAGE_TUNE;
    config.sine_params = (SineParam_s){.freq = 1.0f, .amplitude = 0.5f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(axis.vel_pid.error, M_PI);
    CheckNear(axis.params.friction_ff, M_PI * cosf(M_2PI * 0.01f));
    CheckNear(axis.params.inertia_ff, -M_PI * M_PI * sinf(M_2PI * 0.01f));
}

/** @brief 验证直流力矩不衰减、中心频率衰减 20 dB、失能复位和奈奎斯特频率校验。 */
static void TestTorqueNotch(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .stage = AXIS_LITE_STAGE_NORMAL,
        .params = {.gravity = 0.5f, .inertia = 1.0f},
        .notch = {.sample_hz = 500.0f, .frequency_hz = 50.0f, .quality = 4.0f, .depth_db = 20.0f},
    };
    const AxisLiteState_s state = {0};
    AxisLiteRef_s ref = {0};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.5f);
    for (int step = 0; step < 300; ++step)
    {
        now_us += 2000;
        ref.acceleration = sinf(M_2PI * (float)(step % 10) / 10.0f);
        const float torque = AxisPidLiteCalculate(&axis, &state, &ref);
        if (step >= 250)
            CheckNear(torque, 0.5f + 0.1f * ref.acceleration);
    }
    AxisPidLiteResetFeedback(&axis);
    ref.acceleration = 1.0f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 1.5f);
    config.notch.frequency_hz = 250.0f;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.notch.depth_db = 0.0f;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    ref.acceleration = -1.0f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), -0.5f);
}

int main(void)
{
    TestGravityModel();
    TestFriction();
    TestFeedforwardDelay();
    TestTorqueNotch();
    TestParallelFeedback();
    TestIndependentIntegrals();
    TestTorqueLimit(AXIS_PID_LITE_CASCADE, 2.0f);
    TestTorqueLimit(AXIS_PID_LITE_PARALLEL, -2.0f);
    TestModes();
}
