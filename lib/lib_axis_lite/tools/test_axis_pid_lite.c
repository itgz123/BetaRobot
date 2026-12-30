#include "lib_axis_pid_lite.h"
#include "lib_math_scalar.h"
#include "bsp_dwt.h"
#include "drv_vofa.h"
#include <assert.h>
#include <stddef.h>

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
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .ff_mask = AXIS_LITE_FF_ALL,
        .loop = AXIS_PID_LITE_PARALLEL,
        .params = {.gear_ratio = 2.0f, .gravity = 1.0f, .inertia = 0.5f, .friction_coulomb_pos = 0.2f, .friction_viscous_pos = 0.1f},
        .pos_pid = {.kp = 3.0f},
        .vel_pid = {.kp = 2.0f},
        .error_normalize_enable = 1,
        .error_normalize_range = M_2PI,
        .vofa_enable = true,
    };
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisLiteState_s state = {.speed = -2.0f};
    AxisLiteRef_s ref = {.position = 0.5f, .speed = 2.0f, .acceleration = 4.0f, .jerk = 8.0f};
    float torque = AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(channels[7], 8.0f);
    CheckNear(channels[8], 1.0f);
    CheckNear(channels[9], 2.0f);
    CheckNear(channels[10], 0.4f);
    CheckNear(channels[11], 7.5f);
    CheckNear(torque, (1.5f + 6.0f + 1.0f + 2.0f + 0.4f) / 2.0f);
    CheckNear(channels[12], 0.0f);
    CheckNear(channels[13], torque);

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
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .ff_mask = AXIS_LITE_FF_ALL,
        .loop = AXIS_PID_LITE_PARALLEL,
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
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .ff_mask = AXIS_LITE_FF_ALL,
        .loop = mode,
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
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .ff_mask = AXIS_LITE_FF_ALL,
        .params.gravity = 1.0f,
        .pos_pid.kp = 4.0f,
        .vel_pid.kp = 3.0f,
    };
    AxisLiteState_s state = {.speed = 1.0f};
    AxisLiteRef_s ref = {.position = 0.5f, .speed = 2.0f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 3.0f * (4.0f * 0.5f + 2.0f - 1.0f) + 1.0f);

    config.loop = AXIS_PID_LITE_VELOCITY;
    config.excitation = AXIS_LITE_EXC_CV;
    config.friction_cv_params = (FrictionCvParam_s){.speeds = {2.0f}, .num_speeds = 1};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 4.0f);
    CheckNear(axis.pos_pid.output, 0.0f);

    config.excitation = AXIS_LITE_EXC_SINE;
    config.sine_params.amplitude = 0.5f;
    config.sine_params.freq = 1.0f;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), -2.0f);
    config.loop = (AxisPidLiteMode_e)99;
    assert(AxisPidLiteInit(&axis, &config) == -1);
}

/** @brief 验证等待期按输出侧实测角补重力，相对相位转过 π/2 后重力矩为零。 */
static void TestGravityModel(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_NONE,
        .ff_mask = AXIS_LITE_FF_GRAVITY,
        .loop = AXIS_PID_LITE_OPEN,
        .delay_ms = 500,
        .params = {.gear_ratio = 2.0f, .gravity = 1.2f, .gravity_offset = 0.3f},
    };
    AxisLiteState_s state = {.position = 0.6f};
    const AxisLiteRef_s ref = {.position = -1.0f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.6f);
    state.position += M_PI;
    now_us += 500000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.0f);
}

/** @brief 验证正反向 tanh 只平滑库仑项、零速无补偿，速度尺度为零时取符号极限。 */
static void TestFriction(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .ff_mask = AXIS_LITE_FF_ALL,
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

/** @brief 机械角独立于世界角，查表替代库仑常量，零速保留偏置，端点钳位且不外推。 */
static void TestLoadTable(void)
{
    AxisLiteLoadPoint_s points[] = {{.encoder = 1.0f, .bias = -0.02f, .coulomb = 0.1f},
                                    {.encoder = 2.0f, .bias = 0.02f, .coulomb = 0.2f},
                                    {.encoder = 4.0f, .bias = 0.06f, .coulomb = 0.4f}};
    AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .loop = AXIS_PID_LITE_OPEN,
        .ff_mask = AXIS_LITE_FF_GRAVITY | AXIS_LITE_FF_FRICTION,
        .vofa_enable = true,
        .params = {.gravity = 0.5f, .load_table = {.points = points, .count = 3},
                   .friction_speed_deadband = 0.1f, .friction_coulomb_pos = 0.8f, .friction_coulomb_neg = 0.9f,
                   .friction_viscous_pos = 0.1f, .friction_viscous_neg = 0.2f},
    };
    AxisPidLiteInstance axis;
    AxisLiteState_s state = {.encoder = 3.0f, .speed = -0.2f};
    AxisLiteRef_s ref = {.speed = 0.1f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.54f + 0.3f * tanhf(1.0f) + 0.01f);
    CheckNear(channels[8], 0.5f);
    CheckNear(channels[10], 0.04f + 0.3f * tanhf(1.0f) + 0.01f);
    CheckNear(channels[11], 0.0f);
    ref.speed = -0.1f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.54f - 0.3f * tanhf(1.0f) - 0.02f);
    ref.speed = 0.0f;
    state.encoder = 0.5f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.48f);
    state.encoder = 5.0f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.56f);
    state.encoder = 2.0f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), 0.52f);
    config.excitation = AXIS_LITE_EXC_NONE;
    config.delay_ms = 100;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    for (int repeat = 0; repeat < 2; ++repeat)
    {
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.5f);
        CheckNear(channels[10], 0.0f);
        now_us += 100000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.52f);
        AxisPidLiteResetFeedback(&axis);
    }
    config.ff_mask = AXIS_LITE_FF_GRAVITY;
    config.delay_ms = 0;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.5f);
    points[2].encoder = 2.0f;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.params.load_table.count = 1;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.params.load_table.count = 2;
    config.params.load_table.points = NULL;
    assert(AxisPidLiteInit(&axis, &config) == -1);
}

/** @brief 外部指令按恒 jerk 外推，内部正弦 按正弦相位提前；两者的反馈目标仍取当前拍。 */
static void TestFeedforwardDelay(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .ff_mask = AXIS_LITE_FF_ALL,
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

    config.excitation = AXIS_LITE_EXC_SINE;
    config.sine_params = (SineParam_s){.freq = 1.0f, .amplitude = 0.5f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(axis.vel_pid.error, 0.0f);
    CheckNear(axis.params.friction_ff, M_PI * sinf(M_2PI * 0.01f));
    CheckNear(axis.params.inertia_ff, M_PI * M_PI * cosf(M_2PI * 0.01f));
}

/** @brief 即使跨过延时边界才收到首拍，也应从此刻实测角零速出发；再次使能重新取起点。 */
static void TestSineStart(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_OPEN,
        .excitation = AXIS_LITE_EXC_SINE,
        .delay_ms = 100,
        .sine_params = {.freq = 1.0f, .amplitude = 0.25f},
        .vofa_enable = true,
    };
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisLiteState_s state = {0};
    for (int repeat = 0; repeat < 2; ++repeat)
    {
        AxisPidLiteCalculate(&axis, &state, NULL);
        now_us += 101000;
        state.position += 0.1f;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[4], state.position);
        CheckNear(channels[5], 0.0f);
        CheckNear(channels[6], M_PI * M_PI);
        now_us += 250000;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[4], state.position + 0.25f);
        CheckNear(channels[5], M_PI / 2.0f);
        CheckNear(channels[6], 0.0f);
        CheckNear(channels[7], -2.0f * M_PI * M_PI * M_PI);
        CheckNear(channels[14], 1.0f);
        CheckNear(channels[15], 0.25f);
        now_us += 250000;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[4], state.position + 0.5f);
        CheckNear(channels[5], 0.0f);
        CheckNear(channels[6], -M_PI * M_PI);
        AxisPidLiteResetFeedback(&axis);
    }
}

/** @brief 位置逐频循环、跨档预览和失能复位。 */
static void TestSineLevels(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_OPEN,
        .excitation = AXIS_LITE_EXC_POSITION_SINE_SWEEP,
        .ff_mask = AXIS_LITE_FF_INERTIA | AXIS_LITE_FF_DELAY,
        .params = {.inertia = 1.0f, .feedforward_delay_s = 0.01f},
        .sine_sweep_params = {.start_freq = 1.5f, .freq_step = 1.0f, .num_freqs = 3, .duration = 20.0f, .amplitude_start = 0.08f},
        .vofa_enable = true,
    };
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisLiteState_s state = {.position = 0.1f};
    const uint64_t start_us = now_us;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[14], 1.5f);
    state.position = 0.15f;
    for (uint8_t index = 1; index <= 3; ++index)
    {
        const float next = 1.5f + (float)(index % 3u);
        const float omega = M_2PI * next;
        now_us = start_us + index * 20000000u - 10000u;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[14], 0.5f + index);
        CheckNear(channels[9], 0.08f * omega * omega);
        now_us += 10000u;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[4], 0.1f);
        CheckNear(channels[5], 0.0f);
        CheckNear(channels[6], 0.08f * omega * omega);
        CheckNear(channels[14], next);
        CheckNear(channels[15], 20.0f * index);
    }
    AxisPidLiteResetFeedback(&axis);
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[4], state.position);
    CheckNear(channels[14], 1.5f);
    CheckNear(channels[15], 0.0f);
    config.sine_sweep_params.duration = 1;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.sine_sweep_params.duration = 0;
    assert(AxisPidLiteInit(&axis, &config) == -1);
}

/** @brief 验证直流力矩不衰减、中心频率衰减 20 dB、失能复位和奈奎斯特频率校验。 */
static void TestTorqueNotch(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .ff_mask = AXIS_LITE_FF_ALL,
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

/** @brief 遍历全部掩码；开环仍可用外部轨迹，延迟位本身不产生力矩。 */
static void TestFeedforwardMask(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .loop = AXIS_PID_LITE_OPEN,
        .delay_ms = 5000,
        .params = {.gravity = 1.5f, .friction_viscous_pos = 1.0f, .inertia = 2.0f, .feedforward_delay_s = 0.1f},
        .pos_pid.kp = 10.0f,
        .vel_pid.kp = 5.0f,
    };
    const AxisLiteState_s state = {.speed = -2.0f};
    const AxisLiteRef_s ref = {.position = 2.0f, .speed = 1.0f, .acceleration = 3.0f, .jerk = 10.0f};
    for (uint8_t mask = 0; mask <= AXIS_LITE_FF_ALL; ++mask)
    {
        config.ff_mask = mask;
        assert(AxisPidLiteInit(&axis, &config) == 0);
        const bool preview = (mask & AXIS_LITE_FF_DELAY) != 0;
        const float gravity = (mask & AXIS_LITE_FF_GRAVITY) ? 1.5f : 0.0f;
        const float friction = (mask & AXIS_LITE_FF_FRICTION) ? (preview ? 1.35f : 1.0f) : 0.0f;
        const float inertia = (mask & AXIS_LITE_FF_INERTIA) ? (preview ? 8.0f : 6.0f) : 0.0f;
        CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), gravity + friction + inertia);
        assert(!axis.pid_seeded);
    }
}

/** @brief 每次使能都检查：仅 EXTERNAL 立即闭环，其余激励等待期间只补重力。 */
static void TestEnableDelay(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_VELOCITY,
        .delay_ms = 100,
        .ff_mask = AXIS_LITE_FF_GRAVITY,
        .params.gravity = 0.2f,
        .vel_pid.kp = 1.0f,
        .friction_cv_params = {.speeds = {0.1f}, .num_speeds = 1},
        .sine_sweep_params = {.start_freq = 1.0f, .duration = 1.0f, .amplitude_start = 0.1f, .num_freqs = 2},
        .benchmark_params = {.step_count = 4, .step_hold_s = 0.1f, .sine_start = -0.1f},
        .jerk_params = {.position_min = -0.2f, .position_max = 0.2f, .num_levels = 1, .levels = {{.vmax = 0.25f, .amax = 1.0f, .jmax = 10.0f}}},
    };
    const AxisLiteRef_s ref = {.speed = 1.0f};
    for (uint8_t source = AXIS_LITE_EXC_NONE; source <= AXIS_LITE_EXC_BENCHMARK; ++source)
    {
        config.excitation = (AxisLiteExcitation_e)source;
        assert(AxisPidLiteInit(&axis, &config) == 0);
        for (int repeat = 0; repeat < 2; ++repeat)
        {
            AxisLiteState_s state = {.speed = -0.5f};
            const bool external = source == AXIS_LITE_EXC_EXTERNAL;
            CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), external ? 1.7f : 0.2f);
            assert(axis.pid_seeded == external);
            now_us += 99999;
            CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), external ? 1.7f : 0.2f);
            state.position = repeat ? -0.1f : 0.1f;
            now_us += 1;
            AxisPidLiteCalculate(&axis, &state, &ref);
            assert(axis.pid_seeded);
            if (!external)
                CheckNear(axis.base_angle, state.position);
            AxisPidLiteResetFeedback(&axis);
            now_us += 2000000;
        }
    }
}

/** @brief 非默认起始通道：等待只补重力，扫频区分瞬时频率和间隔，失能刷新实测且不残留输出。 */
static void TestVofaFrame(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_OPEN,
        .excitation = AXIS_LITE_EXC_TORQUE_CHIRP,
        .ff_mask = AXIS_LITE_FF_GRAVITY,
        .params = {.gear_ratio = 2.0f, .gravity = 0.6f, .gravity_offset = 0.2f},
        .delay_ms = 100,
        .chirp_params = {.start_freq = 1.0f, .end_freq = 5.0f, .duration = 1.0f, .interval = 0.5f, .amplitude_start = 0.2f},
        .vofa_enable = true,
        .vofa_base_ch = 3,
    };
    AxisLiteState_s state = {.position = 0.4f, .speed = -0.6f, .torque = 0.1f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    for (unsigned channel = 1; channel <= VOFA_CHANNELS; ++channel)
        channels[channel] = -99.0f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.3f);
    CheckNear(channels[10], 0.6f);
    CheckNear(channels[14], 0.0f);
    CheckNear(channels[15], 0.3f);
    CheckNear(channels[16], 0.0f);
    CheckNear(channels[17], 0.0f);
    now_us += 350000;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[14], 0.2f * sinf(0.75f * M_PI));
    CheckNear(channels[16], 2.0f);
    CheckNear(channels[17], 0.25f);
    now_us += 1000000;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[14], 0.0f);
    CheckNear(channels[16], 0.0f);
    AxisPidLiteResetFeedback(&axis);
    state.position = 1.2f;
    AxisPidLiteVofaDisabled(&axis, &state);
    CheckNear(channels[3], 0.6f);
    CheckNear(channels[4], -0.3f);
    CheckNear(channels[5], 0.2f);
    for (unsigned channel = 6; channel <= 17; ++channel)
        CheckNear(channels[channel], 0.0f);
    CheckNear(channels[2], -99.0f);
    CheckNear(channels[18], -99.0f);
    state.torque = INFINITY;
    AxisPidLiteVofaDisabled(&axis, &state);
    CheckNear(channels[5], -999999.0f);
    axis.vofa_enable = false;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[10], 0.0f);
}

/** @brief 检查无前馈时的零力矩、脉冲时序以及失能后重新等待和取起点。 */
static void TestPulseRestart(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_OPEN,
        .params.gravity = 1.0f,
        .delay_ms = 100,
        .pulse_params = {.amplitude = -0.3f, .duration = 0.05f, .interval = 0.1f},
    };
    AxisLiteState_s state = {0};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.0f);
    config.excitation = AXIS_LITE_EXC_TORQUE_PULSE;
    config.ff_mask = AXIS_LITE_FF_GRAVITY;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    for (int repeat = 0; repeat < 2; ++repeat)
    {
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), cosf(state.position));
        state.position += 0.2f;
        now_us += 100000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), cosf(state.position) - 0.3f);
        CheckNear(axis.base_angle, state.position);
        CheckNear(axis.params.friction_ff, 0.0f);
        now_us += 51000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), cosf(state.position));
        now_us += 99000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), cosf(state.position) - 0.3f);
        AxisPidLiteResetFeedback(&axis);
    }
}

/** @brief 三类力矩扫频都能同时运行位置保持，且不污染模型力矩。 */
static void TestTorqueExcitation(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_CASCADE,
        .pos_pid.kp = 2.0f,
        .vel_pid.kp = 3.0f,
        .chirp_params = {.start_freq = 1.0f, .end_freq = 1.0f, .amplitude_start = 0.2f, .duration = 1.0f, .interval = 0.5f},
        .multi_sine_params = {.amplitude_start = 0.2f, .amplitude_end = 0.2f, .duration = 1.0f, .num_freqs = 2},
        .sine_sweep_params = {.amplitude_start = 0.2f, .start_freq = 1.0f, .duration = 1.0f, .interval = 0.5f, .num_freqs = 1},
    };
    const AxisLiteExcitation_e sources[] = {AXIS_LITE_EXC_TORQUE_CHIRP, AXIS_LITE_EXC_TORQUE_MULTISINE, AXIS_LITE_EXC_TORQUE_SINE_SWEEP};
    for (unsigned index = 0; index < sizeof(sources) / sizeof(sources[0]); ++index)
    {
        config.excitation = sources[index];
        AxisLiteState_s state = {.position = 0.4f};
        assert(AxisPidLiteInit(&axis, &config) == 0);
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.0f);
        now_us += 250000;
        state.position += 0.1f;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.6f + 0.2f);
        CheckNear(axis.injection_torque, 0.2f);
        CheckNear(axis.params.total_ff, 0.0f);
        now_us += 1000000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.6f + (sources[index] == AXIS_LITE_EXC_TORQUE_MULTISINE ? 0.2f : 0.0f));
        now_us += 500000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.6f + (sources[index] == AXIS_LITE_EXC_TORQUE_MULTISINE ? -0.2f : 0.2f));
    }
}

/** @brief 对照直接求和验证多正弦变幅；逐频扫频依次检查首、中、末频点及下一轮。 */
static void TestFrequencyAmplitudes(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_OPEN,
        .excitation = AXIS_LITE_EXC_TORQUE_MULTISINE,
        .vofa_enable = true,
        .multi_sine_params = {.amplitude_start = 0.3f, .amplitude_end = 0.1f, .duration = 1.0f, .num_freqs = 3},
        .sine_sweep_params =
            {.start_freq = 1.0f, .freq_step = 1.0f, .amplitude_start = 0.3f, .amplitude_step = -0.1f, .duration = 1.0f, .interval = 0.5f, .num_freqs = 3},
    };
    const AxisLiteState_s state = {0};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    const uint64_t start = now_us;
    for (int sample = 0; sample < 32; ++sample)
    {
        now_us = start + (uint64_t)sample * 62500u;
        const float phase = M_2PI * (float)sample / 16.0f;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.3f * sinf(phase) + 0.2f * sinf(2.0f * phase) + 0.1f * sinf(3.0f * phase));
    }
    config.excitation = AXIS_LITE_EXC_TORQUE_SINE_SWEEP;
    CheckNear(channels[14], 1.0f);
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisPidLiteCalculate(&axis, &state, NULL);
    now_us += 125000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.3f * sinf(M_PI / 4.0f));
    now_us += 1500000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.2f);
    CheckNear(channels[14], 2.0f);
    now_us += 1500000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.1f * sinf(3.0f * M_PI / 4.0f));
    now_us += 1500000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.3f * sinf(M_PI / 4.0f));
}

/** @brief 同频递增振幅，位置与力矩分别检查峰值、间隔和末档回绕。 */
static void TestAmplitudeSweep(void)
{
    AxisPidLiteInstance axis;
    const AxisLiteState_s state = {.position = 0.4f};
    AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_OPEN,
        .vofa_enable = true,
        .sine_sweep_params = {.start_freq = 2.0f, .amplitude_start = 0.05f, .amplitude_step = 0.05f, .duration = 0.5f, .interval = 0.25f, .num_freqs = 3},
    };
    const AxisLiteExcitation_e modes[] = {AXIS_LITE_EXC_TORQUE_SINE_SWEEP, AXIS_LITE_EXC_POSITION_SINE_SWEEP};
    for (unsigned mode = 0; mode < 2; ++mode)
    {
        config.excitation = modes[mode];
        assert(AxisPidLiteInit(&axis, &config) == 0);
        const uint64_t start = now_us;
        for (unsigned i = 0; i < 4; ++i)
        {
            const float amplitude = 0.05f * (float)(1u + i % 3u);
            now_us = start + i * 750000u;
            AxisPidLiteCalculate(&axis, &state, NULL);
            CheckNear(channels[4], state.position);
            CheckNear(channels[5], 0.0f);
            CheckNear(channels[12], 0.0f);
            now_us += 125000;
            AxisPidLiteCalculate(&axis, &state, NULL);
            CheckNear(channels[14], 2.0f);
            CheckNear(channels[12], mode == 0 ? amplitude : 0.0f);
            now_us += 125000;
            AxisPidLiteCalculate(&axis, &state, NULL);
            CheckNear(channels[4], state.position + (mode == 1 ? 2 * amplitude : 0.0f));
            now_us += 250000;
            AxisPidLiteCalculate(&axis, &state, NULL);
            CheckNear(channels[4], state.position);
            CheckNear(channels[5], 0.0f);
            CheckNear(channels[6], 0.0f);
            CheckNear(channels[12], 0.0f);
            CheckNear(channels[14], 0.0f);
        }
    }
}

/** @brief 纯速度环按实际位置换向，最终力矩饱和时同样撤回本拍积分。 */
static void TestVelocityCv(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_VELOCITY,
        .excitation = AXIS_LITE_EXC_CV,
        .vofa_enable = true,
        .friction_cv_params = {.speeds = {1.0f, 2.0f}, .num_speeds = 2, .limit_min = -0.2f, .limit_max = 0.2f},
        .vel_pid = {.kp = 1.0f, .ki = 1.0f},
    };
    AxisLiteState_s state = {0};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 1.0f);
    now_us += 10000;
    const float torque = AxisPidLiteCalculate(&axis, &state, NULL);
    assert(torque > 1.0f);
    CheckNear(AxisPidLiteLimitTorque(&axis, torque, 0.5f, 0.0f), 0.5f);
    CheckNear(axis.vel_pid.i_out, 0.0f);
    state.position = 0.2f;
    now_us += 10000;
    assert(AxisPidLiteCalculate(&axis, &state, NULL) < 0.0f);
    CheckNear(axis.vel_pid.error, -1.0f);
    state.position = -0.2f;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(axis.vel_pid.error, 2.0f);
    CheckNear(channels[14], 2.0f);
    AxisPidLiteResetFeedback(&axis);
    state.position = 0.0f;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 1.0f);
}

/** @brief Yaw 跨过 ±π 时按真实行程换向，验证每档双向、末档回绕和复位。 */
static void TestWrapCv(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_VELOCITY,
        .excitation = AXIS_LITE_EXC_CV,
        .friction_cv_params = {.speeds = {0.2f, 0.4f}, .num_speeds = 2, .wrap_mode = 1, .turns = 0.1f},
        .vel_pid.kp = 1.0f,
    };
    assert(AxisPidLiteInit(&axis, &config) == 0);
    const float angles[] = {3.0f, -3.0f, -2.5f, 3.0f, -2.5f, 3.0f};
    const float expected[] = {0.2f, 0.2f, -0.2f, 0.4f, -0.4f, 0.2f};
    for (unsigned index = 0; index < sizeof(angles) / sizeof(angles[0]); ++index)
    {
        const AxisLiteState_s state = {.position = angles[index]};
        now_us += 2000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), expected[index]);
    }
}

/** @brief 同一实例反复使能，五种基座角下的进场、两端停留、重力和机械位置误差。 */
static void TestEncoderEndpoints(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_JERK,
        .loop = AXIS_PID_LITE_CASCADE,
        .ff_mask = AXIS_LITE_FF_GRAVITY,
        .params.gravity = 0.6f,
        .pos_pid.kp = 3.0f,
        .vel_pid.kp = 1.0f,
        .delay_ms = 100,
        .vofa_enable = true,
        .jerk_params = {.encoder_endpoints = true, .position_min = 2.08f, .position_max = 2.66f, .hold_s = 0.5f, .num_levels = 1,
                        .levels = {{.vmax = 0.1f, .amax = 2.0f, .jmax = 40.0f}}},
    };
    assert(AxisPidLiteInit(&axis, &config) == 0);
    for (int i = -2; i <= 2; ++i)
    {
        AxisPidLiteResetFeedback(&axis);
        const float offset = -2.218f - 0.13f * (float)i;
        AxisLiteState_s state = {.encoder = 2.35f, .position = 2.35f + offset};
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.6f * cosf(state.position));
        assert(!axis.calc_flag);
        now_us += 101000;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[4], state.position);
        CheckNear(channels[5], 0.0f);
        CheckNear(channels[14], 0.0f);
        now_us += (uint64_t)lroundf(axis.jerk_entry.total * 1e6f) + 250000u;
        for (int end = 0; end < 3; ++end)
        {
            const float goal = end == 1 ? 2.08f : 2.66f;
            state.encoder = goal - 0.01f;
            state.position = state.encoder + offset + 0.002f * (float)end;
            AxisPidLiteCalculate(&axis, &state, NULL);
            CheckNear(channels[4] - channels[1] + state.encoder, goal);
            CheckNear(axis.pos_pid.error, 0.01f);
            CheckNear(channels[5], 0.0f);
            CheckNear(channels[8], 0.6f * cosf(state.position));
            now_us += axis.jerk_leg_us[0];
        }
    }

    // CV 仅看机械角换向；世界角一直小于两个机械阈值。
    config.excitation = AXIS_LITE_EXC_CV;
    config.loop = AXIS_PID_LITE_VELOCITY;
    config.delay_ms = 0;
    config.friction_cv_params = (FrictionCvParam_s){.encoder_endpoints = true, .limit_min = 2.08f, .limit_max = 2.66f,
                                                  .speeds = {0.15f, 0.22f}, .num_speeds = 2};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisLiteState_s state = {.encoder = 2.3f, .position = -0.1f};
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[4], state.position);
    CheckNear(channels[5], 0.15f);
    state = (AxisLiteState_s){.encoder = 2.66f, .position = 0.26f};
    now_us += 2000;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[5], -0.15f);
    state = (AxisLiteState_s){.encoder = 2.08f, .position = -0.32f};
    now_us += 2000;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[5], 0.22f);
}

/** @brief 验证限 jerk 激励从静止开始、两端停留、回程反向及开环惯量前馈。 */
static void TestJerkRoundTrip(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_JERK,
        .loop = AXIS_PID_LITE_OPEN,
        .ff_mask = AXIS_LITE_FF_INERTIA,
        .params.inertia = 2.0f,
        .vofa_enable = true,
        .jerk_params = {.position_min = -0.1f, .position_max = 0.3f, .hold_s = 0.2f, .num_levels = 1,
                        .levels = {{.vmax = 0.25f, .amax = 1.0f, .jmax = 10.0f}}},
    };
    const AxisLiteState_s state = {.position = 0.1f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    const uint64_t start = now_us;
    const uint64_t leg = (uint64_t)lroundf(1e6f * (axis.jerk_plan[0].total + config.jerk_params.hold_s));
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.0f);
    const uint64_t entry = (uint64_t)lroundf(1e6f * (axis.jerk_entry.total + config.jerk_params.hold_s));
    CheckNear(channels[4], state.position);
    now_us += 50000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 1.0f);
    now_us = start + entry - 100000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.0f);
    CheckNear(channels[4], 0.3f);
    now_us = start + entry + 50000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -1.0f);
    now_us = start + entry + leg - 100000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.0f);
    CheckNear(channels[4], -0.1f);
    now_us = start + entry + 2 * leg - 100000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.0f);
    CheckNear(channels[4], 0.3f);
}

/** @brief 首档往返两次才切档，跨档预览只提前惯量力矩；末档循环、失能后都回首档。 */
static void TestJerkLevels(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_JERK,
        .loop = AXIS_PID_LITE_OPEN,
        .ff_mask = AXIS_LITE_FF_INERTIA | AXIS_LITE_FF_DELAY,
        .params = {.inertia = 1.0f, .feedforward_delay_s = 0.05f},
        .vofa_enable = true,
        .jerk_params = {.position_min = -0.1f, .position_max = 0.3f, .hold_s = 0.2f, .num_levels = 2,
                        .levels = {{.vmax = 0.1f, .amax = 0.5f, .jmax = 5.0f, .cycles = 2},
                                   {.vmax = 0.25f, .amax = 1.0f, .jmax = 10.0f}}},
    };
    const AxisLiteState_s state = {.position = 0.1f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.25f);
    CheckNear(channels[14], 0.0f);
    const uint64_t start = now_us + (uint64_t)lroundf(1e6f * (axis.jerk_entry.total + config.jerk_params.hold_s));
    const uint64_t second = start + 4u * axis.jerk_leg_us[0];
    const uint64_t restart = second + 2u * axis.jerk_leg_us[1];
    assert(axis.jerk_period_us == restart - start);
    now_us = start + 2u * axis.jerk_leg_us[0];
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.25f);
    assert(axis.jerk_level_index == 0);
    now_us = second - 25000;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.25f);
    CheckNear(channels[14], 1.0f);
    assert(axis.jerk_level_index == 0);
    CheckNear(channels[4], 0.3f);
    CheckNear(channels[5], 0.0f);
    CheckNear(channels[6], 0.0f);
    now_us = second;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.5f);
    CheckNear(channels[14], 2.0f);
    assert(axis.jerk_level_index == 1);
    CheckNear(channels[4], 0.3f);
    now_us = second + axis.jerk_leg_us[1];
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.5f);
    CheckNear(channels[4], -0.1f);
    now_us = restart;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.25f);
    assert(axis.jerk_level_index == 0);
    now_us = second + 10u * axis.jerk_period_us;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.5f);
    assert(axis.jerk_level_index == 1);
    AxisPidLiteResetFeedback(&axis);
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), 0.25f);
    assert(axis.jerk_level_index == 0);
    config.jerk_params.levels[1].amax = 0.0f;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.jerk_params.num_levels = 0;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.jerk_params.num_levels = AXIS_LITE_JERK_MAX_LEVELS + 1;
    assert(AxisPidLiteInit(&axis, &config) == -1);
}

/** @brief 组合激励在机械坐标中往返，跨段前馈预览不得提前改变本拍的标记或位置。 */
static void TestBenchmark(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .excitation = AXIS_LITE_EXC_BENCHMARK,
        .loop = AXIS_PID_LITE_OPEN,
        .ff_mask = AXIS_LITE_FF_INERTIA | AXIS_LITE_FF_DELAY,
        .params = {.inertia = 1.0f, .feedforward_delay_s = 0.05f},
        .vofa_enable = true,
        .jerk_params = {.position_min = 2.0f, .position_max = 2.4f, .hold_s = 0.1f, .num_levels = 1, .encoder_endpoints = true,
                        .levels = {{.vmax = 0.25f, .amax = 1.0f, .jmax = 10.0f}}},
        .benchmark_params = {.step_count = 4, .step_hold_s = 0.2f, .sine_start = 2.1f},
        .sine_sweep_params = {.start_freq = 1.0f, .freq_step = 1.0f, .duration = 1.0f, .interval = 0.25f, .amplitude_start = 0.05f, .num_freqs = 2},
    };
    const AxisLiteState_s state = {.position = 0.2f, .encoder = 2.4f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[14], 0.0f);
    const AxisLiteBenchmarkPlan_s *plan = &axis.benchmark_plan;
    const uint64_t start = now_us + 100000u;
    const uint64_t steps = start + axis.jerk_period_us;
    const uint64_t sweep = steps + 8u * plan->step_us + plan->transfer_us;
    now_us = steps - 25000u;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.25f);
    CheckNear(channels[14], 1.0f);
    for (unsigned i = 1; i <= 8; ++i)
    {
        now_us = steps + i * plan->step_us - 100000u;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[14], -(float)i);
        CheckNear(channels[4] - channels[1] + state.encoder, 2.0f + 0.1f * (float)(i <= 4 ? 4 - i : i - 4));
        CheckNear(channels[5], 0.0f);
        CheckNear(channels[6], 0.0f);
        CheckNear(channels[7], 0.0f);
    }
    now_us = sweep - 25000u;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[14], 0.0f);
    CheckNear(channels[4], -0.1f);
    assert(channels[9] > 1.0f);
    for (unsigned i = 0; i < 2; ++i)
    {
        now_us = sweep + i * 1250000u + 500000u / (i + 1u);
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[14], 101.0f + (float)i);
        CheckNear(channels[4], 0.0f);
        now_us = sweep + i * 1250000u + 1100000u;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(channels[14], 0.0f);
        CheckNear(channels[4], -0.1f);
    }
    assert(start + plan->period_us == sweep + 2500000u + plan->transfer_us);
    now_us = start + plan->period_us - 25000u;
    CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), -0.25f);
    CheckNear(channels[14], 0.0f);
    now_us += 25000u;
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[14], 1.0f);
    CheckNear(channels[4], 0.2f);
    AxisPidLiteResetFeedback(&axis);
    AxisPidLiteCalculate(&axis, &state, NULL);
    CheckNear(channels[14], 0.0f);
    config.benchmark_params.sine_start = 2.35f;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.benchmark_params.sine_start = 2.1f;
    config.benchmark_params.step_count = 0;
    assert(AxisPidLiteInit(&axis, &config) == -1);
}

/** @brief 用上 Pitch 的刚体模型验证初始化求 K、外部参考首拍生效和模型前馈只叠加一次。 */
static void TestLqrDesign(void)
{
    AxisPidLiteInstance axis;
    AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_LQR,
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .delay_ms = 5000,
        .ff_mask = AXIS_LITE_FF_ALL,
        .params = {.inertia = 0.015f, .gear_ratio = 2.0f, .gravity = 0.3f, .gravity_offset = 0.2f, .friction_viscous_pos = 0.1f},
        .lqr = {.sample_period_s = 0.002f, .q_position = 900.0f, .q_speed = 0.1f, .q_integral = 3600.0f, .r_torque = 1.0f, .integral_limit_nm = 0.25f},
        .pos_pid.kp = 500.0f,
        .vel_pid.kp = 100.0f,
        .vofa_enable = true,
    };
    const AxisLiteState_s state = {.position = 0.4f, .speed = -0.2f};
    const AxisLiteRef_s ref = {.position = 0.3f, .speed = 0.4f, .acceleration = 2.0f};
    assert(AxisPidLiteInit(&axis, &config) == 0 && axis.lqr.iterations > 0);
    CheckNear(axis.lqr.gain[0], 28.06556702f);
    CheckNear(axis.lqr.gain[1], 0.96409881f);
    CheckNear(axis.lqr.gain[2], 0.0f);
    const float feedback = 0.1f * axis.lqr.gain[0] + 0.5f * axis.lqr.gain[1];
    for (int step = 0; step < 5; ++step)
    {
        now_us += 2000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), (feedback + 0.37f) / 2.0f);
        CheckNear(channels[10], 0.04f);
        CheckNear(channels[11], feedback);
        assert(!axis.pid_seeded);
    }
    config.loop = AXIS_PID_LITE_LQI;
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(axis.lqr.gain[0], 29.98420715f);
    CheckNear(axis.lqr.gain[1], 0.99163574f);
    CheckNear(axis.lqr.gain[2], 56.02100754f);
    config.lqr.r_torque = 0.0f;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.lqr.r_torque = 1.0f;
    config.params.inertia = 0.0f;
    assert(AxisPidLiteInit(&axis, &config) == -1);
    config.loop = AXIS_PID_LITE_CASCADE;
    assert(AxisPidLiteInit(&axis, &config) == 0 && axis.lqr.iterations == 0);
}

/** @brief Yaw 跨 ±π 时用相同的最短角误差做反馈和积分，验证按拍积分、限幅、复位和方向反转。 */
static void TestLqiTracking(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_LQI,
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .params = {.inertia = 0.024f, .gear_ratio = -2.0f},
        .lqr = {.sample_period_s = 0.002f, .q_position = 625.0f, .q_speed = 0.1f, .q_integral = 2500.0f, .r_torque = 1.0f, .integral_limit_nm = 0.2f},
        .error_normalize_enable = 1,
        .error_normalize_range = M_2PI,
        .vofa_enable = true,
    };
    const AxisLiteState_s state = {.position = -2.0f * (M_PI - 0.125f)};
    AxisLiteRef_s ref = {.position = -M_PI + 0.125f};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    CheckNear(axis.lqr.gain[0], 26.05085945f);
    CheckNear(axis.lqr.gain[1], 1.15605164f);
    CheckNear(axis.lqr.gain[2], 47.58742905f);
    const float proportional = axis.lqr.gain[0] * 0.25f;
    const float first = AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(first, -0.5f * proportional);
    CheckNear(axis.lqr.storage[0], 0.0f);
    CheckNear(AxisPidLiteLimitTorque(&axis, first, 1.0f, 2.0f), -1.0f);
    CheckNear(axis.lqr.storage[0], 0.0f);
    now_us += 2000;
    const float second = AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(axis.lqr.storage[0], -0.0005f);
    CheckNear(AxisPidLiteLimitTorque(&axis, second, 1.0f, 0.0f), -1.0f);
    CheckNear(axis.lqr.storage[0], 0.0f);
    for (int step = 0; step < 12; ++step)
    {
        now_us += 2000;
        AxisPidLiteCalculate(&axis, &state, &ref);
        if (step == 1)
            CheckNear(axis.lqr.integral_before, -0.0005f);
    }
    CheckNear(-axis.lqr.gain[2] * axis.lqr.integral_before, 0.2f);
    CheckNear(channels[11], proportional + 0.2f);
    ref.position = M_PI - 0.25f;
    ref.speed = 10.0f;
    now_us += 2000;
    const float previous = axis.lqr.storage[0];
    const float reversing = AxisPidLiteCalculate(&axis, &state, &ref);
    CheckNear(AxisPidLiteLimitTorque(&axis, reversing, 1.0f, 0.0f), -1.0f);
    assert(axis.lqr.storage[0] > previous);
    const uint32_t iterations = axis.lqr.iterations;
    AxisPidLiteResetFeedback(&axis);
    CheckNear(axis.lqr.storage[0], 0.0f);
    CheckNear(axis.lqr.feedback_torque, 0.0f);
    assert(axis.lqr.iterations == iterations);
    ref = (AxisLiteRef_s){.position = -M_PI + 0.125f};
    CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), first);
    CheckNear(axis.lqr.storage[0], 0.0f);
}

/** @brief 正反向饱和时，零位置误差也能释放历史积分；验证反向减速比、反算比例和积分力矩限幅。 */
static void TestLqiBackCalculation(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_LQI,
        .excitation = AXIS_LITE_EXC_EXTERNAL,
        .params = {.inertia = 0.024f, .gear_ratio = -2.0f},
        .lqr = {.sample_period_s = 0.002f, .q_position = 625.0f, .q_speed = 0.1f, .q_integral = 2500.0f, .r_torque = 1.0f, .integral_limit_nm = 0.2f},
    };
    const AxisLiteState_s state = {0};
    assert(AxisPidLiteInit(&axis, &config) == 0);
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const float direction = (float)sign;
        AxisLiteRef_s ref = {.position = direction * 0.25f};
        AxisPidLiteResetFeedback(&axis);
        for (int step = 0; step < 12; ++step)
        {
            now_us += 2000;
            AxisPidLiteCalculate(&axis, &state, &ref);
        }
        ref.position = 0.0f;
        now_us += 2000;
        const float requested = AxisPidLiteCalculate(&axis, &state, &ref);
        CheckNear(requested, -direction * 0.1f);
        CheckNear(AxisPidLiteLimitTorque(&axis, requested, 0.05f, 250.0f), -direction * 0.05f);
        CheckNear(-axis.lqr.gain[2] * axis.lqr.storage[0], direction * 0.15f);
        now_us += 2000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, &ref), -direction * 0.075f);
        ref.position = direction * 0.25f;
        now_us += 2000;
        const float saturated = AxisPidLiteCalculate(&axis, &state, &ref);
        AxisPidLiteLimitTorque(&axis, saturated, 0.05f, 1000.0f);
        CheckNear(-axis.lqr.gain[2] * axis.lqr.storage[0], -direction * 0.2f);
    }
}

/** @brief LQI 在内部激励等待期间不积分；力矩脉冲叠加在状态反馈之外。 */
static void TestLqiExcitation(void)
{
    AxisPidLiteInstance axis;
    const AxisPidLite_Init_Config_s config = {
        .loop = AXIS_PID_LITE_LQI,
        .excitation = AXIS_LITE_EXC_TORQUE_PULSE,
        .delay_ms = 100,
        .ff_mask = AXIS_LITE_FF_GRAVITY,
        .params = {.inertia = 0.015f, .gravity = 0.5f},
        .pulse_params = {.amplitude = 0.2f, .duration = 0.1f, .interval = 0.1f},
        .lqr = {.sample_period_s = 0.002f, .q_position = 900.0f, .q_speed = 0.1f, .q_integral = 3600.0f, .r_torque = 1.0f},
    };
    assert(AxisPidLiteInit(&axis, &config) == 0);
    AxisLiteState_s state = {.speed = 0.5f};
    for (int repeat = 0; repeat < 2; ++repeat)
    {
        const float gravity = 0.5f * cosf(state.position);
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), gravity);
        CheckNear(axis.lqr.storage[0], 0.0f);
        now_us += 100000;
        CheckNear(AxisPidLiteCalculate(&axis, &state, NULL), gravity + 0.2f - 0.5f * axis.lqr.gain[1]);
        state.position += 0.1f;
        now_us += 2000;
        AxisPidLiteCalculate(&axis, &state, NULL);
        CheckNear(axis.lqr.storage[0], 0.0002f);
        AxisPidLiteResetFeedback(&axis);
    }
}

int main(void)
{
    TestVofaFrame();
    TestLqrDesign();
    TestLqiTracking();
    TestLqiBackCalculation();
    TestLqiExcitation();
    TestFeedforwardMask();
    TestEnableDelay();
    TestPulseRestart();
    TestTorqueExcitation();
    TestFrequencyAmplitudes();
    TestAmplitudeSweep();
    TestVelocityCv();
    TestWrapCv();
    TestEncoderEndpoints();
    TestJerkRoundTrip();
    TestJerkLevels();
    TestBenchmark();
    TestSineStart();
    TestSineLevels();
    TestGravityModel();
    TestFriction();
    TestLoadTable();
    TestFeedforwardDelay();
    TestTorqueNotch();
    TestParallelFeedback();
    TestIndependentIntegrals();
    TestTorqueLimit(AXIS_PID_LITE_CASCADE, 2.0f);
    TestTorqueLimit(AXIS_PID_LITE_PARALLEL, -2.0f);
    TestModes();
}
