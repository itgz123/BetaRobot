/** @file test_axis_lite.c
 *  @brief 主机侧轴控回归测试。使用模拟反馈和固定步长，不连接电机；这里的数值不是装车参数。
 */
#include "lib_axis_experiment.h"
#include "lib_axis_lqr_lite.h"
#include "lib_axis_pid_lite.h"
#include "lib_math_const.h"
#include <assert.h>
#include <math.h>

/** @brief 比较浮点计算结果，允许小于 1e−5 的绝对误差。 */
static void Near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 1e-5f);
}

/** @brief 验证反向减速比、双向摩擦、独立重力角、前馈预览及非法时间步长后的零输出。 */
static void TestModel(void)
{
    AxisLiteInstance axis;
    AxisLiteParams_s params = {.gear_ratio = -2,
                               .gravity = 3,
                               .gravity_offset = 1,
                               .torque_bias = 0.5f,
                               .inertia = 2,
                               .friction_coulomb_pos = 2,
                               .friction_coulomb_neg = 4,
                               .friction_viscous_pos = 1,
                               .friction_viscous_neg = 2,
                               .friction_speed_deadband = 2};
    Near(AxisLiteGravity(0.7f, 2.0f, 0, 0), 2.0f * cosf(0.7f));
    Near(AxisLiteGravity(-0.3f, 3.0f, 1.0f, 0.5f), 3.0f * cosf(-1.3f) + 0.5f);
    Near(AxisLiteFriction(&params, 1), 2);
    Near(AxisLiteFriction(&params, -1), -4);
    params.friction_mode = AXIS_FRICTION_TANH;
    Near(AxisLiteFriction(&params, -1), -4 * tanhf(0.5f) - 2);
    assert(AxisLiteInit(&axis, &params, (AxisLiteController_s){0}, 0.01f, NULL));
    const float angle = 1;
    const AxisLiteRef_s preview = {.speed = 1, .acceleration = 2};
    const AxisLiteState_s state = {.position = 2, .speed = 6};
    AxisLiteCommand_s command = {.mode = AXIS_CONTROL_TORQUE, .ref.speed = -1, .gravity_angle = &angle, .preview = &preview};
    assert(AxisLiteStep(&axis, &state, &command, 0.02f));
    Near(axis.sample.dt, 0);
    Near(axis.sample.ref.speed, -1);
    Near(axis.sample.state.speed, -3);
    Near(axis.sample.requested, -(3.5f + 4 + 1 + 2 * tanhf(0.5f)) / 2);
    Near(AxisLiteLimitTorque(&axis, axis.sample.requested - 1, 1, 0), -1);
    assert(axis.sample.saturated);
    command.gravity_only = true;
    assert(AxisLiteStep(&axis, &state, &command, 0.05f));
    Near(axis.sample.dt, 0.01f);
    Near(axis.sample.requested, -1.75f);
    assert(!AxisLiteStep(&axis, &state, &command, NAN));
    assert(!axis.sample.valid);
    Near(AxisLiteLimitTorque(&axis, 1, 1, 0), 1);
    Near(AxisLiteLimitTorque(&axis, -2, 1, 0), -1);
}

/** @brief 拒绝奈奎斯特频率处的配置，并检查 50 Hz 中心处 20 dB 衰减对应稳态幅值降至 1/10。 */
static void TestNotch(void)
{
    AxisLiteInstance axis;
    AxisLiteParams_s params = {0};
    AxisNotchConfig_s notch = {.sample_hz = 500, .frequency_hz = 250, .quality = 3, .depth_db = 20};
    assert(!AxisLiteInit(&axis, &params, (AxisLiteController_s){0}, 0, &notch));
    notch.frequency_hz = 50;
    assert(AxisLiteInit(&axis, &params, (AxisLiteController_s){0}, 0, &notch));
    const AxisLiteState_s state = {0};
    float power = 0;
    for (int index = 0; index < 500; ++index)
    {
        const float input = sinf(M_2PI * (float)(index % 10) / 10.0f);
        const AxisLiteCommand_s command = {.mode = AXIS_CONTROL_TORQUE, .injection = input};
        assert(AxisLiteStep(&axis, &state, &command, 0.002f));
        const float output = AxisLiteLimitTorque(&axis, axis.sample.requested, 10, 0);
        if (index >= 300)
            power += output * output;
    }
    Near(sqrtf(power / 100), 0.1f);
}

/** @brief 让跨 ±π 的位置误差持续导致限幅，验证 LQI 条件积分、反算、模式错误与失能复位。 */
static void TestIntegral(void)
{
    AxisLqrLiteInstance lqi;
    AxisLqrLiteConfig_s config = {.gain = {10, 2, 5}, .design_dt = 0.002f, .integral_limit = 0.1f, .wrap_range = M_2PI};
    assert(AxisLqrLiteInit(&lqi, &config));
    AxisLiteCommand_s command = {.mode = AXIS_CONTROL_POSITION, .ref.position = -M_PI + 0.25f};
    const AxisLiteState_s state = {.position = M_PI - 0.25f};
    for (int index = 0; index < 10; ++index)
    {
        assert(AxisLiteStep(&lqi.axis, &state, &command, config.design_dt));
        Near(lqi.axis.sample.requested, 5);
        Near(AxisLiteLimitTorque(&lqi.axis, lqi.axis.sample.requested, 1, 0), 1);
        Near(lqi.storage[0], 0);
    }
    assert(AxisLiteStep(&lqi.axis, &state, &command, config.design_dt));
    Near(AxisLiteLimitTorque(&lqi.axis, lqi.axis.sample.requested, 1, 10), 1);
    Near(lqi.storage[0], 0.016f);
    command.mode = AXIS_CONTROL_VELOCITY;
    assert(!AxisLiteStep(&lqi.axis, &state, &command, config.design_dt));
    Near(lqi.storage[0], 0);
    command.mode = AXIS_CONTROL_DISABLED;
    assert(AxisLiteStep(&lqi.axis, NULL, &command, 0));
    assert(!lqi.axis.sample.valid);
}

/** @brief 同一条两次往返轨迹供 PID 和 LQR 对比，提前一拍预览前馈。 */
static const AxisExperimentConfig_s move = {.kind = AXIS_TEST_TRACK,
                                            .delay = 0.1f,
                                            .move = {.target = 0.5f, .vmax = 0.5f, .amax = 2, .jmax = 20, .dwell = 0.1f, .preview = 0.002f, .cycles = 2}};

/** @brief 用单位惯量对象仿真，验证等效增益下并联双 P 和 LQR 逐拍力矩一致，并能完成两次往返。 */
static void TestTracking(void)
{
    AxisPidLiteInstance pid;
    AxisLqrLiteInstance lqr;
    const AxisPidLite_Init_Config_s pid_config = {
        .stage = AXIS_LITE_STAGE_NORMAL, .mode = AXIS_PID_LITE_PARALLEL, .params.inertia = 1, .pos_pid.kp = 25, .vel_pid.kp = 10};
    const AxisLqrLiteConfig_s lqr_config = {.gain = {25, 10}, .design_dt = 0.002f, .params.inertia = 1};
    assert(AxisPidLiteInit(&pid, &pid_config) == 0 && AxisLqrLiteInit(&lqr, &lqr_config));
    AxisExperiment_s test = {0};
    AxisLiteState_s joint = {0};
    AxisLiteCommand_s command;
    assert(!AxisExperimentNext(&test, 0, &command));
    assert(AxisExperimentStart(&test, &move, &joint, 0));
    unsigned int peaks = 0;
    float previous = 0;
    for (uint64_t now = 0; AxisExperimentNext(&test, now, &command); now += 2000)
    {
        assert(now < 20000000 && command.preview && fabsf(command.ref.speed) < 0.501f && fabsf(command.ref.acceleration) < 2.001f);
        if (previous < 0.49f && command.ref.position >= 0.49f)
            ++peaks;
        previous = command.ref.position;
        assert(AxisLiteStep(&pid.axis, &joint, &command, 0.002f));
        assert(AxisLiteStep(&lqr.axis, &joint, &command, 0.002f));
        const float torque = AxisLiteLimitTorque(&pid.axis, pid.axis.sample.requested, 5, 0);
        Near(torque, AxisLiteLimitTorque(&lqr.axis, lqr.axis.sample.requested, 5, 0));
        joint.speed += torque * 0.002f;
        joint.position += joint.speed * 0.002f;
    }
    assert(test.status == AXIS_TEST_DONE && peaks == 2 && fabsf(joint.position) < 0.005f);
    assert(command.mode == AXIS_CONTROL_DISABLED && !AxisExperimentNext(&test, 21000000, &command));
}

/** @brief 波形只按经过时间取样，重复取样、长间隔和高频激励不再中止实验。 */
static void TestWaveSampling(void)
{
    AxisExperiment_s test = {0};
    AxisExperimentConfig_s config = move;
    AxisLiteState_s joint = {0};
    AxisLiteCommand_s command;
    config.kind = AXIS_TEST_VELOCITY;
    assert(AxisExperimentStart(&test, &config, &joint, 0));
    assert(AxisExperimentNext(&test, 0, &command));
    assert(command.mode == AXIS_CONTROL_VELOCITY && command.gravity_only && !command.preview);
    assert(AxisExperimentNext(&test, 20000, &command));
    assert(AxisExperimentNext(&test, 20000, &command));
    config.kind = AXIS_TEST_CHIRP;
    config.chirp = (ChirpParam_s){.start_freq = 5, .end_freq = 120, .duration = 1, .amplitude_start = 0.1f};
    config.delay = 0;
    assert(AxisExperimentStart(&test, &config, &joint, 0));
    assert(AxisExperimentNext(&test, 2000, &command));
    assert(command.mode == AXIS_CONTROL_POSITION && command.injection > 0);
    assert(AxisExperimentNext(&test, 1000, &command));
    assert(!AxisExperimentNext(&test, 1000000, &command));
    assert(!command.mode && !command.injection && test.status == AXIS_TEST_DONE);
    config.chirp.duration = INFINITY;
    assert(!AxisExperimentStart(&test, &config, &joint, 0));
    Near(AxisLiteMultiSine(&(MultiSineParam_s){.duration = 1, .num_freqs = 2, .amplitude = 1}, 0.25f), 1);
    Near(AxisLiteSweep(&(SineSweepParam_s){.duration = 1, .interval = 1, .num_freqs = 2, .start_freq = 1, .freq_step = 1, .amplitude = 1}, 2.125f), 1);
}

/** @brief 各 Stage 共享的短时测试配置。特意使用非零模型，便于发现本应关闭却意外叠加的前馈。 */
static const AxisPidLite_Init_Config_s stage_config = {
    .stage = AXIS_LITE_STAGE_FEEDBACK_CHECK,
    .params = {.gravity = 0.4f, .torque_bias = 0.02f, .inertia = 0.2f, .friction_coulomb_pos = 2.0f, .friction_coulomb_neg = 3.0f},
    .delay_ms = 4,
    .pos_pid.kp = 2.0f,
    .vel_pid = {.kp = 0.5f, .ki = 1.0f},
    .experiment = {.duration = 0.05f,
                   .pulse_first = 0.1f,
                   .pulse_width = 0.01f,
                   .distance = 0.1f,
                   .vmax = 0.2f,
                   .amax = 1,
                   .jmax = 20,
                   .dwell = 0.02f,
                   .cycles = 1,
                   .levels = 3,
                   .sine = {.amplitude = 0.05f, .freq = 1},
                   .chirp = {.amplitude_start = 0.1f, .start_freq = 2, .end_freq = 10, .duration = 1},
                   .sweep = {.amplitude = 0.1f, .start_freq = 2, .freq_step = 3, .num_freqs = 2, .duration = 0.5f, .interval = 0.1f}}};

/** @brief 模拟一次 2 ms 控制拍：不提供外部参考，推进 Stage 并返回最终限幅力矩 (Nm)。 */
static float Tick(AxisPidLiteInstance *pid, const AxisLiteState_s *state)
{
    const float torque = AxisPidLiteStep(pid, state, NULL, 0.002f);
    return AxisPidLiteLimitTorque(pid, torque, 5, 0);
}

/** @brief 验证旧编号被拒绝，定时实验仍按原编号等待、运行、完成并在复位后重新等待。 */
static void TestTimedStages(void)
{
    static_assert(AXIS_LITE_STAGE_VELOCITY_COARSE == 6 && AXIS_LITE_STAGE_NORMAL == 18, "Keep VOFA stage IDs stable");
    for (AxisLiteStage_e stage = AXIS_LITE_STAGE_FEEDBACK_CHECK; stage < AXIS_LITE_STAGE_NORMAL; ++stage)
    {
        AxisPidLiteInstance pid;
        AxisPidLite_Init_Config_s config = stage_config;
        config.stage = stage;
        if (stage == 4 || stage == 5)
        {
            assert(AxisPidLiteInit(&pid, &config) == -1);
            continue;
        }
        if (stage == AXIS_LITE_STAGE_GRAVITY_COARSE)
            continue;
        assert(AxisPidLiteInit(&pid, &config) == 0);
        const AxisStageRuntime_s *run = &pid.stages.runtime;
        AxisLiteState_s state = {0};
        const bool compensate = stage != AXIS_LITE_STAGE_FEEDBACK_CHECK && stage != AXIS_LITE_STAGE_TORQUE_CHECK;
        Near(Tick(&pid, &state), compensate ? 0.42f : 0);
        assert(run->experiment.status == AXIS_TEST_DELAY);
        state.position = 0.05f;
        const float gravity = compensate ? 0.4f * cosf(state.position) + 0.02f : 0;
        Near(Tick(&pid, &state), gravity);
        float peak = 0, peak_speed = 0;
        bool reverse = false, friction = false, inertia = false;
        for (unsigned index = 0; index < 10000; ++index)
        {
            const float torque = Tick(&pid, &state);
            assert(fabsf(torque) <= 5.0f);
            if (run->experiment.status == AXIS_TEST_DONE)
            {
                Near(torque, gravity);
                break;
            }
            assert(run->experiment.status == AXIS_TEST_RUNNING);
            Near(run->experiment.origin, 0.05f);
            const AxisLiteSample_s *sample = &pid.axis.sample;
            peak = fmaxf(peak, fabsf(sample->injection));
            peak_speed = fmaxf(peak_speed, sample->ref.speed);
            reverse |= sample->ref.speed < -0.001f;
            friction |= pid.params.friction_ff != 0;
            inertia |= pid.params.inertia_ff != 0;
            Near(pid.params.gravity_ff, gravity);
            if (stage == AXIS_LITE_STAGE_FEEDBACK_CHECK)
                Near(torque, 0);
            if (stage == AXIS_LITE_STAGE_VELOCITY_COARSE || stage == AXIS_LITE_STAGE_GRAVITY_FINE || stage == AXIS_LITE_STAGE_FRICTION_FINE ||
                stage == AXIS_LITE_STAGE_VELOCITY_TUNE)
                assert(sample->mode == AXIS_CONTROL_VELOCITY && pid.pos_pid.output == 0);
            if (stage == AXIS_LITE_STAGE_FEEDFORWARD_CHECK)
                assert(sample->mode == AXIS_CONTROL_TORQUE && sample->feedback == 0);
        }
        assert(run->experiment.status == AXIS_TEST_DONE);
        assert(run->level == ((stage == AXIS_LITE_STAGE_FRICTION_FINE || stage == AXIS_LITE_STAGE_MOTION_LIMIT) ? 2 : 0));
        if (stage <= AXIS_LITE_STAGE_FRICTION_FINE)
            assert(!friction && !inertia);
        if (stage == AXIS_LITE_STAGE_INERTIA_FINE)
            assert(friction && !inertia);
        if (stage == AXIS_LITE_STAGE_TORQUE_CHECK)
            Near(peak, 0.1f);
        if (stage == AXIS_LITE_STAGE_RESONANCE || stage == AXIS_LITE_STAGE_ACTUATOR)
            assert(peak > 0.09f);
        if (stage == AXIS_LITE_STAGE_FRICTION_FINE || stage == AXIS_LITE_STAGE_BENCHMARK)
            assert(peak_speed > 0.19f && reverse);
        if (stage == AXIS_LITE_STAGE_BENCHMARK || stage == AXIS_LITE_STAGE_FEEDFORWARD_CHECK)
            assert(friction && inertia);
        Near(Tick(&pid, &state), gravity);
        assert(run->experiment.status == AXIS_TEST_DONE);
        AxisPidLiteResetFeedback(&pid);
        Near(pid.params.gravity_ff, 0);
        Near(Tick(&pid, &state), gravity);
        assert(run->experiment.status == AXIS_TEST_DELAY && run->level == 0 && !run->elapsed_us);
    }
}

/** @brief 连续两轮确认 01、02 全程无重力，只有 02 在等待后发一个脉冲，脉宽结束立即完成。 */
static void TestTorqueCheckWithPassiveAxis(void)
{
    AxisPidLiteInstance active, passive;
    AxisPidLite_Init_Config_s config = stage_config;
    assert(AxisPidLiteInit(&passive, &config) == 0);
    config.stage = AXIS_LITE_STAGE_TORQUE_CHECK;
    assert(AxisPidLiteInit(&active, &config) == 0);
    const AxisLiteState_s state = {.position = 0.12f};
    for (unsigned cycle = 0; cycle < 2; ++cycle)
    {
        for (unsigned tick = 0; tick < 40; ++tick)
        {
            Near(Tick(&passive, &state), 0);
            Near(Tick(&active, &state), tick >= 2 && tick < 7 ? config.experiment.pulse_first : 0.0f);
            assert((active.stages.runtime.experiment.status == AXIS_TEST_DONE) == (tick >= 7));
        }
        assert(active.stages.runtime.experiment.status == AXIS_TEST_DONE);
        assert(passive.stages.runtime.experiment.status == AXIS_TEST_DONE);
        AxisPidLiteResetFeedback(&active);
        AxisPidLiteResetFeedback(&passive);
    }
}

/** @brief 短脉冲和大幅值不被实验层拒绝，减速比换算后仅由调用方限制最终输出。 */
static void TestStageMotorLimit(void)
{
    AxisPidLiteInstance pid;
    AxisPidLite_Init_Config_s config = stage_config;
    config.stage = AXIS_LITE_STAGE_TORQUE_CHECK;
    config.delay_ms = 0;
    config.experiment.pulse_width = 0.001f;
    const AxisLiteState_s state = {0};
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(Tick(&pid, &state), 0.1f);
    assert(!pid.axis.sample.saturated);

    config.params.gear_ratio = -2.0f;
    config.experiment.pulse_first = 0.2f;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(Tick(&pid, &state), -0.1f);
    assert(!pid.axis.sample.saturated);

    config.experiment.pulse_first = -12.0f;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(Tick(&pid, &state), 5.0f);
    Near(pid.axis.sample.requested, 6.0f);
    assert(pid.axis.sample.saturated);
    Near(Tick(&pid, &state), 0.0f);
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_DONE);
}

/** @brief 回放上 Pitch 的 03 使能与手动换角度，验证重力不因速度、行程或持续时间而停止。 */
static void TestContinuousGravity(void)
{
    AxisPidLiteInstance pid;
    AxisPidLite_Init_Config_s config = stage_config;
    config.stage = AXIS_LITE_STAGE_GRAVITY_COARSE;
    config.params.gravity = 0.52f;
    config.params.torque_bias = 0;
    config.delay_ms = 5000;
    config.experiment.duration = 8;
    AxisLiteState_s state = {.position = -0.009773f, .speed = 0.008023f};
    assert(AxisPidLiteInit(&pid, &config) == 0);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, true);
    Near(Tick(&pid, &state), 0.52f * cosf(state.position));
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_RUNNING);
    state = (AxisLiteState_s){.position = 0.062968f, .speed = 0.991350f};
    Near(Tick(&pid, &state), 0.52f * cosf(state.position));
    state = (AxisLiteState_s){.position = 0.064898f, .speed = 1.000767f};
    Near(Tick(&pid, &state), 0.52f * cosf(state.position));
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_RUNNING);
    state.speed = 0;
    AxisPidLiteResetFeedback(&pid);
    Near(pid.axis.sample.applied, 0);
    Near(pid.params.gravity_ff, 0);
    Near(Tick(&pid, &state), 0.52f * cosf(state.position));
    state.position += 0.5f;
    for (unsigned tick = 0; tick < 31000; ++tick)
    {
        AxisStageSetMotionLimited(&pid.stages, &pid.axis, true);
        Near(Tick(&pid, &state), 0.52f * cosf(state.position));
        Near(pid.params.gravity_ff, 0.52f * cosf(state.position));
        assert(pid.stages.runtime.experiment.status == AXIS_TEST_RUNNING);
        assert(pid.axis.sample.mode == AXIS_CONTROL_TORQUE && pid.axis.sample.feedback == 0 && pid.axis.sample.injection == 0);
        assert(pid.params.inertia_ff == 0 && pid.params.friction_ff == 0);
    }
}

/** @brief 06 从限位外使能也只等一次，运行中反复触限时暂停轨迹，解除后与未暂停的参考逐拍对齐。 */
static void TestVelocityLimitResume(void)
{
    AxisPidLiteInstance pid, reference;
    AxisPidLite_Init_Config_s config = stage_config;
    config.stage = AXIS_LITE_STAGE_VELOCITY_COARSE;
    AxisLiteState_s state = {.position = 0.2f};
    assert(AxisPidLiteInit(&pid, &config) == 0);
    for (unsigned tick = 0; tick < 10; ++tick)
    {
        AxisStageSetMotionLimited(&pid.stages, &pid.axis, true);
        Near(Tick(&pid, &state), 0.4f * cosf(state.position) + 0.02f);
        assert(pid.stages.runtime.experiment.status == AXIS_TEST_LIMITED);
    }

    config.delay_ms = 0;
    assert(AxisPidLiteInit(&reference, &config) == 0);
    state.position = 0.1f;
    for (unsigned tick = 0; tick < 100; ++tick)
    {
        if (tick == 20 || tick == 60)
        {
            const uint64_t paused_us = pid.stages.runtime.elapsed_us;
            for (unsigned pause = 0; pause < 100; ++pause)
            {
                AxisStageSetMotionLimited(&pid.stages, &pid.axis, true);
                Near(Tick(&pid, &state), 0.4f * cosf(state.position) + 0.02f);
                assert(pid.axis.sample.mode == AXIS_CONTROL_TORQUE && pid.stages.runtime.elapsed_us == paused_us);
            }
        }
        AxisStageSetMotionLimited(&pid.stages, &pid.axis, false);
        Tick(&pid, &state);
        Tick(&reference, &state);
        assert(pid.stages.runtime.experiment.status == AXIS_TEST_RUNNING && pid.axis.sample.mode == AXIS_CONTROL_VELOCITY);
        Near(pid.axis.sample.ref.speed, reference.axis.sample.ref.speed);
        Near(pid.axis.sample.ref.position, reference.axis.sample.ref.position);
        if (tick == 20 || tick == 60)
            assert(pid.axis.sample.feedback > 0);
    }
}

/** @brief 02 只续发剩余脉宽；扫频恢复时重新启用闭环，触限不会重启已完成的实验。 */
static void TestStageMotionLimit(void)
{
    AxisPidLiteInstance pid;
    AxisPidLite_Init_Config_s config = stage_config;
    AxisLiteState_s state = {.position = 0.2f};
    config.delay_ms = 0;
    config.stage = AXIS_LITE_STAGE_TORQUE_CHECK;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(Tick(&pid, &state), config.experiment.pulse_first);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, true);
    Near(Tick(&pid, &state), 0);
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_LIMITED);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, false);
    for (unsigned tick = 0; tick < 4; ++tick)
        Near(Tick(&pid, &state), config.experiment.pulse_first);
    Near(Tick(&pid, &state), 0);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, true);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, false);
    Near(Tick(&pid, &state), 0);
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_DONE);

    config.stage = AXIS_LITE_STAGE_RESONANCE;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Tick(&pid, &state);
    state.speed = 0.1f;
    Tick(&pid, &state);
    assert(pid.axis.sample.injection != 0 && pid.axis.sample.feedback != 0);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, true);
    Near(Tick(&pid, &state), 0.4f * cosf(state.position) + 0.02f);
    assert(pid.axis.sample.mode == AXIS_CONTROL_TORQUE && pid.axis.sample.injection == 0 && pid.axis.sample.feedback == 0);
    assert(pid.params.inertia_ff == 0 && pid.params.friction_ff == 0);
    state.position = -0.5f;
    Near(Tick(&pid, &state), 0.4f * cosf(state.position) + 0.02f);
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_LIMITED);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, false);
    Tick(&pid, &state);
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_RUNNING);
    assert(pid.axis.sample.injection != 0 && pid.axis.sample.feedback != 0);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, true);
    Near(AxisPidLiteStep(&pid, &state, NULL, 0.02f), 0.4f * cosf(state.position) + 0.02f);
    AxisStageSetMotionLimited(&pid.stages, &pid.axis, false);
    Tick(&pid, &state);
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_RUNNING);
}

/** @brief 03 在有效反馈恢复后立即继续补重力，不因速度、采样间隔或无效反馈锁存停机。 */
static void TestStageRecovery(void)
{
    AxisPidLiteInstance pid;
    AxisPidLite_Init_Config_s config = stage_config;
    config.stage = AXIS_LITE_STAGE_GRAVITY_COARSE;
    config.params.gravity_offset = 0.5f;
    config.error_normalize_enable = 1;
    config.error_normalize_range = M_2PI;
    AxisLiteState_s state = {.position = M_PI - 0.01f};
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(Tick(&pid, &state), 0.4f * cosf(state.position - 0.5f) + 0.02f);
    state.position = -M_PI + 0.01f;
    Near(Tick(&pid, &state), 0.4f * cosf(state.position - 0.5f) + 0.02f);
    state.speed = NAN;
    Near(Tick(&pid, &state), 0);
    assert(!pid.axis.sample.valid);
    state.speed = 8.0f;
    Near(AxisPidLiteStep(&pid, &state, NULL, 0.02f), 0.4f * cosf(state.position - 0.5f) + 0.02f);
    Near(AxisPidLiteStep(&pid, &state, NULL, 0.0f), 0.4f * cosf(state.position - 0.5f) + 0.02f);
    Near(Tick(&pid, &state), 0.4f * cosf(state.position - 0.5f) + 0.02f);
    state.position += 0.5f;
    Near(Tick(&pid, &state), 0.4f * cosf(state.position - 0.5f) + 0.02f);
    assert(pid.stages.runtime.experiment.status == AXIS_TEST_RUNNING);
}

/** @brief 验证临时增益的适用范围、正弦速度模式、LQI 替换闭环及 NORMAL 立即响应外部参考。 */
static void TestStageControllers(void)
{
    AxisPidLiteInstance pid;
    AxisPidLite_Init_Config_s config = stage_config;
    config.stage = AXIS_LITE_STAGE_VELOCITY_COARSE;
    config.bootstrap.enabled = true;
    config.bootstrap.velocity_kp = 0.2f;
    config.bootstrap.velocity_ki = 0.3f;
    config.bootstrap.integral_limit = 0.05f;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(pid.vel_pid.kp, 0.2f);
    Near(pid.vel_pid.ki, 0.3f);
    config.stage = AXIS_LITE_STAGE_POSITION_COARSE;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(pid.pos_pid.kp, 0.0f);
    config.stage = AXIS_LITE_STAGE_VELOCITY_TUNE;
    config.delay_ms = 0;
    config.experiment.velocity_sine = true;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    AxisLiteState_s state = {0};
    Tick(&pid, &state);
    assert(pid.axis.sample.mode == AXIS_CONTROL_VELOCITY && pid.axis.sample.ref.acceleration > 0);
    config.stage = AXIS_LITE_STAGE_BENCHMARK;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(pid.vel_pid.kp, config.vel_pid.kp);
    AxisLqrLiteInstance lqi;
    const AxisLqrLiteConfig_s lqr_config = {.gain = {10, 2, 5}, .design_dt = 0.002f, .integral_limit = 0.1f};
    assert(AxisLqrLiteBind(&lqi, &lqr_config, &pid.axis));
    Near(AxisPidLiteLimitTorque(&pid, AxisPidLiteStep(&pid, &state, NULL, 0.002f), 0.05f, 0), 0.05f);
    state.position = -0.01f;
    Near(AxisPidLiteLimitTorque(&pid, AxisPidLiteStep(&pid, &state, NULL, 0.002f), 0.05f, 0), 0.05f);
    assert(pid.axis.sample.saturated && pid.axis.sample.feedback > 0 && !pid.pid_seeded);
    Near(lqi.storage[0], 0.0f);
    config.stage = AXIS_LITE_STAGE_NORMAL;
    config.delay_ms = 5000;
    assert(AxisPidLiteInit(&pid, &config) == 0);
    Near(Tick(&pid, &state), 0.4f * cosf(state.position) + 0.02f);
    assert(pid.axis.sample.mode == AXIS_CONTROL_TORQUE);
    const AxisLiteRef_s ref = {.position = 0.03f};
    const float requested = AxisPidLiteStep(&pid, &state, &ref, 0.002f);
    assert(requested > 0.1f && pid.axis.sample.ref.position == ref.position);
    Near(AxisPidLiteLimitTorque(&pid, requested, 3.0f, 0.0f), requested);
}

/** @brief 主机测试入口：先验证单个模型和控制器，再检查完整实验流程与保护。 */
int main(void)
{
    TestModel();
    TestNotch();
    TestIntegral();
    TestTracking();
    TestWaveSampling();
    TestTimedStages();
    TestContinuousGravity();
    TestVelocityLimitResume();
    TestStageMotionLimit();
    TestTorqueCheckWithPassiveAxis();
    TestStageMotorLimit();
    TestStageRecovery();
    TestStageControllers();
}
