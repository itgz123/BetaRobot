/** @file lib_axis_experiment.c
 *  @brief 规划一档有限实验，按单调时间生成每拍参考或力矩注入。
 */
#include "app_cfg.h"
#include "lib_axis_experiment.h"
#include "lib_math.h"
#include <math.h>

#ifdef LIB_TRAJ_USED

/** @brief 从实测起点规划一档实验。只计算波形时长，力矩由 App 在合成后统一限幅。 */
bool AxisExperimentStart(AxisExperiment_s *test, const AxisExperimentConfig_s *config, const AxisLiteState_s *joint, uint64_t now_us)
{
    if (!test || !config || !joint)
        return false;
    test->config = *config;
    test->origin = joint->position;
    switch (config->kind)
    {
    case AXIS_TEST_TRACK:
    case AXIS_TEST_VELOCITY: {
        const LibTrajJerkPlan_Request_s request = {
            .p0 = joint->position, .p1 = config->move.target, .vmax = config->move.vmax, .amax = config->move.amax, .jmax = config->move.jmax};
        if (LibTrajJerkPlan(&test->trajectory, &request) != LIB_TRAJ_JERK_PLAN_OK)
            return false;
        test->duration = 2.0f * (test->trajectory.total + config->move.dwell) * (float)config->move.cycles;
        break;
    }
    case AXIS_TEST_HOLD:
        test->duration = config->hold.duration;
        break;
    case AXIS_TEST_PULSE:
        test->duration = config->pulse.width;
        break;
    case AXIS_TEST_SINE:
        if (config->sine.wave.freq == 0.0f)
            return false;
        test->duration = (float)config->sine.cycles / config->sine.wave.freq;
        break;
    case AXIS_TEST_CHIRP:
        test->duration = config->chirp.duration;
        break;
    case AXIS_TEST_MULTI_SINE:
        test->duration = config->multi.duration;
        break;
    case AXIS_TEST_SWEEP:
        test->duration = (config->sweep.duration + config->sweep.interval) * (float)config->sweep.num_freqs;
        break;
    default:
        return false;
    }
    if (!isfinite(test->duration))
        return false;
    test->start_us = now_us;
    test->status = AXIS_TEST_RUNNING;
    return true;
}

/**
 * @brief 用相对波形起点的秒数查询往返轨迹。停留和越过终点时返回静止参考。
 * @note 回程 q(T−t) 的一阶导数反号，二阶导数不变；这样不需要再规划一次回程。
 */
static AxisLiteRef_s MoveRef(const AxisExperiment_s *test, float elapsed)
{
    if (elapsed <= 0 || elapsed >= test->duration)
        return (AxisLiteRef_s){.position = test->origin};
    const float leg = test->trajectory.total + test->config.move.dwell;
    const float phase = fmodf(elapsed, 2.0f * leg);
    const bool reverse = phase >= leg;
    const float local = reverse ? phase - leg : phase;
    if (local >= test->trajectory.total)
        return (AxisLiteRef_s){.position = reverse ? test->origin : test->config.move.target};
    LibTraj_Output_s output;
    LibTrajEval(&test->trajectory, reverse ? test->trajectory.total - local : local, &output);
    return (AxisLiteRef_s){.position = output.position, .speed = reverse ? -output.velocity : output.velocity, .acceleration = output.acceleration};
}

/** @brief 按本档相对时间生成参考或注入，不依赖采样间隔和电机反馈。 */
bool AxisExperimentNext(AxisExperiment_s *test, uint64_t now_us, AxisLiteCommand_s *command)
{
    if (!command)
        return false;
    *command = (AxisLiteCommand_s){0};
    if (!test || test->status != AXIS_TEST_RUNNING)
        return false;
    const AxisExperimentConfig_s *config = &test->config;
    const float elapsed = now_us > test->start_us ? (float)(now_us - test->start_us) * 1e-6f : 0.0f;
    const float time = elapsed - config->delay;
    if (time >= test->duration)
    {
        test->status = AXIS_TEST_DONE;
        return false;
    }
    /* 默认闭环保持起点，扫频在此基础上叠加力矩。HOLD/PULSE 切到力矩模式，不做位置纠偏。 */
    AxisLiteCommand_s next = {.mode = AXIS_CONTROL_POSITION, .ref = {.position = test->origin}};
    if (config->kind == AXIS_TEST_TRACK || config->kind == AXIS_TEST_VELOCITY)
    {
        next.ref = MoveRef(test, time);
        if (config->kind == AXIS_TEST_VELOCITY)
        {
            next.mode = AXIS_CONTROL_VELOCITY;
            next.gravity_only = true;
        }
        else if (config->move.preview > 0)
        {
            test->preview = MoveRef(test, time + config->move.preview);
            next.preview = &test->preview;
        }
    }
    else if (config->kind == AXIS_TEST_SINE && time >= 0)
    {
        /* 用同一相位解析求位置、速度和加速度，不对实测速度做差分。 */
        const float frequency = M_2PI * config->sine.wave.freq;
        const float amplitude = config->sine.wave.amplitude;
        const float phase = frequency * time;
        const float cosine = Lib_Math_Cos(phase);
        next.ref.position += amplitude * (1.0f - cosine);
        next.ref.speed = amplitude * frequency * Lib_Math_Sin(phase);
        next.ref.acceleration = amplitude * frequency * frequency * cosine;
    }
    else if (config->kind == AXIS_TEST_HOLD || config->kind == AXIS_TEST_PULSE)
    {
        next.mode = AXIS_CONTROL_TORQUE;
        if (time >= 0)
            next.injection = config->kind == AXIS_TEST_HOLD ? config->hold.torque : config->pulse.first;
    }
    else if (time >= 0)
    {
        if (config->kind == AXIS_TEST_CHIRP)
            next.injection = AxisLiteChirp(&config->chirp, time);
        else if (config->kind == AXIS_TEST_MULTI_SINE)
            next.injection = AxisLiteMultiSine(&config->multi, time);
        else
            next.injection = AxisLiteSweep(&config->sweep, time);
    }
    *command = next;
    return true;
}

#endif
