/** @file lib_axis_experiment.c
 *  @brief 规划一档有限实验，按单调时间生成每拍参考或力矩注入。
 */
#include "app_cfg.h"
#include "lib_axis_experiment.h"
#include "lib_math.h"
#include <math.h>

#ifdef LIB_TRAJ_USED

/**
 * @brief 只检查输出侧反馈是否为有限值，不限制速度或位置范围。
 */
static bool ValidFeedback(const AxisLiteState_s *joint)
{
    return joint && isfinite(joint->position) && isfinite(joint->speed);
}

/**
 * @brief 为非 Jerk 波形计算持续时间并校验幅值和频率；不合格返回 false，不发波形。
 * @note 脉冲按设定幅值整体校验，不截断后继续；最高频率按最坏采样间隔检查奈奎斯特条件。
 */
static bool PlanWave(AxisExperiment_s *test)
{
    const AxisExperimentConfig_s *config = &test->config;
    float peak, highest;
    switch (config->kind)
    {
    case AXIS_TEST_HOLD:
        test->duration = config->hold.duration;
        return isfinite(config->joint_torque_limit) && fabsf(config->hold.torque) <= config->joint_torque_limit;
    case AXIS_TEST_PULSE:
        test->duration = config->pulse.width;
        return isfinite(config->joint_torque_limit) && config->pulse.width >= config->max_dt &&
               fabsf(config->pulse.first) > 0 && fabsf(config->pulse.first) <= config->joint_torque_limit;
    case AXIS_TEST_SINE: {
        const float amplitude = config->sine.wave.amplitude;
        const float frequency = config->sine.wave.freq;
        if (!(frequency > 0 && frequency * config->max_dt < 0.5f && isfinite(amplitude) && amplitude > 0))
            return false;
        test->duration = (float)config->sine.cycles / frequency;
        return true;
    }
    case AXIS_TEST_CHIRP:
        if (!(config->chirp.start_freq > 0 && config->chirp.end_freq > 0 && config->chirp.amplitude_start > 0 && config->chirp.amplitude_end >= 0))
            return false;
        highest = fmaxf(config->chirp.start_freq, config->chirp.end_freq);
        peak = fmaxf(config->chirp.amplitude_start, config->chirp.amplitude_end);
        test->duration = config->chirp.duration;
        break;
    case AXIS_TEST_MULTI_SINE:
        if (!(config->multi.duration > 0))
            return false;
        test->duration = config->multi.duration;
        highest = (float)config->multi.num_freqs / test->duration;
        /* 按各频点幅值之和估计最坏情况，不能只检查单频幅值。 */
        peak = (float)config->multi.num_freqs * config->multi.amplitude;
        break;
    case AXIS_TEST_SWEEP:
        if (!(config->sweep.num_freqs && config->sweep.duration > 0 && config->sweep.interval >= 0 && config->sweep.start_freq > 0 &&
              config->sweep.freq_step >= 0))
            return false;
        test->duration = (config->sweep.duration + config->sweep.interval) * (float)config->sweep.num_freqs;
        highest = config->sweep.start_freq + (float)(config->sweep.num_freqs - 1u) * config->sweep.freq_step;
        peak = config->sweep.amplitude;
        break;
    default:
        return false;
    }
    return isfinite(config->joint_torque_limit) && peak > 0 && peak <= config->joint_torque_limit && highest > 0 && highest * config->max_dt < 0.5f;
}

/**
 * @brief 从实测起点规划一档激励，按波形确定持续时间，成功才进入 RUNNING。
 * @param now_us 单调时钟的起始值 (μs)。Stage 调用时用本次使能的累计时间，不是串口时间。
 */
bool AxisExperimentStart(AxisExperiment_s *test, const AxisExperimentConfig_s *config, const AxisLiteState_s *joint, uint64_t now_us)
{
    if (!test || test->status == AXIS_TEST_RUNNING || !config || !ValidFeedback(joint) || !isfinite(config->delay) || config->delay < 0 ||
        !isfinite(config->max_dt) || config->max_dt <= 0)
        return false;
    test->config = *config;
    test->origin = joint->position;
    if (config->kind == AXIS_TEST_TRACK || config->kind == AXIS_TEST_VELOCITY)
    {
        const LibTrajJerkPlan_Request_s request = {
            .p0 = joint->position, .p1 = config->move.target, .vmax = config->move.vmax, .amax = config->move.amax, .jmax = config->move.jmax};
        if (!config->move.cycles || !(config->move.dwell >= 0) || LibTrajJerkPlan(&test->trajectory, &request) != LIB_TRAJ_JERK_PLAN_OK ||
            !(test->trajectory.total > 0 && config->move.preview >= 0 && config->move.preview < test->trajectory.total))
            return false;
        test->duration = 2.0f * (test->trajectory.total + config->move.dwell) * (float)config->move.cycles;
    }
    else if (!PlanWave(test))
        return false;
    if (!isfinite(test->duration) || test->duration <= 0)
        return false;
    test->start_us = test->last_us = now_us;
    test->sampled = false;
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

/**
 * @brief 检查许可、时基和实测反馈，按波形时长生成一拍参考或注入。
 * @return true 表示 command 可用；false 时查看 status，DONE 是正常结束，ABORTED 是保护退出。
 * @note 先清空再生成，提前返回不会重复上一拍脉冲。首拍可与 Start 共用时间戳。
 */
bool AxisExperimentNext(AxisExperiment_s *test, const AxisLiteState_s *joint, uint64_t now_us, bool allowed, AxisLiteCommand_s *command)
{
    if (command)
        *command = (AxisLiteCommand_s){0};
    if (!test || test->status != AXIS_TEST_RUNNING)
        return false;
    const AxisExperimentConfig_s *config = &test->config;
    const float elapsed = (float)(now_us - test->start_us) * 1e-6f;
    if (!command || !allowed || !ValidFeedback(joint) || now_us < test->last_us || (test->sampled && now_us == test->last_us) ||
        (float)(now_us - test->last_us) * 1e-6f > config->max_dt)
    {
        test->status = AXIS_TEST_ABORTED;
        return false;
    }
    test->sampled = true;
    test->last_us = now_us;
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
        if (!(fabsf(next.injection) <= config->joint_torque_limit))
        {
            test->status = AXIS_TEST_ABORTED;
            return false;
        }
    }
    *command = next;
    return true;
}

#endif
