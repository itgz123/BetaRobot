/** @file lib_axis_stages.c
 *  @brief 阅读顺序：AxisStageStep → UpdateStage → Generate → StartLevel/AxisExperimentNext → AxisLiteStep。
 *         Stage 决定启用什么模型与闭环，Experiment 负责按时间生成一档波形。
 */
#include "app_cfg.h"
#include "lib_axis_stages.h"
#include <math.h>

#ifdef LIB_TRAJ_USED

/** @brief 只有摩擦辨识和运动能力测试需要多档；其余阶段即使配置了 levels 也只执行一档。 */
static uint8_t LevelCount(const AxisStage_s *stage)
{
    const bool multiple = stage->stage == AXIS_LITE_STAGE_FRICTION_FINE || stage->stage == AXIS_LITE_STAGE_MOTION_LIMIT;
    return multiple && stage->config.levels ? stage->config.levels : 1u;
}

/** @brief 清整轮计时和档位，同时复位轴控；保留物理模型、增益与实验配置。 */
void AxisStageReset(AxisStage_s *stage, AxisLiteInstance *axis)
{
    stage->runtime = (AxisStageRuntime_s){0};
    AxisLiteReset(axis);
}

/** @brief 02、06～17 在触限边沿暂停，回到行程内恢复原进度。只清闭环和滤波历史，不重置波形与档号。 */
void AxisStageSetMotionLimited(AxisStage_s *stage, AxisLiteInstance *axis, bool limited)
{
    AxisStageRuntime_s *run = &stage->runtime;
    AxisExperiment_s *test = &run->experiment;
    if (stage->stage != AXIS_LITE_STAGE_TORQUE_CHECK &&
        (stage->stage < AXIS_LITE_STAGE_VELOCITY_COARSE || stage->stage > AXIS_LITE_STAGE_BENCHMARK))
        return;
    if (test->status == AXIS_TEST_DONE || limited == (test->status == AXIS_TEST_LIMITED))
        return;
    if (limited)
    {
        run->resume_status = test->status;
        test->status = AXIS_TEST_LIMITED;
    }
    else
        test->status = run->resume_status;
    AxisLiteReset(axis);
}

/**
 * @brief 根据 Stage 建立当前档计划。joint 是当前输出侧连续反馈；本档从当前位置出发。
 * @return 参数合法且波形规划成功时返回 true。各档按自身波形时长运行。
 */
static bool StartLevel(AxisStage_s *stage, const AxisLiteState_s *joint)
{
    AxisStageRuntime_s *run = &stage->runtime;
    const AxisStageConfig_s *cfg = &stage->config;
    AxisExperimentConfig_s plan = {0};
    switch (stage->stage)
    {
    case AXIS_LITE_STAGE_FEEDBACK_CHECK:
        plan.kind = AXIS_TEST_HOLD;
        plan.hold.duration = cfg->duration;
        break;
    case AXIS_LITE_STAGE_TORQUE_CHECK:
        plan.kind = AXIS_TEST_PULSE;
        plan.pulse.width = cfg->pulse_width;
        plan.pulse.first = cfg->pulse_first;
        break;
    case AXIS_LITE_STAGE_RESONANCE:
        plan.kind = AXIS_TEST_CHIRP;
        plan.chirp = cfg->chirp;
        break;
    case AXIS_LITE_STAGE_ACTUATOR:
        plan.kind = AXIS_TEST_SWEEP;
        plan.sweep = cfg->sweep;
        break;
    case AXIS_LITE_STAGE_FEEDFORWARD_CHECK:
    case AXIS_LITE_STAGE_POSITION_TUNE:
    case AXIS_LITE_STAGE_VELOCITY_COARSE:
    case AXIS_LITE_STAGE_POSITION_COARSE:
    case AXIS_LITE_STAGE_GRAVITY_FINE:
    case AXIS_LITE_STAGE_FRICTION_FINE:
    case AXIS_LITE_STAGE_INERTIA_FINE:
    case AXIS_LITE_STAGE_VELOCITY_TUNE:
    case AXIS_LITE_STAGE_MOTION_LIMIT:
    case AXIS_LITE_STAGE_BENCHMARK: {
        if (stage->stage == AXIS_LITE_STAGE_FEEDFORWARD_CHECK || stage->stage == AXIS_LITE_STAGE_POSITION_TUNE ||
            (stage->stage == AXIS_LITE_STAGE_VELOCITY_TUNE && cfg->velocity_sine))
        {
            plan.kind = AXIS_TEST_SINE;
            plan.sine.wave = cfg->sine;
            plan.sine.cycles = cfg->cycles;
            break;
        }
        const bool velocity = stage->stage == AXIS_LITE_STAGE_VELOCITY_COARSE || stage->stage == AXIS_LITE_STAGE_GRAVITY_FINE ||
                              stage->stage == AXIS_LITE_STAGE_FRICTION_FINE || stage->stage == AXIS_LITE_STAGE_VELOCITY_TUNE;
        plan.kind = velocity ? AXIS_TEST_VELOCITY : AXIS_TEST_TRACK;
        /* 位移保持不变。09 只逐档加速度上限 vmax，保持加减速条件相同；16 同步放大 V/A/J。 */
        const float scale = (float)(run->level + 1u) / (float)LevelCount(stage);
        plan.move.target = joint->position + cfg->distance;
        plan.move.vmax = cfg->vmax * scale;
        plan.move.amax = cfg->amax * (stage->stage == AXIS_LITE_STAGE_MOTION_LIMIT ? scale : 1.0f);
        plan.move.jmax = cfg->jmax * (stage->stage == AXIS_LITE_STAGE_MOTION_LIMIT ? scale : 1.0f);
        plan.move.dwell = cfg->dwell;
        plan.move.cycles = cfg->cycles;
        plan.move.preview = cfg->preview;
        break;
    }
    default:
        return false;
    }
    return AxisExperimentStart(&run->experiment, &plan, joint, run->elapsed_us);
}

/**
 * @brief 延迟结束时规划首档；后续按波形自身时长切档，不在每拍重规划。
 * @return 轨迹无法生成时返回 false，不锁存实验状态。
 */
static bool Generate(AxisStage_s *stage, const AxisLiteState_s *joint, AxisLiteCommand_s *command)
{
    AxisStageRuntime_s *run = &stage->runtime;
    AxisExperiment_s *test = &run->experiment;
    if (test->status == AXIS_TEST_DELAY && run->elapsed_us >= (uint64_t)stage->delay_ms * 1000u)
    {
        if (!StartLevel(stage, joint))
            return false;
    }
    while (test->status == AXIS_TEST_RUNNING && !AxisExperimentNext(test, run->elapsed_us, command))
    {
        if (run->level + 1u >= LevelCount(stage))
            break;
        ++run->level;
        if (!StartLevel(stage, joint))
            return false;
    }
    if (test->status != AXIS_TEST_RUNNING)
    {
        *command = (AxisLiteCommand_s){.mode = AXIS_CONTROL_TORQUE, .gravity_only = true};
        return true;
    }
    /* gravity_only 只屏蔽摩擦与惯量，不会关掉闭环。辨识某个模型时不提前补偿该项。 */
    command->gravity_only = stage->stage <= AXIS_LITE_STAGE_FRICTION_FINE;
    command->disable_inertia = stage->stage == AXIS_LITE_STAGE_INERTIA_FINE;
    if (stage->stage == AXIS_LITE_STAGE_FEEDFORWARD_CHECK)
        command->mode = AXIS_CONTROL_TORQUE;
    if (stage->stage == AXIS_LITE_STAGE_VELOCITY_TUNE)
        command->mode = AXIS_CONTROL_VELOCITY;
    return true;
}

/**
 * @brief 按实际时间推进实验，并将 joint 的环绕角就地展开为连续角。
 * @note 触限期间继续展开实测角，等待仍计时，已开始的波形则冻结到解除限位。
 */
static bool UpdateStage(AxisStage_s *stage, AxisLiteState_s *joint, float dt_s, AxisLiteCommand_s *command)
{
    AxisStageRuntime_s *run = &stage->runtime;
    const bool manual_gravity = stage->stage == AXIS_LITE_STAGE_GRAVITY_COARSE;
    const bool limited = run->experiment.status == AXIS_TEST_LIMITED;
    AxisExperimentStatus_e *progress = limited ? &run->resume_status : &run->experiment.status;
    if (!isfinite(joint->position) || !isfinite(dt_s) || dt_s < 0.0f)
        return false;
    if (*progress == AXIS_TEST_IDLE)
    {
        *progress = manual_gravity ? AXIS_TEST_RUNNING : AXIS_TEST_DELAY;
        run->experiment.origin = run->position = run->last_position = joint->position;
    }
    else
    {
        if (!limited || *progress == AXIS_TEST_DELAY)
            run->elapsed_us += (uint64_t)(dt_s * 1e6f + 0.5f);
        float delta = joint->position - run->last_position;
        if (stage->wrap_range > 0)
            delta = remainderf(delta, stage->wrap_range);
        run->last_position = joint->position;
        run->position += delta;
        joint->position = run->position;
    }
    if (manual_gravity)
    {
        /* 03 从使能首拍持续补重力。起点仅用于录波，不跟踪位置，也不启动定时波形。 */
        *command = (AxisLiteCommand_s){.mode = AXIS_CONTROL_TORQUE, .gravity_only = true, .ref.position = run->experiment.origin};
        return true;
    }
    return Generate(stage, joint, command);
}

/**
 * @brief NORMAL 转发外部参考；其他阶段忽略 ref，使用内部命令。任一路失败都不给力矩。
 * @note 只在状态切换时重置控制器和陷波历史，避免等待期状态带入激励期；最终限幅由调用方执行。
 */
float AxisStageStep(AxisStage_s *stage, AxisLiteInstance *axis, const AxisLiteState_s *state, const AxisLiteRef_s *ref, float dt_s)
{
    if (!stage || !axis || !axis->params)
        return 0.0f;
    AxisLiteCommand_s command = {0};
    if (stage->stage == AXIS_LITE_STAGE_NORMAL)
    {
        command.gravity_only = !ref;
        command.mode = command.gravity_only ? AXIS_CONTROL_TORQUE : AXIS_CONTROL_POSITION;
        if (ref)
            command.ref = *ref;
    }
    else
    {
        if (!state)
        {
            AxisLiteReset(axis);
            return 0.0f;
        }
        const float gear = axis->params->gear_ratio;
        AxisLiteState_s joint = {state->position / gear, state->speed / gear, state->torque * gear};
        const AxisExperimentStatus_e previous = stage->runtime.experiment.status;
        if (!UpdateStage(stage, &joint, dt_s, &command))
        {
            AxisLiteReset(axis);
            return 0.0f;
        }
        command.disable_gravity = stage->stage == AXIS_LITE_STAGE_FEEDBACK_CHECK || stage->stage == AXIS_LITE_STAGE_TORQUE_CHECK;
        if (previous != stage->runtime.experiment.status)
            AxisLiteReset(axis);
    }
    if (!AxisLiteStep(axis, state, &command, dt_s))
        return 0.0f;
    return axis->sample.requested;
}

#endif
