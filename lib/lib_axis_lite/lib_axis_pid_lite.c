/**
 * @file lib_axis_pid_lite.c
 * @brief 轻量级单轴关节控制驱动模块实现（位置 + 速度串级或并联双 PID）
 * @author TRW
 * @date 2026-11-06
 */

#include "lib_axis_pid_lite.h"
#include "app_cfg.h"

#if defined(LIB_AXIS_PID_LITE_USED) && defined(LIB_PID_USED)

#include "lib_math.h"
#include <string.h>

/**
 * @brief 把 PID 调试块的起始通道收敛到 uint8_t 可安全加 5 的范围
 * @param ch 期望起始通道
 * @return 收敛后的起始通道
 */
static inline uint8_t ClampVofaPidBase(uint16_t ch)
{
    return (ch > (uint16_t)(UINT8_MAX - 5u)) ? (uint8_t)(UINT8_MAX - 5u) : (uint8_t)ch;
}

/** @brief 控制核复位回调：清位置环、速度环及首次计算标志。 */
static void ResetPid(void *context);
/** @brief 控制核饱和回调：根据最终力矩差修正速度环积分。 */
static void TrackPid(void *context, float requested, float applied, float gain);
/** @brief 控制核闭环回调：计算速度或位置控制，返回含前馈的输出侧力矩。 */
static float CalculatePid(void *context, const AxisLiteSample_s *sample, float feedforward);

/**
 * @brief 复制单轴配置，选用临时或正式 PID，设置环绕角误差并绑定到通用控制核。
 * @return 0 成功，−1 表示配置或控制核初始化失败；具体波形还会在等待结束、实际起点已知后校验。
 */
int8_t AxisPidLiteInit(AxisPidLiteInstance *inst, const AxisPidLite_Init_Config_s *cfg)
{
    if (inst == NULL || cfg == NULL || !AXIS_LITE_STAGE_VALID(cfg->stage) ||
        (cfg->mode != AXIS_PID_LITE_CASCADE && cfg->mode != AXIS_PID_LITE_PARALLEL))
    {
        return -1;
    }

    memset(inst, 0, sizeof(AxisPidLiteInstance));
    inst->stages.stage = cfg->stage;
    inst->stages.config = cfg->experiment;
    inst->stages.wrap_range = cfg->error_normalize_enable ? cfg->error_normalize_range : 0.0f;
    inst->mode = cfg->mode;
    inst->stages.delay_ms = cfg->delay_ms;
    inst->vofa_enable = cfg->vofa_enable; // 位掩码：基础块 / 位置环 / 速度环，见 AxisPidLiteVofa_e
    /* 起始通道 0 按 1 处理（CH0 是 DWT 时间戳，不能被数据覆盖）。
     * 基础块上限收敛到 244（base+11）、两个 PID 块收敛到 250（base+5），
     * 保证 uint8_t 通道号相加不溢出。
     * 两个 PID 块未显式指定起始通道时，默认紧接在基础块之后：
     *   速度环 = base+12（占 6 通道）、位置环 = base+18（占 6 通道），
     *   避免两者都落到默认 CH1、和基础块互相覆盖。
     * 超出 VOFA_CHANNELS 的部分由 VofaSetChannel 自动丢弃，不会越界写缓冲。 */
    inst->vofa_base_ch = (cfg->vofa_base_ch == 0) ? 1 : cfg->vofa_base_ch;
    if (inst->vofa_base_ch > (uint8_t)(UINT8_MAX - 11))
    {
        inst->vofa_base_ch = (uint8_t)(UINT8_MAX - 11);
    }
    inst->vofa_vel_pid_base_ch =
        (cfg->vofa_vel_pid_base_ch == 0) ? ClampVofaPidBase((uint16_t)inst->vofa_base_ch + 12u) : ClampVofaPidBase((uint16_t)cfg->vofa_vel_pid_base_ch);
    inst->vofa_pos_pid_base_ch =
        (cfg->vofa_pos_pid_base_ch == 0) ? ClampVofaPidBase((uint16_t)inst->vofa_base_ch + 18u) : ClampVofaPidBase((uint16_t)cfg->vofa_pos_pid_base_ch);
    inst->params = cfg->params;

    /* 位置环：环绕轴(WRAP)设 2π，位置误差取最短路径 wrap 到 [-π, π)，边界不跳变。
     * 顶层 error_normalize_enable 与 pos_pid 自带的掩码/范围等效，这里统一归一到 pos_pid。 */
    PID_Init_Config_s pos_pid_cfg = cfg->pos_pid;
    PID_Init_Config_s vel_pid_cfg = cfg->vel_pid;
    /* 06～12 辨识时只替换局部配置副本，不把临时增益写回正式参数。
     * 07、10～12 用位置环；06、08、09 只用速度环。 */
    if (cfg->bootstrap.enabled && cfg->stage >= AXIS_LITE_STAGE_VELOCITY_COARSE && cfg->stage <= AXIS_LITE_STAGE_ACTUATOR)
    {
        const bool position = cfg->stage == AXIS_LITE_STAGE_POSITION_COARSE || cfg->stage >= AXIS_LITE_STAGE_INERTIA_FINE;
        const float integral = cfg->bootstrap.velocity_ki;
        if (!isfinite(cfg->bootstrap.velocity_kp) || cfg->bootstrap.velocity_kp <= 0.0f || !isfinite(integral) || integral < 0.0f ||
            (position && (!isfinite(cfg->bootstrap.position_kp) || cfg->bootstrap.position_kp <= 0.0f)) ||
            (integral > 0.0f && (!isfinite(cfg->bootstrap.integral_limit) || cfg->bootstrap.integral_limit <= 0.0f)))
            return -1;
        inst->mode = AXIS_PID_LITE_CASCADE;
        pos_pid_cfg = (PID_Init_Config_s){.kp = cfg->bootstrap.position_kp};
        vel_pid_cfg = (PID_Init_Config_s){
            .kp = cfg->bootstrap.velocity_kp, .ki = integral, .integral_limit = cfg->bootstrap.integral_limit, .config_mask = PID_ENABLE_INTEGRAL_LIMIT};
    }
    if (cfg->error_normalize_enable && cfg->error_normalize_range > 0.0f)
    {
        pos_pid_cfg.error_normalize_range = cfg->error_normalize_range;
        pos_pid_cfg.config_mask |= PID_ENABLE_ERROR_NORMALIZE;
    }
    LibPIDInit(&inst->pos_pid, &pos_pid_cfg);

    LibPIDInit(&inst->vel_pid, &vel_pid_cfg);

    const AxisLiteController_s controller = {.context = inst, .calculate = CalculatePid, .reset = ResetPid, .track = TrackPid};
    return AxisLiteInit(&inst->axis, &inst->params, controller, cfg->dt_max, &cfg->notch) ? 0 : -1;
}

/**
 * @brief 播种 PID 微分状态，避免首次闭环按 (0 - 当前值)/dt 打出 D 尖峰
 * @note 与 lib_motor 的 MotorSeedStage 一致：把 last_error/last_measure 对齐到当前值，
 *       并清掉微分及微分滤波状态；积分状态由 LibPIDInit 清零，这里不动。
 */
static inline void SeedPid(PIDInstance *pid, float setpoint, float measure)
{
    float error = setpoint - measure;
    if ((pid->config_mask & PID_ENABLE_ERROR_NORMALIZE) && pid->error_normalize_range > 0.0f)
    {
        float half = pid->error_normalize_range * 0.5f;
        error = Lib_Math_WrapAngle(error, -half, half);
    }

    pid->measure = measure;
    pid->last_measure = measure;
    pid->last_error = error;
    pid->d_out = 0.0f;
    pid->last_d_out = 0.0f;
}

/** @brief 只清两环的运行历史，下次闭环重新对齐反馈。控制模式切换时不能顺带重启整个实验。 */
static void ResetPid(void *context)
{
    AxisPidLiteInstance *inst = context;
    LibPIDReset(&inst->pos_pid);
    LibPIDReset(&inst->vel_pid);
    inst->pid_seeded = 0;
}

/** @brief 供 app 在失能边沿调用。与 ResetPid 不同，还清实验计时、档号、锁存故障及旧 DWT 时基。 */
void AxisPidLiteResetFeedback(AxisPidLiteInstance *inst)
{
    if (!inst)
        return;
    AxisStageReset(&inst->stages, &inst->axis);
    inst->clock_started = false;
}

/** @brief 以调用方传入的秒数推进 Stage，返回未限幅电机力矩 (Nm)；内部按当前绑定回调选择 PID 或 LQR。 */
float AxisPidLiteStep(AxisPidLiteInstance *inst, const AxisLiteState_s *state, const AxisLiteRef_s *ref, float dt_s)
{
    return inst ? AxisStageStep(&inst->stages, &inst->axis, state, ref, dt_s) : 0.0f;
}

/** @brief 力矩饱和只回传到输出力矩的速度环。两项力矩已换到输出侧，不再除减速比。 */
static void TrackPid(void *context, float requested, float applied, float gain)
{
    AxisPidLiteInstance *inst = context;
    if (inst->pid_seeded)
        LibPIDTrackSaturation(&inst->vel_pid, requested, applied, gain);
}

/** @brief 将 app 合力矩交给通用限幅器；实际绑定的控制器负责处理饱和，空实例返回零。 */
float AxisPidLiteLimitTorque(AxisPidLiteInstance *inst, float requested, float motor_limit, float backcalc_gain)
{
    return inst ? AxisLiteLimitTorque(&inst->axis, requested, motor_limit, backcalc_gain) : 0.0f;
}

/**
 * @brief 根据控制模式计算反馈和前馈之和 (输出侧 Nm)。速度模式跳过位置环。
 * @note 串级把参考速度送入位置环、模型力矩送入速度环；并联则将两支路力矩与模型力矩相加。
 *       数值异常时 NORMAL 仅保留重力，实验返回 NAN 让上层中止，不能把异常当成有效测量。
 */
static float CalculatePid(void *context, const AxisLiteSample_s *sample, float feedforward)
{
    AxisPidLiteInstance *inst = context;
    const bool cascade = inst->mode == AXIS_PID_LITE_CASCADE;
    float velocity = sample->ref.speed;
    float position_torque = 0.0f;
    if (sample->mode == AXIS_CONTROL_POSITION)
    {
        if (!inst->pid_seeded)
            SeedPid(&inst->pos_pid, sample->ref.position, sample->state.position);
        const float output = LibPIDCalculate(&inst->pos_pid, sample->ref.position, sample->state.position, cascade ? velocity : 0.0f, sample->dt);
        if (cascade)
            velocity = output;
        else
            position_torque = output;
    }
    if (!inst->pid_seeded)
    {
        SeedPid(&inst->vel_pid, velocity, sample->state.speed);
        inst->pid_seeded = 1;
    }
    float torque = LibPIDCalculate(&inst->vel_pid, velocity, sample->state.speed, cascade ? feedforward : 0.0f, sample->dt);
    if (!cascade)
        torque = position_torque + torque + feedforward;
    if (!Lib_Math_IsFinite(torque))
    {
        ResetPid(inst);
        return inst->stages.stage == AXIS_LITE_STAGE_NORMAL ? inst->params.gravity_ff : NAN;
    }
    return torque;
}

#endif
