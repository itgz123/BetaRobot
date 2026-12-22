/**
 * @file lib_axis_pid_lite.c
 * @brief 单轴控制：PID、LQR 和 LQI 共用激励、动力学前馈、陷波及最终限幅。
 * @author TRW
 * @date 2026-11-06
 */

#include "lib_axis_pid_lite.h"
#include "app_cfg.h"

#if defined(LIB_AXIS_PID_LITE_USED) && defined(LIB_PID_USED)

#include "bsp_dwt.h"
#include "lib_math.h"
#include "drv_vofa.h"
#ifdef LIB_TRAJ_USED
#include "lib_traj_jerk.h"
#endif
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

/** @brief 在初始化时计算有限深度二阶陷波系数，检查量化后的极点稳定性。 */
static bool InitNotch(AxisNotch_s *filter, const AxisNotchConfig_s *cfg)
{
    if (cfg->depth_db == 0.0f)
        return true;
    if (!Lib_Math_IsFinite(cfg->sample_hz) || !Lib_Math_IsFinite(cfg->frequency_hz) || !Lib_Math_IsFinite(cfg->quality) || !Lib_Math_IsFinite(cfg->depth_db) ||
        cfg->frequency_hz <= 0.0f || cfg->frequency_hz >= 0.5f * cfg->sample_hz || cfg->quality <= 0.0f || cfg->depth_db < 0.0f)
        return false;

    const float omega = M_2PI * cfg->frequency_hz / cfg->sample_hz;
    float sine, cosine;
    Lib_Math_SinCos(omega, &sine, &cosine);
    const float alpha = sine / (2.0f * cfg->quality);
    const float beta = alpha * Lib_Math_Pow(10.0f, -cfg->depth_db / 20.0f);
    filter->b0 = (1.0f + beta) / (1.0f + alpha);
    filter->b1 = -2.0f * cosine / (1.0f + alpha);
    filter->b2 = (1.0f - beta) / (1.0f + alpha);
    filter->a2 = (1.0f - alpha) / (1.0f + alpha);
    filter->enabled = Lib_Math_Fabs(filter->a2) < 1.0f && Lib_Math_Fabs(filter->b1) < 1.0f + filter->a2;
    return filter->enabled;
}

/** @brief 过滤输出侧合力矩 (Nm)。首拍按恒定输入初始化，避免重力补偿产生启动瞬态。 */
static float FilterTorque(AxisNotch_s *filter, float input)
{
    if (!filter->enabled)
        return input;
    if (!filter->seeded)
    {
        filter->delay1 = (1.0f - filter->b0) * input;
        filter->delay2 = (filter->b2 - filter->a2) * input;
        filter->seeded = true;
    }
    const float output = filter->b0 * input + filter->delay1;
    filter->delay1 = filter->b1 * (input - output) + filter->delay2;
    filter->delay2 = filter->b2 * input - filter->a2 * output;
    return output;
}

#ifdef LIB_TRAJ_USED
/** @brief 按指定档位的 V/A/J 约束规划静止到静止的单程轨迹。 */
static bool PlanJerkLeg(LibTraj_Traj_s *plan, const AxisLiteJerkLevel_s *motion, float start, float end)
{
    const LibTrajJerkPlan_Request_s request = {.p0 = start, .p1 = end, .vmax = motion->vmax, .amax = motion->amax, .jmax = motion->jmax};
    return LibTrajJerkPlan(plan, &request) == LIB_TRAJ_JERK_PLAN_OK;
}

/** @brief 初始化时规划各档完整单程并缓存微秒周期，换档和延迟预览只查轨迹。 */
static bool InitJerk(AxisPidLiteInstance *inst)
{
    AxisLiteJerkParam_s *motion = &inst->jerk_params;
    if (!Lib_Math_IsFinite(motion->hold_s) || motion->hold_s < 0.0f || motion->position_min >= motion->position_max ||
        motion->num_levels == 0 || motion->num_levels > AXIS_LITE_JERK_MAX_LEVELS)
        return false;
    for (uint8_t index = 0; index < motion->num_levels; ++index)
    {
        AxisLiteJerkLevel_s *level = &motion->levels[index];
        LibTraj_Traj_s *plan = &inst->jerk_plan[index];
        if (!PlanJerkLeg(plan, level, motion->position_min, motion->position_max) || plan->total <= 0.0f)
            return false;
        if (level->cycles == 0)
            level->cycles = 1;
        inst->jerk_leg_us[index] = (uint64_t)((plan->total + motion->hold_s) * 1e6f + 0.5f);
        inst->jerk_period_us += 2u * inst->jerk_leg_us[index] * level->cycles;
    }
    return inst->jerk_period_us > 0;
}
#endif

#ifdef LIB_LQR_USED
/**
 * @brief 按 J·θ'' = τ 的零阶保持离散模型求本轴 K。LQI 由 lib_lqr 增广位置误差积分。
 * @warning Riccati 求解可能迭代数千轮，只允许在非实时初始化时调用，不在使能、复位或控制周期内重算。
 */
static bool InitLqr(AxisLiteLqr_s *axis, const AxisPidLite_Init_Config_s *cfg)
{
    const AxisLiteLqrConfig_s *weights = &cfg->lqr;
    const float dt = weights->sample_period_s;
    const float inertia = cfg->params.inertia;
    const bool integral = cfg->loop == AXIS_PID_LITE_LQI;
    if (!Lib_Math_IsFinite(dt) || dt <= 0.0f || !Lib_Math_IsFinite(inertia) || inertia <= 0.0f)
        return false;
    if (integral && (weights->q_integral <= 0.0f || !Lib_Math_IsFinite(weights->integral_limit_nm) || weights->integral_limit_nm < 0.0f))
        return false;

    static const float position_map[] = {1.0f, 0.0f};
    LibLqrConfig_s model = {.state_dim = 2, .input_dim = 1, .integral_dim = integral ? 1u : 0u, .dt = dt, .integral_map = position_map};
    const float transition[] = {1.0f, dt, 0.0f, 1.0f};
    const float input[] = {0.5f * dt * dt / inertia, dt / inertia};
    const float weight[] = {weights->q_position, 0.0f, 0.0f, weights->q_speed};
    const float augmented_weight[] = {weights->q_position, 0.0f, 0.0f, 0.0f, weights->q_speed, 0.0f, 0.0f, 0.0f, weights->q_integral};
    const LibLqrDesign_s design = {.state_matrix = transition,
                                   .input_matrix = input,
                                   .state_weight = integral ? augmented_weight : weight,
                                   .input_weight = &weights->r_torque,
                                   .max_iterations = 50000,
                                   .tolerance = 1e-11};
    double workspace[LIB_LQR_SOLVER_SIZE(3, 1)];
    if (LibLqrSolveGain(&model, &design, workspace, LIB_LQR_SOLVER_SIZE(3, 1), axis->gain, &axis->iterations) != LIB_LQR_OK)
        return false;
    if (integral && axis->gain[2] == 0.0f)
        return false;
    if (integral && weights->integral_limit_nm > 0.0f)
    {
        axis->integral_limit_rad_s = weights->integral_limit_nm / Lib_Math_Fabs(axis->gain[2]);
        model.integral_limit = &axis->integral_limit_rad_s;
    }
    return LibLqrInit(&axis->controller, &model, axis->gain, axis->storage, LIB_LQR_RUNTIME_SIZE(1, 1)) == LIB_LQR_OK;
}

/** @brief 清除 LQI 积分和上一拍观测量，保留本轴初始化时已求得的 K。 */
static void ResetLqr(AxisLiteLqr_s *axis)
{
    LibLqrReset(&axis->controller);
    axis->integral_before = 0.0f;
    axis->integral_updated = false;
    axis->feedback_torque = 0.0f;
}
#endif

/** @brief 保存三项独立配置，仅初始化所选激励和闭环需要的轨迹或状态反馈增益。 */
int8_t AxisPidLiteInit(AxisPidLiteInstance *inst, const AxisPidLite_Init_Config_s *cfg)
{
    if (inst == NULL || cfg == NULL || cfg->loop > AXIS_PID_LITE_LQI || cfg->excitation > AXIS_LITE_EXC_JERK || (cfg->ff_mask & ~AXIS_LITE_FF_ALL))
    {
        return -1;
    }

    memset(inst, 0, sizeof(AxisPidLiteInstance));
    if (!Lib_Math_IsFinite(cfg->params.gravity_offset) || !Lib_Math_IsFinite(cfg->params.torque_bias) || !Lib_Math_IsFinite(cfg->params.feedforward_delay_s) ||
        cfg->params.feedforward_delay_s < 0.0f || !InitNotch(&inst->notch, &cfg->notch))
        return -1;
    inst->ff_mask = cfg->ff_mask;
    inst->excitation = cfg->excitation;
    inst->loop = cfg->loop;
    if (cfg->loop == AXIS_PID_LITE_LQR || cfg->loop == AXIS_PID_LITE_LQI)
    {
#ifdef LIB_LQR_USED
        if (!InitLqr(&inst->lqr, cfg))
            return -1;
#else
        return -1;
#endif
    }
    inst->pulse_params = cfg->pulse_params;
    inst->jerk_params = cfg->jerk_params;
    if (cfg->excitation == AXIS_LITE_EXC_JERK)
    {
#ifdef LIB_TRAJ_USED
        if (!InitJerk(inst))
            return -1;
#else
        return -1;
#endif
    }
    if (cfg->excitation == AXIS_LITE_EXC_CV)
    {
        const FrictionCvParam_s *cv = &cfg->friction_cv_params;
        if (cv->num_speeds == 0 || cv->num_speeds > AXIS_LITE_CV_MAX_SPEEDS)
            return -1;
        for (uint8_t index = 0; index < cv->num_speeds; ++index)
            if (!Lib_Math_IsFinite(cv->speeds[index]) || cv->speeds[index] <= 0.0f)
                return -1;
    }
    inst->delay_ms = cfg->delay_ms;
    inst->dt_max = cfg->dt_max;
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

    // 初始化扫频参数
    inst->chirp_params = cfg->chirp_params;

    // 初始化正弦参数
    inst->sine_params = cfg->sine_params;

    // 初始化多正弦叠加参数
    inst->multi_sine_params = cfg->multi_sine_params;

    // 初始化多正弦扫频（逐频点单音）参数
    inst->sine_sweep_params = cfg->sine_sweep_params;

    // 初始化匀速摩擦辨识参数
    inst->friction_cv_params = cfg->friction_cv_params;

    /* 位置环：环绕轴(WRAP)设 2π，位置误差取最短路径 wrap 到 [-π, π)，边界不跳变。
     * 顶层 error_normalize_enable 与 pos_pid 自带的掩码/范围等效，这里统一归一到 pos_pid。 */
    PID_Init_Config_s pos_pid_cfg = cfg->pos_pid;
    if (cfg->error_normalize_enable && cfg->error_normalize_range > 0.0f)
    {
        pos_pid_cfg.error_normalize_range = cfg->error_normalize_range;
        pos_pid_cfg.config_mask |= PID_ENABLE_ERROR_NORMALIZE;
    }
    LibPIDInit(&inst->pos_pid, &pos_pid_cfg);

    LibPIDInit(&inst->vel_pid, &cfg->vel_pid);

    return 0;
}

/**
 * @brief 计算本次调用间隔 dt
 * @param inst 实例指针
 * @param now_us 当前时间戳 (us)
 * @return 调用间隔 (s)，首帧为 0；超过 dt_max 时按 dt_max 钳位
 */
static inline float CalcDt(AxisPidLiteInstance *inst, uint64_t now_us)
{
    float dt = 0.0f;
    if (inst->calc_flag && now_us > inst->last_calc_us)
    {
        dt = (float)(now_us - inst->last_calc_us) * 1e-6f;
    }
    inst->last_calc_us = now_us;
    inst->calc_flag = 1;

    if (inst->dt_max > 0.0f && dt > inst->dt_max)
    {
        dt = inst->dt_max;
    }
    return dt;
}

/** @brief 按微秒取周期余数再转秒，避免长时间使能后浮点时间丢失单拍精度。 */
static float CycleTime(uint64_t elapsed_us, float period_s)
{
    if (!Lib_Math_IsFinite(period_s) || period_s <= 0.0f)
        return 0.0f;
    const uint64_t period_us = (uint64_t)(period_s * 1e6f + 0.5f);
    return period_us ? (float)(elapsed_us % period_us) * 1e-6f : 0.0f;
}

/**
 * @brief 安全获取外部设定值，NAN时返回默认值
 */
static inline float SafeGetRef(const float *ptr, float default_val)
{
    float val = (ptr != NULL) ? *ptr : default_val;
    return Lib_Math_IsFinite(val) ? val : default_val;
}

/** @brief 按参考速度选取双向参数，摩擦力矩 = 库仑幅值 × tanh(v / 速度尺度) + 黏性系数 × v。 */
static float CalcFriction(const AxisLiteParams_s *params, float speed)
{
    if (speed == 0.0f)
        return 0.0f;
    const float coulomb = speed > 0.0f ? params->friction_coulomb_pos : params->friction_coulomb_neg;
    const float viscous = speed > 0.0f ? params->friction_viscous_pos : params->friction_viscous_neg;
    const float width = params->friction_speed_deadband;
    const float direction = width > 0.0f ? Lib_Math_Tanh(speed / width) : Lib_Math_CopySign(1.0f, speed);
    return coulomb * direction + viscous * speed;
}

/**
 * @brief 计算惯量前馈和摩擦前馈，累加到总前馈
 * @param ref_acc 参考加速度 (rad/s²)，惯量前馈用
 * @param ff_speed 摩擦前馈用的速度 (rad/s)，调用方传**参考速度**：
 *        用实际速度时，静止/过零处速度噪声会让 Coulomb 项在 ±Tc 之间跳变，
 *        相当于负阻尼，容易激起 5~20 Hz 极限环（见记 2026-11-23 qqq.csv）。
 */
static inline void CalcFeedforward(AxisPidLiteInstance *inst, float ref_acc, float ff_speed)
{
    inst->params.inertia_ff = (inst->ff_mask & AXIS_LITE_FF_INERTIA) ? inst->params.inertia * ref_acc : 0.0f;
    inst->params.friction_ff = (inst->ff_mask & AXIS_LITE_FF_FRICTION) ? CalcFriction(&inst->params, ff_speed) : 0.0f;
    inst->params.total_ff = inst->params.gravity_ff + inst->params.inertia_ff + inst->params.friction_ff;
    if (!Lib_Math_IsFinite(inst->params.total_ff))
    {
        inst->params.total_ff = inst->params.gravity_ff;
    }
}

/** @brief 各频点振幅的线性步长，单频时只取起始振幅。 */
static float AmplitudeStep(float start, float end, uint8_t count)
{
    return count > 1 ? (end - start) / (float)(count - 1) : 0.0f;
}

/** @brief 叠加线性变幅的整数倍频正弦。每拍只调用一次 SinCos，再按和角公式递推各次谐波。 */
static float GenerateMultiSineTorque(const MultiSineParam_s *params, float time_s)
{
    if (params->duration <= 0.0f || params->num_freqs == 0)
        return 0.0f;
    const float step = AmplitudeStep(params->amplitude_start, params->amplitude_end, params->num_freqs);
    float sine, cosine;
    Lib_Math_SinCos(M_2PI * time_s / params->duration, &sine, &cosine);
    float harmonic_sin = sine;
    float harmonic_cos = cosine;
    float torque = 0.0f;
    for (uint8_t index = 0; index < params->num_freqs; ++index)
    {
        torque += (params->amplitude_start + (float)index * step) * harmonic_sin;
        const float next_sin = harmonic_sin * cosine + harmonic_cos * sine;
        harmonic_cos = harmonic_cos * cosine - harmonic_sin * sine;
        harmonic_sin = next_sin;
    }
    return torque;
}

/**
 * @brief 生成多正弦扫频力矩设定值（逐频点单音，同一时间只有一个正弦）
 * @param params 扫频参数结构体指针
 * @param elapsed_us 延时结束后的累计时间 (μs)
 * @return 叠加力矩 (Nm)
 * @note 第 i 个频点：0~duration 秒输出 amplitude·sin(2π·f_i·t_local)（初相 0），
 *       之后 duration~duration+interval 秒输出 0（等待），再切到下一频点；
 *       一轮结束后从第一频点循环。
 */
static inline float GenerateSineSweepTorque(const SineSweepParam_s *params, uint64_t elapsed_us)
{
    // 保护：无频点或单频时长非正时无法定义时序，直接返回 0
    if (params->num_freqs == 0 || params->duration <= 0.0f)
    {
        return 0.0f;
    }

    float interval = (params->interval > 0.0f) ? params->interval : 0.0f;
    float slot = params->duration + interval; // 单个频点占用时长 (s)
    float cycle = slot * (float)params->num_freqs;
    if (cycle <= 0.0f)
    {
        return 0.0f;
    }

    float t_cycle = CycleTime(elapsed_us, cycle);

    uint8_t idx = (uint8_t)(t_cycle / slot);
    if (idx >= params->num_freqs) // 浮点舍入兜底
    {
        idx = (uint8_t)(params->num_freqs - 1u);
    }

    float t_local = t_cycle - (float)idx * slot; // 本频点内部时间 (s)
    if (t_local >= params->duration)
    {
        return 0.0f; // 频点间等待段：不输出正弦
    }

    float freq = params->start_freq + (float)idx * params->freq_step; // Hz
    if (freq <= 0.0f)
    {
        return 0.0f;
    }

    const float amplitude = params->amplitude_start + (float)idx * AmplitudeStep(params->amplitude_start, params->amplitude_end, params->num_freqs);
    return amplitude * Lib_Math_Sin(M_2PI * freq * t_local);
}

/**
 * @brief 计算匀速摩擦辨识的速度设定值（状态机：换向 + wrap 行程累计）
 * @param inst 实例指针
 * @param angle 反馈位置 (rad，输出侧)
 * @return 速度设定值 (rad/s)，同一档正反各跑一程，负向结束后切换下一档
 * @note 限位模式按绝对角度阈值换向；wrap 模式按本方向累计行程换向。
 *       反馈位置若为 ±π 环绕值，相邻两拍差超过 π 时自动展开，避免误判行程。
 */
static inline float CalcFrictionCvVelocity(AxisPidLiteInstance *inst, float angle)
{
    const FrictionCvParam_s *params = &inst->friction_cv_params;

    if (!inst->friction_cv_flag)
    {
        inst->cv_speed_index = 0;
        inst->friction_cv_dir = 1.0f; // 首次进入：先正向
        inst->friction_cv_travel = 0.0f;
        inst->friction_cv_last_angle = angle;
        inst->friction_cv_flag = 1;
    }

    // 相邻两拍的角度差；处理 wrap 轴在 ±π 处的跳变
    float d_angle = angle - inst->friction_cv_last_angle;
    if (d_angle > M_PI)
    {
        d_angle -= M_2PI;
    }
    else if (d_angle < -M_PI)
    {
        d_angle += M_2PI;
    }
    inst->friction_cv_last_angle = angle;

    bool reverse = false;
    if (params->wrap_mode)
    {
        inst->friction_cv_travel += d_angle;
        reverse = params->turns > 0.0f && inst->friction_cv_dir * inst->friction_cv_travel >= params->turns * M_2PI;
    }
    else if (params->limit_min < params->limit_max)
    {
        reverse = inst->friction_cv_dir > 0.0f ? angle >= params->limit_max : angle <= params->limit_min;
    }
    if (reverse)
    {
        inst->friction_cv_travel = 0.0f;
        inst->friction_cv_dir = -inst->friction_cv_dir;
        if (inst->friction_cv_dir > 0.0f && ++inst->cv_speed_index == params->num_speeds)
            inst->cv_speed_index = 0;
    }
    return inst->friction_cv_dir * params->speeds[inst->cv_speed_index];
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

/** @brief 复位闭环、激励时基和换向历史，保留配置及预计算轨迹。 */
void AxisPidLiteResetFeedback(AxisPidLiteInstance *inst)
{
    if (inst == NULL)
        return;
    LibPIDReset(&inst->pos_pid);
    LibPIDReset(&inst->vel_pid);
#ifdef LIB_LQR_USED
    ResetLqr(&inst->lqr);
#endif
    inst->pid_seeded = 0;
    inst->calc_flag = 0;
    inst->init_flag = 0;
    inst->friction_cv_flag = 0;
#ifdef LIB_TRAJ_USED
    inst->jerk_level_index = 0;
#endif
    inst->injection_torque = 0.0f;
    inst->notch.seeded = false;
}

static float AxisGearRatio(const AxisPidLiteInstance *inst)
{
    const float gear = inst->params.gear_ratio;
    return Lib_Math_IsFinite(gear) && gear != 0.0f ? gear : 1.0f;
}

/** @brief LQI 输出用更新前的积分，先撤回加深饱和的增量，再将本拍轴侧力矩残差按 −Ki 反算到下拍积分。 */
float AxisPidLiteLimitTorque(AxisPidLiteInstance *inst, float requested, float motor_limit, float backcalc_gain)
{
    if (inst == NULL || !Lib_Math_IsFinite(requested) || !Lib_Math_IsFinite(motor_limit) || motor_limit < 0.0f)
        return 0.0f;
    const float applied = Lib_Math_Clamp(requested, -motor_limit, motor_limit);
    if (applied == requested)
        return applied;
    const float gear = AxisGearRatio(inst);
#ifdef LIB_LQR_USED
    if (inst->loop == AXIS_PID_LITE_LQI)
    {
        AxisLiteLqr_s *axis = &inst->lqr;
        if (!axis->integral_updated)
            return applied;
        const float residual = (applied - requested) * gear;
        const float integral_gain = -axis->gain[2];
        const float delta_torque = integral_gain * (axis->storage[0] - axis->integral_before);
        if (residual * delta_torque < 0.0f)
            axis->storage[0] = axis->integral_before;
        if (Lib_Math_IsFinite(backcalc_gain) && backcalc_gain > 0.0f)
        {
            const float fraction = Lib_Math_Clamp(backcalc_gain * axis->controller.cfg.dt, 0.0f, 1.0f);
            axis->storage[0] += fraction * residual / integral_gain;
            if (axis->integral_limit_rad_s > 0.0f)
                axis->storage[0] = Lib_Math_Clamp(axis->storage[0], -axis->integral_limit_rad_s, axis->integral_limit_rad_s);
        }
        return applied;
    }
#endif
    if (inst->pid_seeded && inst->loop != AXIS_PID_LITE_OPEN)
    {
        LibPIDTrackSaturation(&inst->vel_pid, requested * gear, applied * gear, backcalc_gain);
    }
    return applied;
}

static float CalcVelocityTorque(AxisPidLiteInstance *inst, float vel_set, float speed, float pos_torque, float dt)
{
    if (inst->loop == AXIS_PID_LITE_PARALLEL)
    {
        float vel_torque = LibPIDCalculate(&inst->vel_pid, vel_set, speed, 0.0f, dt);
        return pos_torque + vel_torque + inst->params.total_ff;
    }
    return LibPIDCalculate(&inst->vel_pid, vel_set, speed, inst->params.total_ff, dt);
}

#ifdef LIB_LQR_USED
/** @brief 用当前拍位置、速度误差计算负反馈，环绕轴先取最短角差；仅 LQI 令 z[k+1] = z[k] + dt·位置误差。 */
static float CalcLqrTorque(AxisPidLiteInstance *inst, float angle, float speed, float ref_pos, float ref_vel, float dt)
{
    AxisLiteLqr_s *axis = &inst->lqr;
    float error[] = {angle - ref_pos, speed - ref_vel};
    if ((inst->pos_pid.config_mask & PID_ENABLE_ERROR_NORMALIZE) && inst->pos_pid.error_normalize_range > 0.0f)
    {
        const float half = inst->pos_pid.error_normalize_range * 0.5f;
        error[0] = Lib_Math_WrapAngle(error[0], -half, half);
    }
    axis->integral_before = inst->loop == AXIS_PID_LITE_LQI ? axis->storage[0] : 0.0f;
    if (LibLqrCalculate(&axis->controller, error, NULL, NULL, &axis->feedback_torque) != LIB_LQR_OK ||
        !Lib_Math_IsFinite(inst->params.total_ff + axis->feedback_torque))
    {
        ResetLqr(axis);
        return inst->params.gravity_ff;
    }
    axis->integral_updated = inst->loop == AXIS_PID_LITE_LQI && dt > 0.0f;
    if (inst->loop == AXIS_PID_LITE_LQI && !axis->integral_updated)
        axis->storage[0] = axis->integral_before;
    return inst->params.total_ff + axis->feedback_torque;
}
#endif

/** @brief 按闭环类型叠加反馈，开环仅返回前馈；力矩激励在本函数外统一叠加。 */
static float CalcClosedLoop(AxisPidLiteInstance *inst, float angle, float speed, float ref_pos, float ref_vel, float dt)
{
    if (inst->loop == AXIS_PID_LITE_OPEN)
        return inst->params.total_ff;
#ifdef LIB_LQR_USED
    if (inst->loop == AXIS_PID_LITE_LQR || inst->loop == AXIS_PID_LITE_LQI)
        return CalcLqrTorque(inst, angle, speed, ref_pos, ref_vel, dt);
#endif

    const bool parallel = inst->loop == AXIS_PID_LITE_PARALLEL;
    float pos_output = 0.0f;
    float vel_set = ref_vel;
    if (inst->loop != AXIS_PID_LITE_VELOCITY)
    {
        if (!inst->pid_seeded)
            SeedPid(&inst->pos_pid, ref_pos, angle);
        pos_output = LibPIDCalculate(&inst->pos_pid, ref_pos, angle, parallel ? 0.0f : ref_vel, dt);
        if (!parallel)
            vel_set = pos_output;
    }

    // 速度环设定值此时才确定，同样在首次闭环时播种
    if (!inst->pid_seeded)
    {
        SeedPid(&inst->vel_pid, vel_set, speed);
        inst->pid_seeded = 1;
    }

    float output = CalcVelocityTorque(inst, vel_set, speed, parallel ? pos_output : 0.0f, dt);
    if (!Lib_Math_IsFinite(output))
    {
        LibPIDReset(&inst->pos_pid);
        LibPIDReset(&inst->vel_pid);
        inst->pid_seeded = 0;
        return inst->params.gravity_ff;
    }
    return output;
}

/** @brief 按本轮局部时间线性扫频，扫完到下一轮开始前不注入力矩。 */
static float GenerateChirpTorque(const ChirpParam_s *params, float time_s)
{
    if (time_s >= params->duration)
        return 0.0f;
    const float progress = time_s / params->duration;
    const float phase = M_2PI * time_s * (params->start_freq + 0.5f * progress * (params->end_freq - params->start_freq));
    float amplitude = params->amplitude_start;
    if (params->amplitude_end > 0.0f)
        amplitude += progress * (params->amplitude_end - amplitude);
    return amplitude * Lib_Math_Sin(phase);
}

/** @brief 等待结束时从实测角零速起步，正常采样和延迟预览共用同一相位。 */
static AxisLiteRef_s SineReference(const AxisPidLiteInstance *inst, float time_s)
{
    const float omega = M_2PI * inst->sine_params.freq;
    const float amplitude = inst->sine_params.amplitude;
    float sine, cosine;
    Lib_Math_SinCos(omega * time_s, &sine, &cosine);
    return (AxisLiteRef_s){.position = inst->base_angle + amplitude * (1.0f - cosine),
                           .speed = amplitude * omega * sine,
                           .acceleration = amplitude * omega * omega * cosine};
}

#ifdef LIB_TRAJ_USED
/** @brief 按绝对时间查进场段或循环档位。level_index 为空时只预览，不改变当前档位。 */
static AxisLiteRef_s JerkReference(const AxisPidLiteInstance *inst, uint64_t elapsed_us, uint8_t *level_index)
{
    const AxisLiteJerkParam_s *motion = &inst->jerk_params;
    const uint64_t entry_us = (uint64_t)((inst->jerk_entry.total + motion->hold_s) * 1e6f + 0.5f);
    const LibTraj_Traj_s *plan = &inst->jerk_entry;
    uint8_t index = 0;
    bool returning = false;
    if (elapsed_us >= entry_us)
    {
        elapsed_us = (elapsed_us - entry_us) % inst->jerk_period_us;
        while (index + 1u < motion->num_levels)
        {
            const uint64_t duration_us = 2u * inst->jerk_leg_us[index] * motion->levels[index].cycles;
            if (elapsed_us < duration_us)
                break;
            elapsed_us -= duration_us;
            ++index;
        }
        plan = &inst->jerk_plan[index];
        const uint64_t leg_us = inst->jerk_leg_us[index];
        elapsed_us %= 2u * leg_us;
        returning = elapsed_us < leg_us;
        if (!returning)
            elapsed_us -= leg_us;
    }
    if (level_index != NULL)
        *level_index = index;
    const float local = (float)elapsed_us * 1e-6f;
    if (local >= plan->total)
        return (AxisLiteRef_s){.position = returning ? motion->position_min : motion->position_max};
    LibTraj_Output_s sample;
    LibTrajEval(plan, local, &sample);
    const float direction = returning ? -1.0f : 1.0f;
    return (AxisLiteRef_s){.position = returning ? motion->position_max - (sample.position - motion->position_min) : sample.position,
                           .speed = direction * sample.velocity,
                           .acceleration = direction * sample.acceleration,
                           .jerk = direction * sample.jerk};
}
#endif

/** @brief 只生成参考和附加力矩。力矩激励保持静止参考，是否实际保持由闭环类型决定。 */
static AxisLiteRef_s GenerateReference(AxisPidLiteInstance *inst, const AxisLiteRef_s *external, float angle, uint64_t elapsed_us, float dt)
{
    AxisLiteRef_s target = {.position = inst->base_angle};
    switch (inst->excitation)
    {
    case AXIS_LITE_EXC_NONE:
        break;
    case AXIS_LITE_EXC_EXTERNAL:
        target.position = SafeGetRef(&external->position, angle);
        target.speed = SafeGetRef(&external->speed, 0.0f);
        target.acceleration = SafeGetRef(&external->acceleration, 0.0f);
        target.jerk = SafeGetRef(&external->jerk, 0.0f);
        break;
    case AXIS_LITE_EXC_TORQUE_PULSE:
        if (CycleTime(elapsed_us, inst->pulse_params.duration + inst->pulse_params.interval) < inst->pulse_params.duration)
            inst->injection_torque = inst->pulse_params.amplitude;
        break;
    case AXIS_LITE_EXC_TORQUE_CHIRP:
        inst->injection_torque = GenerateChirpTorque(&inst->chirp_params, CycleTime(elapsed_us, inst->chirp_params.duration + inst->chirp_params.interval));
        break;
    case AXIS_LITE_EXC_TORQUE_MULTISINE:
        inst->injection_torque = GenerateMultiSineTorque(&inst->multi_sine_params, CycleTime(elapsed_us, inst->multi_sine_params.duration));
        break;
    case AXIS_LITE_EXC_TORQUE_SINE_SWEEP:
        inst->injection_torque = GenerateSineSweepTorque(&inst->sine_sweep_params, elapsed_us);
        break;
    case AXIS_LITE_EXC_CV:
        target.speed = CalcFrictionCvVelocity(inst, angle);
        inst->cv_position += target.speed * dt;
        target.position = inst->cv_position;
        break;
    case AXIS_LITE_EXC_SINE:
        return SineReference(inst, (float)elapsed_us * 1e-6f);
    case AXIS_LITE_EXC_JERK:
#ifdef LIB_TRAJ_USED
        return JerkReference(inst, elapsed_us, &inst->jerk_level_index);
#else
        break;
#endif
    }
    return target;
}

/** @brief 只提前摩擦和惯量的参考。已知解析轨迹直接重采样，外部指令按恒 jerk 外推。 */
static AxisLiteRef_s PreviewReference(const AxisPidLiteInstance *inst, AxisLiteRef_s target, uint64_t elapsed_us)
{
    const float preview = inst->params.feedforward_delay_s;
    if (!(inst->ff_mask & AXIS_LITE_FF_DELAY) || preview == 0.0f)
        return target;
    if (inst->excitation == AXIS_LITE_EXC_SINE)
        return SineReference(inst, (float)elapsed_us * 1e-6f + preview);
#ifdef LIB_TRAJ_USED
    if (inst->excitation == AXIS_LITE_EXC_JERK)
        return JerkReference(inst, elapsed_us + (uint64_t)(preview * 1e6f + 0.5f), NULL);
#endif
    const float delta_acc = target.jerk * preview;
    target.speed += (target.acceleration + 0.5f * delta_acc) * preview;
    target.acceleration += delta_acc;
    return target;
}

/** @brief 每拍先算实测角重力，再生成激励、按掩码补偿、执行所选闭环，最后叠加力矩激励并陷波。 */
float AxisPidLiteCalculate(AxisPidLiteInstance *inst, const AxisLiteState_s *state, const AxisLiteRef_s *ref)
{
    if (inst == NULL || state == NULL || (inst->excitation == AXIS_LITE_EXC_EXTERNAL && ref == NULL))
        return 0.0f;

    const float gear = AxisGearRatio(inst);
    const float angle = Lib_Math_IsFinite(state->position) ? state->position / gear : 0.0f;
    const float speed = Lib_Math_IsFinite(state->speed) ? state->speed / gear : 0.0f;
    inst->params.gravity_ff =
        (inst->ff_mask & AXIS_LITE_FF_GRAVITY) ? inst->params.gravity * Lib_Math_Cos(angle - inst->params.gravity_offset) + inst->params.torque_bias : 0.0f;
    inst->injection_torque = 0.0f;
    const uint64_t now_us = DWT_GetTimeUs();
    if (!inst->init_flag)
    {
        inst->init_time_us = now_us;
        inst->init_flag = 1;
    }
    const uint64_t delay_us = inst->excitation == AXIS_LITE_EXC_EXTERNAL ? 0 : (uint64_t)inst->delay_ms * 1000ULL;
    const uint64_t elapsed_us = now_us - inst->init_time_us;
    AxisLiteRef_s target = {.position = angle};
    float output = inst->params.gravity_ff;
    if (elapsed_us < delay_us)
    {
        inst->params.inertia_ff = 0.0f;
        inst->params.friction_ff = 0.0f;
        inst->params.total_ff = output;
    }
    else
    {
        if (!inst->calc_flag)
        {
            inst->base_angle = angle;
            inst->cv_position = angle;
            inst->sine_start_us = now_us;
#ifdef LIB_TRAJ_USED
            if (inst->excitation == AXIS_LITE_EXC_JERK && !PlanJerkLeg(&inst->jerk_entry, &inst->jerk_params.levels[0], angle, inst->jerk_params.position_max))
                return inst->params.gravity_ff / gear;
#endif
        }
        const float dt = CalcDt(inst, now_us);
        const uint64_t motion_us = inst->excitation == AXIS_LITE_EXC_SINE ? now_us - inst->sine_start_us : elapsed_us - delay_us;
        target = GenerateReference(inst, ref, angle, motion_us, dt);
        const AxisLiteRef_s predicted = PreviewReference(inst, target, motion_us);
        CalcFeedforward(inst, predicted.acceleration, predicted.speed);
        output = CalcClosedLoop(inst, angle, speed, target.position, target.speed, dt) + inst->injection_torque;
    }

    const float setref = FilterTorque(&inst->notch, output) / gear;
    if (inst->vofa_enable & AXIS_PID_LITE_VOFA_BASE)
    {
        /* 起始通道 B = vofa_base_ch，多轴实例各自偏移，一帧即可发多轴数据 */
        uint8_t b = inst->vofa_base_ch;
        /* B+0 ~ B+2: 测量值 */
        VofaSetChannel((uint8_t)(b + 0), angle);                // 反馈位置 (rad)
        VofaSetChannel((uint8_t)(b + 1), speed);                // 反馈速度 (rad/s)
        VofaSetChannel((uint8_t)(b + 2), state->torque * gear); // 轴侧实际力矩 (Nm)
        /* B+3 ~ B+5: 设定值 */
        VofaSetChannel((uint8_t)(b + 3), target.position);     // 位置设定值 (rad)
        VofaSetChannel((uint8_t)(b + 4), target.speed);        // 速度设定值 (rad/s)
        VofaSetChannel((uint8_t)(b + 5), target.acceleration); // 加速度设定值 (rad/s^2)
        /* B+6 ~ B+8: 前馈分量 */
        VofaSetChannel((uint8_t)(b + 6), inst->params.gravity_ff);  // 重力前馈 (Nm)
        VofaSetChannel((uint8_t)(b + 7), inst->params.inertia_ff);  // 惯量前馈 (Nm)
        VofaSetChannel((uint8_t)(b + 8), inst->params.friction_ff); // 摩擦前馈 (Nm)
        /* B+9 ~ B+10: PID 两环输出，或状态反馈的积分力矩与总反馈力矩。 */
        float position_output = inst->pos_pid.output;
        float velocity_output = inst->vel_pid.output;
#ifdef LIB_LQR_USED
        if (inst->loop == AXIS_PID_LITE_LQR || inst->loop == AXIS_PID_LITE_LQI)
        {
            position_output = -inst->lqr.gain[2] * inst->lqr.integral_before;
            velocity_output = inst->lqr.feedback_torque;
        }
#endif
        VofaSetChannel((uint8_t)(b + 9), position_output);
        VofaSetChannel((uint8_t)(b + 10), velocity_output);
        /* B+11: 陷波后、App 限幅前的电机侧请求力矩 */
        VofaSetChannel((uint8_t)(b + 11), setref);
    }

    /* 位置环 / 速度环内部变量：各占 6 通道
     * （error / p_out / i_out / d_out / feedforward_out / output），
     * 起始通道分别由两个 base 指定。
     * output = p_out + i_out + d_out + feedforward_out（再经输出滤波/限幅）。
     * error 已做误差归一化；PID 未运行时输出保持上次值。 */
    if (inst->vofa_enable & AXIS_PID_LITE_VOFA_POS_PID)
    {
        uint8_t p = inst->vofa_pos_pid_base_ch;
        VofaSetChannel((uint8_t)(p + 0), inst->pos_pid.error); // 误差 (rad)
        VofaSetChannel((uint8_t)(p + 1), inst->pos_pid.p_out);
        VofaSetChannel((uint8_t)(p + 2), inst->pos_pid.i_out);
        VofaSetChannel((uint8_t)(p + 3), inst->pos_pid.d_out);
        VofaSetChannel((uint8_t)(p + 4), inst->pos_pid.feedforward_out);
        VofaSetChannel((uint8_t)(p + 5), inst->pos_pid.output);
    }
    if (inst->vofa_enable & AXIS_PID_LITE_VOFA_VEL_PID)
    {
        uint8_t v = inst->vofa_vel_pid_base_ch;
        VofaSetChannel((uint8_t)(v + 0), inst->vel_pid.error);           // 误差 (rad/s)
        VofaSetChannel((uint8_t)(v + 1), inst->vel_pid.p_out);           // P 项 (Nm)
        VofaSetChannel((uint8_t)(v + 2), inst->vel_pid.i_out);           // I 项 (Nm)
        VofaSetChannel((uint8_t)(v + 3), inst->vel_pid.d_out);           // D 项 (Nm)
        VofaSetChannel((uint8_t)(v + 4), inst->vel_pid.feedforward_out); // 前馈 (Nm)
        VofaSetChannel((uint8_t)(v + 5), inst->vel_pid.output);          // 总输出 (Nm)
    }

    return setref;
}

#endif /* LIB_AXIS_PID_LITE_USED && LIB_PID_USED */
