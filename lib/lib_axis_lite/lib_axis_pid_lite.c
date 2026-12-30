/**
 * @file lib_axis_pid_lite.c
 * @brief 单轴控制：PID、LQR 和 LQI 共用激励、动力学前馈、陷波及最终限幅。
 * @author TRW
 * @date 2026-11-06
 */

#include "lib_axis_pid_lite.h"

#if defined(LIB_AXIS_PID_LITE_USED) && defined(LIB_PID_USED)

#include "bsp_dwt.h"
#include "lib_math.h"
#include "drv_vofa.h"
#ifdef LIB_TRAJ_USED
#include "lib_traj_jerk.h"
#endif
#include <string.h>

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

/** @brief 普通往返与组合基准共用 JERK 规划、坐标变换及前馈预览。 */
static bool UsesJerk(AxisLiteExcitation_e source)
{
    return source == AXIS_LITE_EXC_JERK || source == AXIS_LITE_EXC_BENCHMARK;
}

/** @brief 正弦持续与间隔分别取整，组合周期和实际采样共用相同的整微秒时基。 */
static uint64_t SweepSlotUs(const SineSweepParam_s *sweep)
{
    const uint64_t duration = (uint64_t)(sweep->duration * 1e6 + 0.5);
    return duration + (sweep->interval > 0.0f ? (uint64_t)(sweep->interval * 1e6 + 0.5) : 0u);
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

/** @brief 在整程和正弦参数校验成功后，预规划等距台阶和两段激励之间的转场。 */
static bool InitBenchmark(AxisPidLiteInstance *inst)
{
    const AxisLiteBenchmarkParam_s *params = &inst->benchmark_params;
    const AxisLiteJerkParam_s *motion = &inst->jerk_params;
    const AxisLiteJerkLevel_s *limits = &motion->levels[motion->num_levels - 1u];
    const SineSweepParam_s *sweep = &inst->sine_sweep_params;
    AxisLiteBenchmarkPlan_s *plan = &inst->benchmark_plan;
    if (!params->step_count || !Lib_Math_IsFinite(params->step_hold_s) || params->step_hold_s <= 0.0f ||
        !Lib_Math_IsFinite(params->sine_start) || params->sine_start < motion->position_min || params->sine_start > motion->position_max)
        return false;
    for (unsigned i = 0; i < sweep->num_freqs; ++i)
    {
        const float amplitude = sweep->amplitude_start + (float)i * sweep->amplitude_step;
        const float end = params->sine_start + 2.0f * amplitude;
        if (amplitude == 0.0f || end < motion->position_min || end > motion->position_max)
            return false;
    }
    const float step = (motion->position_max - motion->position_min) / params->step_count;
    if (!PlanJerkLeg(&plan->step, limits, 0.0f, step) || !PlanJerkLeg(&plan->transfer, limits, 0.0f, motion->position_max - params->sine_start))
        return false;
    plan->step_us = (uint64_t)((plan->step.total + params->step_hold_s) * 1e6f + 0.5f);
    plan->transfer_us = (uint64_t)((plan->transfer.total + motion->hold_s) * 1e6f + 0.5f);
    plan->sweep_us = SweepSlotUs(sweep) * sweep->num_freqs;
    plan->period_us = inst->jerk_period_us + 2u * params->step_count * plan->step_us + 2u * plan->transfer_us + plan->sweep_us;
    return plan->step_us > 0 && plan->period_us > inst->jerk_period_us;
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

/** @brief 初始化时检查表节点的顺序、力矩幅值和有限性，未配置时沿用常量模型。 */
static bool ValidLoadTable(const AxisLiteLoadTable_s *table)
{
    if (table->count == 0u)
        return true;
    if (table->points == NULL || table->count < 2u)
        return false;
    for (unsigned index = 0; index < table->count; ++index)
    {
        const AxisLiteLoadPoint_s *point = &table->points[index];
        if (!Lib_Math_IsFinite(point->encoder) || !Lib_Math_IsFinite(point->bias) || !Lib_Math_IsFinite(point->coulomb) || point->coulomb < 0.0f)
            return false;
        if (index > 0u && point->encoder <= table->points[index - 1u].encoder)
            return false;
    }
    return true;
}

/** @brief 保存三项独立配置，仅初始化所选激励和闭环需要的轨迹或状态反馈增益。 */
int8_t AxisPidLiteInit(AxisPidLiteInstance *inst, const AxisPidLite_Init_Config_s *cfg)
{
    if (inst == NULL || cfg == NULL || cfg->loop > AXIS_PID_LITE_LQI || cfg->excitation > AXIS_LITE_EXC_BENCHMARK || (cfg->ff_mask & ~AXIS_LITE_FF_ALL))
    {
        return -1;
    }

    memset(inst, 0, sizeof(AxisPidLiteInstance));
    if (!Lib_Math_IsFinite(cfg->params.gravity_offset) || !Lib_Math_IsFinite(cfg->params.feedforward_delay_s) ||
        cfg->params.feedforward_delay_s < 0.0f || !ValidLoadTable(&cfg->params.load_table) || !InitNotch(&inst->notch, &cfg->notch))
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
    if (UsesJerk(cfg->excitation))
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
    inst->vofa_enable = cfg->vofa_enable;
    inst->vofa_base_ch = (cfg->vofa_base_ch == 0) ? 1 : cfg->vofa_base_ch;
    inst->params = cfg->params;

    // 初始化扫频参数
    inst->chirp_params = cfg->chirp_params;

    // 初始化正弦参数
    inst->sine_params = cfg->sine_params;
    inst->multi_sine_params = cfg->multi_sine_params;
    inst->sine_sweep_params = cfg->sine_sweep_params;
    if (cfg->excitation == AXIS_LITE_EXC_POSITION_SINE_SWEEP || cfg->excitation == AXIS_LITE_EXC_BENCHMARK)
    {
        const SineSweepParam_s *sweep = &cfg->sine_sweep_params;
        if (sweep->num_freqs == 0 || !Lib_Math_IsFinite(sweep->duration) || sweep->duration < 1e-6f ||
            !Lib_Math_IsFinite(sweep->interval) || sweep->interval < 0.0f)
            return -1;
        for (uint8_t index = 0; index < sweep->num_freqs; ++index)
        {
            const float frequency = sweep->start_freq + index * sweep->freq_step;
            if (!Lib_Math_IsFinite(frequency) || frequency <= 0.0f || !Lib_Math_IsFinite(sweep->amplitude_start + index * sweep->amplitude_step))
                return -1;
            // 位置给定必须回到 p0 且速度为零才能换档。力矩注入不要求整数周期。
            const float cycles = frequency * sweep->duration;
            if (cycles < 1.0f || cycles >= (float)UINT32_MAX || Lib_Math_Fabs(cycles - (float)(uint32_t)(cycles + 0.5f)) > 1e-4f)
                return -1;
        }
    }

#ifdef LIB_TRAJ_USED
    if (cfg->excitation == AXIS_LITE_EXC_BENCHMARK)
    {
        inst->benchmark_params = cfg->benchmark_params;
        if (!InitBenchmark(inst))
            return -1;
    }
#endif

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

/** @brief 在非等距节点中二分定位，同一插值权重用于偏置和库仑幅值，表外不外推。 */
static AxisLiteLoadPoint_s LookupLoad(const AxisLiteLoadTable_s *table, float encoder)
{
    const AxisLiteLoadPoint_s *points = table->points;
    unsigned low = 0u;
    unsigned high = table->count - 1u;
    if (encoder <= points[low].encoder)
        return points[low];
    if (encoder >= points[high].encoder)
        return points[high];
    while (high - low > 1u)
    {
        const unsigned middle = (low + high) / 2u;
        if (encoder < points[middle].encoder)
            high = middle;
        else
            low = middle;
    }
    const float fraction = (encoder - points[low].encoder) / (points[high].encoder - points[low].encoder);
    return (AxisLiteLoadPoint_s){.encoder = encoder,
                                 .bias = points[low].bias + fraction * (points[high].bias - points[low].bias),
                                 .coulomb = points[low].coulomb + fraction * (points[high].coulomb - points[low].coulomb)};
}

/** @brief 用当前机械角查负载、参考速度决定摩擦方向。零速只保留偏置；无表或机械角无效时用原模型。 */
static float CalcFriction(const AxisLiteParams_s *params, float speed, float encoder)
{
    float bias = 0.0f;
    float coulomb = speed > 0.0f ? params->friction_coulomb_pos : params->friction_coulomb_neg;
    if (params->load_table.count != 0u && Lib_Math_IsFinite(encoder))
    {
        const AxisLiteLoadPoint_s load = LookupLoad(&params->load_table, encoder);
        bias = load.bias;
        coulomb = load.coulomb;
    }
    if (speed == 0.0f)
        return bias;
    const float viscous = speed > 0.0f ? params->friction_viscous_pos : params->friction_viscous_neg;
    const float width = params->friction_speed_deadband;
    const float direction = width > 0.0f ? Lib_Math_Tanh(speed / width) : Lib_Math_CopySign(1.0f, speed);
    return bias + coulomb * direction + viscous * speed;
}

/**
 * @brief 计算惯量前馈和摩擦前馈，累加到总前馈
 * @param ref_acc 参考加速度 (rad/s²)，惯量前馈用
 * @param ff_speed 摩擦前馈用的速度 (rad/s)，调用方传**参考速度**：
 *        用实际速度时，静止/过零处速度噪声会让 Coulomb 项在 ±Tc 之间跳变，
 *        相当于负阻尼，容易激起 5~20 Hz 极限环（见记 2026-11-23 qqq.csv）。
 */
static inline void CalcFeedforward(AxisPidLiteInstance *inst, float ref_acc, float ff_speed, float encoder)
{
    inst->params.inertia_ff = (inst->ff_mask & AXIS_LITE_FF_INERTIA) ? inst->params.inertia * ref_acc : 0.0f;
    inst->params.friction_ff = (inst->ff_mask & AXIS_LITE_FF_FRICTION) ? CalcFriction(&inst->params, ff_speed, encoder) : 0.0f;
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

/** @brief 位置与力矩共用同一档位时序。返回档内时间、频率和振幅，间隔内返回 false。 */
static bool SweepSample(const SineSweepParam_s *params, uint64_t elapsed_us, float *time_s, float *frequency, float *amplitude)
{
    if (params->num_freqs == 0 || !(params->duration >= 1e-6f))
        return false;
    const uint64_t duration_us = (uint64_t)(params->duration * 1e6 + 0.5);
    const uint64_t slot_us = SweepSlotUs(params);
    const uint64_t local_us = elapsed_us % slot_us;
    if (local_us >= duration_us)
        return false;
    const uint8_t index = (uint8_t)((elapsed_us / slot_us) % params->num_freqs);
    *time_s = (float)local_us * 1e-6f;
    *frequency = params->start_freq + index * params->freq_step;
    *amplitude = params->amplitude_start + index * params->amplitude_step;
    return *frequency > 0.0f;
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

/** @brief 按本轮局部时间扫频，记录相位导数对应的瞬时频率；间隔段保持频率初值 0。 */
static float GenerateChirpTorque(const ChirpParam_s *params, float time_s, float *frequency)
{
    if (time_s >= params->duration)
        return 0.0f;
    const float progress = time_s / params->duration;
    *frequency = params->start_freq + progress * (params->end_freq - params->start_freq);
    const float phase = M_2PI * time_s * (params->start_freq + 0.5f * progress * (params->end_freq - params->start_freq));
    float amplitude = params->amplitude_start;
    if (params->amplitude_end > 0.0f)
        amplitude += progress * (params->amplitude_end - amplitude);
    return amplitude * Lib_Math_Sin(phase);
}

/** @brief 单频和逐档位置正弦共用同一静止端点与解析导数。预览可跨档，不改变本拍频率标记。 */
static AxisLiteRef_s SineReference(const AxisPidLiteInstance *inst, uint64_t elapsed_us, float *marker)
{
    float time_s = (float)elapsed_us * 1e-6f;
    float frequency = inst->sine_params.freq;
    float amplitude = inst->sine_params.amplitude;
    const bool benchmark = inst->excitation == AXIS_LITE_EXC_BENCHMARK;
    const float start = benchmark ? inst->benchmark_params.sine_start : inst->base_angle;
    if ((inst->excitation == AXIS_LITE_EXC_POSITION_SINE_SWEEP || benchmark) &&
        !SweepSample(&inst->sine_sweep_params, elapsed_us, &time_s, &frequency, &amplitude))
        return (AxisLiteRef_s){.position = start};
    if (marker != NULL)
        *marker = benchmark ? 100.0f + frequency : frequency;
    const float omega = M_2PI * frequency;
    float sine, cosine;
    Lib_Math_SinCos(omega * time_s, &sine, &cosine);
    return (AxisLiteRef_s){.position = start + amplitude * (1.0f - cosine),
                           .speed = amplitude * omega * sine,
                           .acceleration = amplitude * omega * omega * cosine,
                           .jerk = -amplitude * omega * omega * omega * sine};
}

#ifdef LIB_TRAJ_USED
/** @brief 平移或镜像从零开始的预规划位移。到达后固定在精确目标位置，速度、加速度、jerk 均为零。 */
static AxisLiteRef_s BenchmarkLeg(const LibTraj_Traj_s *plan, uint64_t local_us, float from, float to)
{
    const float local = (float)local_us * 1e-6f;
    if (local >= plan->total)
        return (AxisLiteRef_s){.position = to};
    LibTraj_Output_s sample;
    LibTrajEval(plan, local, &sample);
    const float sign = to > from ? 1.0f : -1.0f;
    return (AxisLiteRef_s){.position = from + sign * sample.position,
                           .speed = sign * sample.velocity,
                           .acceleration = sign * sample.acceleration,
                           .jerk = sign * sample.jerk};
}

/** @brief 整程扫描结束后，从上端逐级下行、逐级上行，转到正弦起点扫频，再回到上端。 */
static AxisLiteRef_s BenchmarkReference(const AxisPidLiteInstance *inst, uint64_t elapsed_us, float *marker)
{
    const AxisLiteBenchmarkPlan_s *plan = &inst->benchmark_plan;
    const AxisLiteBenchmarkParam_s *params = &inst->benchmark_params;
    const float high = inst->jerk_params.position_max;
    const float low = inst->jerk_params.position_min;
    const unsigned count = params->step_count;
    const uint64_t stairs_us = 2u * count * plan->step_us;
    if (elapsed_us < stairs_us)
    {
        const unsigned index = (unsigned)(elapsed_us / plan->step_us);
        const unsigned step = index < count ? count - index : index - count;
        const unsigned next = index < count ? step - 1u : step + 1u;
        const float height = (high - low) / (float)count;
        // 按绝对级号取端点，避免逐级累加产生漂移；停留期间也保留当前台阶编号。
        const float from = step == count ? high : low + (float)step * height;
        const float to = next == count ? high : low + (float)next * height;
        if (marker != NULL)
            *marker = -(float)(index + 1u);
        return BenchmarkLeg(&plan->step, elapsed_us % plan->step_us, from, to);
    }
    elapsed_us -= stairs_us;
    if (elapsed_us < plan->transfer_us)
        return BenchmarkLeg(&plan->transfer, elapsed_us, high, params->sine_start);
    elapsed_us -= plan->transfer_us;
    if (elapsed_us < plan->sweep_us)
        return SineReference(inst, elapsed_us, marker);
    return BenchmarkLeg(&plan->transfer, elapsed_us - plan->sweep_us, params->sine_start, high);
}

/** @brief 按绝对时间查进场段或循环档位。仅实际采样记录档号，预览不改变当前档位。 */
static AxisLiteRef_s JerkReference(const AxisPidLiteInstance *inst, uint64_t elapsed_us, uint8_t *level_index, float *level)
{
    const AxisLiteJerkParam_s *motion = &inst->jerk_params;
    const uint64_t entry_us = (uint64_t)((inst->jerk_entry.total + motion->hold_s) * 1e6f + 0.5f);
    const LibTraj_Traj_s *plan = &inst->jerk_entry;
    uint8_t index = 0;
    bool returning = false;
    if (elapsed_us >= entry_us)
    {
        const uint64_t period = inst->excitation == AXIS_LITE_EXC_BENCHMARK ? inst->benchmark_plan.period_us : inst->jerk_period_us;
        elapsed_us = (elapsed_us - entry_us) % period;
        if (elapsed_us >= inst->jerk_period_us)
            return BenchmarkReference(inst, elapsed_us - inst->jerk_period_us, level);
        while (index + 1u < motion->num_levels)
        {
            const uint64_t duration_us = 2u * inst->jerk_leg_us[index] * motion->levels[index].cycles;
            if (elapsed_us < duration_us)
                break;
            elapsed_us -= duration_us;
            ++index;
        }
        plan = &inst->jerk_plan[index];
        if (level != NULL)
            *level = (float)(index + 1u);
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

/** @brief 生成参考和附加力矩。marker 记录本拍档号或频率，非分档、非正弦激励保持 0。 */
static AxisLiteRef_s GenerateReference(AxisPidLiteInstance *inst, const AxisLiteRef_s *external, float angle, uint64_t elapsed_us, float dt, float *marker)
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
        inst->injection_torque = GenerateChirpTorque(&inst->chirp_params, CycleTime(elapsed_us, inst->chirp_params.duration + inst->chirp_params.interval), marker);
        break;
    case AXIS_LITE_EXC_TORQUE_MULTISINE:
        if (inst->multi_sine_params.duration > 0.0f && inst->multi_sine_params.num_freqs != 0)
            *marker = 1.0f / inst->multi_sine_params.duration;
        inst->injection_torque = GenerateMultiSineTorque(&inst->multi_sine_params, CycleTime(elapsed_us, inst->multi_sine_params.duration));
        break;
    case AXIS_LITE_EXC_TORQUE_SINE_SWEEP:
    {
        float time_s, amplitude, frequency;
        if (SweepSample(&inst->sine_sweep_params, elapsed_us, &time_s, &frequency, &amplitude))
        {
            *marker = frequency;
            inst->injection_torque = amplitude * Lib_Math_Sin(M_2PI * frequency * time_s);
        }
        break;
    }
    case AXIS_LITE_EXC_CV:
        target.speed = CalcFrictionCvVelocity(inst, angle);
        *marker = (float)(inst->cv_speed_index + 1u);
        inst->cv_position += target.speed * dt;
        target.position = inst->cv_position;
        break;
    case AXIS_LITE_EXC_SINE:
    case AXIS_LITE_EXC_POSITION_SINE_SWEEP:
        return SineReference(inst, elapsed_us, marker);
    case AXIS_LITE_EXC_JERK:
    case AXIS_LITE_EXC_BENCHMARK:
#ifdef LIB_TRAJ_USED
        return JerkReference(inst, elapsed_us, &inst->jerk_level_index, marker);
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
    if (inst->excitation == AXIS_LITE_EXC_SINE || inst->excitation == AXIS_LITE_EXC_POSITION_SINE_SWEEP)
        return SineReference(inst, elapsed_us + (uint64_t)(preview * 1e6f + 0.5f), NULL);
#ifdef LIB_TRAJ_USED
    if (UsesJerk(inst->excitation))
        return JerkReference(inst, elapsed_us + (uint64_t)(preview * 1e6f + 0.5f), NULL, NULL);
#endif
    const float delta_acc = target.jerk * preview;
    target.speed += (target.acceleration + 0.5f * delta_acc) * preview;
    target.acceleration += delta_acc;
    return target;
}

/** @brief 每拍覆盖整个辨识块。target 为空表示失能，仅保留本拍反馈，不读取上次运行的控制量。 */
static void RecordAxisVofa(const AxisPidLiteInstance *inst, const AxisLiteState_s *state, const AxisLiteRef_s *target, float feedback,
                           float setref, float marker, uint64_t motion_us)
{
    if (!inst->vofa_enable)
        return;
    const float gear = AxisGearRatio(inst);
    const float values[] = {
        state->position / gear, state->speed / gear, state->torque * gear,
        target ? target->position : 0.0f, target ? target->speed : 0.0f, target ? target->acceleration : 0.0f, target ? target->jerk : 0.0f,
        target ? inst->params.gravity_ff : 0.0f, target ? inst->params.inertia_ff : 0.0f, target ? inst->params.friction_ff : 0.0f,
        feedback, target ? inst->injection_torque : 0.0f, setref, marker, (float)motion_us * 1e-6f,
    };
    static_assert(sizeof(values) / sizeof(values[0]) == AXIS_LITE_VOFA_CHANNELS);
    for (unsigned index = 0; index < AXIS_LITE_VOFA_CHANNELS; ++index)
    {
        const unsigned channel = inst->vofa_base_ch + index;
        if (channel > VOFA_CHANNELS || channel > UINT8_MAX)
            break;
        // JustFloat 用 +Inf 作帧尾，异常值仅在录波副本中替换，不影响控制。
        VofaSetChannel((uint8_t)channel, Lib_Math_IsFinite(values[index]) ? values[index] : -999999.0f);
    }
}

/** @brief 不执行激励、闭环或滤波，失能期间仍可记录手动转动的反馈。 */
void AxisPidLiteVofaDisabled(const AxisPidLiteInstance *inst, const AxisLiteState_s *state)
{
    if (inst != NULL && state != NULL)
        RecordAxisVofa(inst, state, NULL, 0.0f, 0.0f, 0.0f, 0);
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
        (inst->ff_mask & AXIS_LITE_FF_GRAVITY) ? inst->params.gravity * Lib_Math_Cos(angle - inst->params.gravity_offset) : 0.0f;
    inst->injection_torque = 0.0f;
    const uint64_t now_us = DWT_GetTimeUs();
    if (!inst->init_flag)
    {
        inst->init_time_us = now_us;
        inst->init_flag = 1;
    }
    const uint64_t delay_us = inst->excitation == AXIS_LITE_EXC_EXTERNAL ? 0 : (uint64_t)inst->delay_ms * 1000ULL;
    const uint64_t elapsed_us = now_us - inst->init_time_us;
    // 仅有绝对端点的往返激励可选机械坐标。Yaw 累计圈数模式仍使用原位置反馈。
    const bool encoder_endpoints = (UsesJerk(inst->excitation) && inst->jerk_params.encoder_endpoints) ||
                                   (inst->excitation == AXIS_LITE_EXC_CV && !inst->friction_cv_params.wrap_mode && inst->friction_cv_params.encoder_endpoints);
    const float motion_angle = encoder_endpoints ? state->encoder : angle;
    AxisLiteRef_s target = {.position = angle};
    float output = inst->params.gravity_ff;
    float feedback = 0.0f;
    float marker = 0.0f;
    uint64_t motion_us = 0;
    // 编码器端点没有有效机械角时无法换算参考，本拍沿用等待期的重力输出。
    if (elapsed_us < delay_us || (encoder_endpoints && !Lib_Math_IsFinite(motion_angle)))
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
            inst->cv_position = motion_angle;
            inst->position_start_us = now_us;
#ifdef LIB_TRAJ_USED
            if (UsesJerk(inst->excitation) && !PlanJerkLeg(&inst->jerk_entry, &inst->jerk_params.levels[0], motion_angle, inst->jerk_params.position_max))
            {
                inst->params.inertia_ff = 0.0f;
                inst->params.friction_ff = 0.0f;
                inst->params.total_ff = output;
                RecordAxisVofa(inst, state, &target, 0.0f, output / gear, 0.0f, 0);
                return output / gear;
            }
#endif
        }
        const float dt = CalcDt(inst, now_us);
        const bool position_sine = inst->excitation == AXIS_LITE_EXC_SINE || inst->excitation == AXIS_LITE_EXC_POSITION_SINE_SWEEP;
        motion_us = (position_sine || encoder_endpoints || inst->excitation == AXIS_LITE_EXC_BENCHMARK) ? now_us - inst->position_start_us : elapsed_us - delay_us;
        target = GenerateReference(inst, ref, motion_angle, motion_us, dt, &marker);
        // 固定基座采集：只平移位置参考，保留轨迹的 v/a/j。闭环和 CH4 仍用世界角，位置误差等于 q_ref − q。
        if (encoder_endpoints)
            target.position = angle + (target.position - motion_angle);
        const AxisLiteRef_s predicted = PreviewReference(inst, target, motion_us);
        CalcFeedforward(inst, predicted.acceleration, predicted.speed, state->encoder);
        const float controller = CalcClosedLoop(inst, angle, speed, target.position, target.speed, dt);
        feedback = controller - inst->params.total_ff;
        output = controller + inst->injection_torque;
    }

    const float setref = FilterTorque(&inst->notch, output) / gear;
    RecordAxisVofa(inst, state, &target, feedback, setref, marker, motion_us);
    return setref;
}

#endif /* LIB_AXIS_PID_LITE_USED && LIB_PID_USED */
