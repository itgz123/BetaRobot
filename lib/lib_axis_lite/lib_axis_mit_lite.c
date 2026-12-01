/**
 * @file lib_axis_mit_lite.c
 * @brief 轻量级单轴关节控制驱动模块实现
 * @author TRW
 * @date 2026-06-07
 */

#include "lib_axis_mit_lite.h"
#include "app_cfg.h"

#ifdef LIB_AXIS_MIT_LITE_USED

#include "bsp_dwt.h"
#include "lib_math.h"
#include "drv_vofa.h"
#include <string.h>
#include <float.h>
#include <math.h>

int8_t AxisMitLiteInit(AxisMitLiteInstance *inst, const AxisMitLite_Init_Config_s *cfg)
{
    if (inst == NULL || cfg == NULL)
    {
        return -1;
    }

    memset(inst, 0, sizeof(AxisMitLiteInstance));
    inst->stage = cfg->stage;
    inst->delay_ms = cfg->delay_ms;
    inst->vofa_enable = cfg->vofa_enable; // 该实例是否写 VOFA 调试通道
    /* 起始通道：0 按 1 处理；上限收敛到 244，保证 base+11 不超出 uint8_t 范围。
     * 超出 VOFA_CHANNELS 的部分由 VofaSetChannel 自动丢弃，不会越界写缓冲。 */
    inst->vofa_base_ch = (cfg->vofa_base_ch == 0) ? 1 : cfg->vofa_base_ch;
    if (inst->vofa_base_ch > (uint8_t)(UINT8_MAX - 11))
    {
        inst->vofa_base_ch = (uint8_t)(UINT8_MAX - 11);
    }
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

    // 初始化TUNE基准（延时结束后按当前位置记录）
    inst->tune_base_angle = 0.0f;
    inst->tune_base_flag = 0;

    // 保存误差归一化配置到实例
    inst->error_normalize_range = cfg->error_normalize_range;
    inst->error_normalize_enable = cfg->error_normalize_enable;

    // 初始化MIT控制器
    // error_normalize_range: 环绕轴(WRAP)设 2π，位置误差取最短路径 wrap 到 [-π, π)，边界不跳变
    // error_normalize_enable: 归一化使能，0=不启用，1=启用（range>0 且 enable 同时满足才生效）
    MIT_Init_Config_s mit_cfg = {
        .kp = cfg->kp,
        .kd = cfg->kd,
        .out_max = FLT_MAX,
        .out_min = -FLT_MAX,
        .error_normalize_range = cfg->error_normalize_range,
        .error_normalize_enable = cfg->error_normalize_enable,
    };
    MITInit(&inst->mit, &mit_cfg);

    return 0;
}

/**
 * @brief 计算延时结束后的时间
 * @param inst 实例指针
 * @param now_us 当前时间戳 (us)
 * @return 相对于延时结束后的时间 (s)
 * @note 仅当 init_flag 已置位、延时已通过后调用
 */
static inline float CalcTimeSinceDelay(const AxisMitLiteInstance *inst, uint64_t now_us)
{
    uint64_t delay_us = (uint64_t)inst->delay_ms * 1000ULL;
    return (float)(now_us - inst->init_time_us - delay_us) * 1e-6f;
}

/**
 * @brief 安全获取外部设定值，NAN时返回默认值
 */
static inline float SafeGetRef(const float *ptr, float default_val)
{
    float val = (ptr != NULL) ? *ptr : default_val;
    return isfinite(val) ? val : default_val;
}

/**
 * @brief 计算惯量前馈和摩擦前馈，累加到总前馈
 * @param ref_acc 参考加速度 (rad/s²)，惯量前馈用
 * @param ff_speed 摩擦前馈用的速度 (rad/s)，调用方传**参考速度**，避免实际速度噪声
 *        在零速附近让 Coulomb 项跳变形成负阻尼。
 */
static inline void CalcFeedforward(AxisMitLiteInstance *inst, float ref_acc, float ff_speed)
{
    inst->params.inertia_ff = inst->params.inertia * ref_acc;

    float friction = 0.0f;
    if (ff_speed > 0.0f)
    {
        friction = inst->params.friction_viscous_pos * ff_speed + inst->params.friction_coulomb_pos;
    }
    else if (ff_speed < 0.0f)
    {
        friction = inst->params.friction_viscous_neg * ff_speed - inst->params.friction_coulomb_neg;
    }

    /* 零速附近的 Coulomb 项会在速度符号抖动时来回跳变，形成 ±Tc 的力矩方波；
     * 速度反馈有噪声/基座振动时这等于负阻尼，会激起极限环。死区内线性衰减到 0。 */
    float deadband = inst->params.friction_speed_deadband;
    if (deadband > 0.0f)
    {
        float abs_speed = Lib_Math_Fabs(ff_speed);
        if (abs_speed < deadband)
        {
            friction *= abs_speed / deadband;
        }
    }

    inst->params.friction_ff = friction;
    inst->params.total_ff = inst->params.gravity_ff + inst->params.inertia_ff + inst->params.friction_ff;
    if (!isfinite(inst->params.total_ff))
    {
        inst->params.total_ff = inst->params.gravity_ff;
    }
}

/**
 * @brief 生成多正弦叠加力矩设定值（封闭形式，O(1) 计算）
 * @param params 多正弦参数结构体指针
 * @param t 当前时间 (s)
 * @return 叠加力矩 (Nm)
 * @note τ(t) = A · Σ sin(2π·i·t/T) = A · sin(Nπt/T) · sin((N+1)πt/T) / sin(πt/T)
 *       三角恒等封闭形式，O(1) 计算，num_freqs 不影响执行时间。
 */
static inline float GenerateMultiSineTorque(const MultiSineParam_s *params, float t)
{
    // 保护：duration 非正时无法定义频率，直接返回 0，避免除零
    if (params->duration <= 0.0f)
    {
        return 0.0f;
    }

    float theta = M_2PI * t / params->duration; // ω₀·t = 2π·t/T
    float half = 0.5f * theta;                  // π·t/T
    float sin_half = Lib_Math_Sin(half);

    // sin(πt/T) = 0 时（t = kT），所有 sin(i·θ) = 0，总和为 0
    if (sin_half == 0.0f)
        return 0.0f;

    float N = (float)params->num_freqs;
    float sum = Lib_Math_Sin(N * half) * Lib_Math_Sin((N + 1.0f) * half) / sin_half;

    return params->amplitude * sum;
}

/**
 * @brief 生成多正弦扫频力矩设定值（逐频点单音，同一时间只有一个正弦）
 * @param params 扫频参数结构体指针
 * @param t 当前时间 (s)
 * @return 叠加力矩 (Nm)
 * @note 第 i 个频点：0~duration 秒输出 amplitude·sin(2π·f_i·t_local)（初相 0），
 *       之后 duration~duration+interval 秒输出 0（等待），再切到下一频点；
 *       一轮结束后从第一频点循环。
 */
static inline float GenerateSineSweepTorque(const SineSweepParam_s *params, float t)
{
    // 保护：无频点或单频时长非正时无法定义时序，直接返回 0
    if (params->num_freqs == 0 || params->duration <= 0.0f || !isfinite(t))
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

    float t_cycle = fmodf(t, cycle);
    if (t_cycle < 0.0f)
    {
        t_cycle += cycle;
    }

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

    return params->amplitude * Lib_Math_Sin(M_2PI * freq * t_local);
}

/**
 * @brief 计算匀速摩擦辨识的速度设定值（状态机：换向 + wrap 行程累计）
 * @param inst 实例指针
 * @param angle 反馈位置 (rad，输出侧)
 * @return 速度设定值 (rad/s)，方向为 ±1 乘 speed
 * @note 限位模式按绝对角度阈值换向；wrap 模式按本方向累计行程换向。
 *       反馈位置若为 ±π 环绕值，相邻两拍差超过 π 时自动展开，避免误判行程。
 */
static inline float CalcFrictionCvVelocity(AxisMitLiteInstance *inst, float angle)
{
    const FrictionCvParam_s *params = &inst->friction_cv_params;

    if (!inst->friction_cv_flag)
    {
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

    float speed = params->speed;
    if (speed <= 0.0f)
    {
        return 0.0f;
    }

    if (params->wrap_mode)
    {
        float leg_travel = params->turns * M_2PI; // 单方向目标行程 (rad)
        if (leg_travel > 0.0f)
        {
            inst->friction_cv_travel += d_angle;
            if (inst->friction_cv_dir > 0.0f && inst->friction_cv_travel >= leg_travel)
            {
                inst->friction_cv_dir = -1.0f;
                inst->friction_cv_travel = 0.0f;
            }
            else if (inst->friction_cv_dir < 0.0f && inst->friction_cv_travel <= -leg_travel)
            {
                inst->friction_cv_dir = 1.0f;
                inst->friction_cv_travel = 0.0f;
            }
        }
    }
    else
    {
        // 限位模式：只有上下限有效（min < max）时才换向
        if (params->limit_min < params->limit_max)
        {
            if (inst->friction_cv_dir > 0.0f && angle >= params->limit_max)
            {
                inst->friction_cv_dir = -1.0f;
            }
            else if (inst->friction_cv_dir < 0.0f && angle <= params->limit_min)
            {
                inst->friction_cv_dir = 1.0f;
            }
        }
    }

    return inst->friction_cv_dir * speed;
}

float AxisMitLiteCalculate(AxisMitLiteInstance *inst, const AxisLiteState_s *state, const AxisMitLiteRef_s *ref)
{
    if (inst == NULL || state == NULL || ref == NULL)
    {
        return 0.0f;
    }

    // ======== 公共反馈与重力前馈 ========
    float gear = inst->params.gear_ratio;
    // 保护：减速比为 0 或非有限值时按直驱 (1.0) 处理，避免除零产生 Inf/NaN
    if (!isfinite(gear) || gear == 0.0f)
    {
        gear = 1.0f;
    }

    // 反馈从电机侧转换到输出侧（减速比影响位置/速度/加速度/力矩）
    float angle_motor = state->position;                             // 电机侧 rad
    float speed_motor = state->speed;                                // 电机侧 rad/s
    float angle = isfinite(angle_motor) ? angle_motor / gear : 0.0f; // 输出侧 rad
    float speed = isfinite(speed_motor) ? speed_motor / gear : 0.0f; // 输出侧 rad/s

    inst->params.gravity_ff = inst->params.gravity * Lib_Math_Cos(angle); // Nm

    uint64_t now_us = DWT_GetTimeUs();

    // 初始化 total_ff 为仅重力
    inst->params.inertia_ff = 0.0f;
    inst->params.friction_ff = 0.0f;
    inst->params.total_ff = inst->params.gravity_ff;

    // ======== 延时处理（NORMAL 无延时）========
    float ref_pos = 0.0f;
    float ref_vel = 0.0f;
    float ref_acc = 0.0f;
    float output = 0.0f;
    float setref = 0.0f;

    if (inst->stage != AXIS_LITE_STAGE_NORMAL)
    {
        if (!inst->init_flag)
        {
            inst->init_time_us = now_us;
            inst->init_flag = 1;
        }

        uint64_t elapsed_us = now_us - inst->init_time_us;
        uint64_t delay_us = (uint64_t)inst->delay_ms * 1000ULL;

        if (elapsed_us < delay_us)
        {
            // 延时中：仅重力前馈（gear 已在上方保护为合法值）
            setref = inst->params.gravity_ff / gear;
            goto vofa_output;
        }
    }

    // ======== 阶段控制 ========
    switch (inst->stage)
    {
    case AXIS_LITE_STAGE_FIXED_TORQUE:
        // 仅重力前馈
        output = inst->params.total_ff;
        break;

    case AXIS_LITE_STAGE_IDENTIFY: {
        float t = CalcTimeSinceDelay(inst, now_us); // s
        if (t > inst->chirp_params.duration)
        {
            t = 0.0f;
        }

        // 线性扫频相位: phi(t) = 2*pi * (f0*t + k*t²/2)
        float f0 = inst->chirp_params.start_freq;    // Hz
        float f1 = inst->chirp_params.end_freq;      // Hz
        float T = inst->chirp_params.duration;       // s
        float k = (T > 0.0f) ? (f1 - f0) / T : 0.0f; // Hz/s

        float phase = M_2PI * (f0 * t + 0.5f * k * t * t); // rad

        // 力矩幅值线性递增：A(t) = A_start + (A_end - A_start) * t/T
        // amplitude_end <= 0 时退化为恒幅，兼容旧配置
        float A_start = inst->chirp_params.amplitude_start;
        float A_end = inst->chirp_params.amplitude_end;
        float amp_t = (A_end > 0.0f && T > 0.0f) ? A_start + (A_end - A_start) * t / T : A_start;

        float chirp = amp_t * Lib_Math_Sin(phase); // Nm

        inst->params.friction_ff = chirp;
        inst->params.total_ff = inst->params.gravity_ff + chirp;
        output = inst->params.total_ff;
        break;
    }

    case AXIS_LITE_STAGE_IDENTIFY_OLS: {
        float t = CalcTimeSinceDelay(inst, now_us); // s
        float T = inst->multi_sine_params.duration; // s

        // 循环播放：t 超过时长时重置
        if (T > 0.0f && t > T)
        {
            t = fmodf(t, T);
        }

        // 生成多正弦叠加力矩
        float multi_sine = GenerateMultiSineTorque(&inst->multi_sine_params, t);

        inst->params.friction_ff = multi_sine;
        inst->params.total_ff = inst->params.gravity_ff + multi_sine;
        output = inst->params.total_ff;
        break;
    }

    case AXIS_LITE_STAGE_IDENTIFY_SINE_SWEEP: {
        float t = CalcTimeSinceDelay(inst, now_us); // s

        // 逐频点单音扫频：同一时间只有一个正弦，频点间等待段输出 0
        float sweep = GenerateSineSweepTorque(&inst->sine_sweep_params, t);

        inst->params.friction_ff = sweep;
        inst->params.total_ff = inst->params.gravity_ff + sweep;
        output = inst->params.total_ff;
        break;
    }

    case AXIS_LITE_STAGE_IDENTIFY_FRICTION_CV: {
        // 速度闭环：只跟踪恒速设定，位置环不参与（pos_set = pos_measure）
        ref_vel = CalcFrictionCvVelocity(inst, angle); // rad/s
        ref_pos = angle;
        ref_acc = 0.0f;

        // 前馈只有重力（摩擦/惯量尚未辨识，不参与前馈）
        output = MITCalculate(&inst->mit, ref_vel, speed, ref_pos, angle, inst->params.total_ff);
        if (!isfinite(output))
        {
            output = inst->params.gravity_ff;
        }
        break;
    }

    case AXIS_LITE_STAGE_TUNE: {
        float t = CalcTimeSinceDelay(inst, now_us); // s

        // 首次进入 TUNE（延时结束后）记录当前角度作为正弦参考中心
        // 环绕轴角度归一化到 ±π，以当前位置为基准可避免起始误差过大导致 kp 饱和
        if (!inst->tune_base_flag)
        {
            inst->tune_base_angle = angle;
            inst->tune_base_flag = 1;
        }

        float A = inst->sine_params.amplitude;    // rad
        float w = M_2PI * inst->sine_params.freq; // rad/s
        float base = inst->tune_base_angle;

        ref_pos = base + A * Lib_Math_Sin(w * t);   // rad
        ref_vel = A * w * Lib_Math_Cos(w * t);      // rad/s
        ref_acc = -A * w * w * Lib_Math_Sin(w * t); // rad/s²

        CalcFeedforward(inst, ref_acc, ref_vel);

        output = MITCalculate(&inst->mit, ref_vel, speed, ref_pos, angle, inst->params.total_ff);
        if (!isfinite(output))
        {
            output = inst->params.gravity_ff;
        }
        break;
    }

    case AXIS_LITE_STAGE_NORMAL: {
        ref_pos = SafeGetRef(&ref->position, angle);    // rad
        ref_vel = SafeGetRef(&ref->speed, 0.0f);        // rad/s
        ref_acc = SafeGetRef(&ref->acceleration, 0.0f); // rad/s²

        CalcFeedforward(inst, ref_acc, ref_vel);

        output = MITCalculate(&inst->mit, ref_vel, speed, ref_pos, angle, inst->params.total_ff);
        if (!isfinite(output))
        {
            output = inst->params.gravity_ff;
        }
        break;
    }

    default:
        output = MITCalculate(&inst->mit, 0.0f, speed, angle, angle, inst->params.gravity_ff);
        break;
    }

    setref = output / gear; // gear 已在上方保护为合法值

vofa_output:
    if (inst->vofa_enable)
    {
        /* 起始通道 B = vofa_base_ch，多轴实例各自偏移，一帧即可发多轴数据 */
        uint8_t b = inst->vofa_base_ch;
        /* B+0 ~ B+2: 测量值 */
        VofaSetChannel((uint8_t)(b + 0), angle);                // 反馈位置 (rad)
        VofaSetChannel((uint8_t)(b + 1), speed);                // 反馈速度 (rad/s)
        VofaSetChannel((uint8_t)(b + 2), state->torque * gear); // 轴侧实际力矩 (Nm)
        /* B+3 ~ B+5: 设定值 */
        VofaSetChannel((uint8_t)(b + 3), ref_pos); // 位置设定值 (rad)
        VofaSetChannel((uint8_t)(b + 4), ref_vel); // 速度设定值 (rad/s)
        VofaSetChannel((uint8_t)(b + 5), ref_acc); // 加速度设定值 (rad/s^2)
        /* B+6 ~ B+8: 前馈分量 */
        VofaSetChannel((uint8_t)(b + 6), inst->params.gravity_ff);  // 重力前馈 (Nm)
        VofaSetChannel((uint8_t)(b + 7), inst->params.inertia_ff);  // 惯量前馈 (Nm)
        VofaSetChannel((uint8_t)(b + 8), inst->params.friction_ff); // 摩擦前馈 / chirp (Nm)
        /* B+9 ~ B+10: MIT 输出 */
        VofaSetChannel((uint8_t)(b + 9), inst->mit.pos_output);    // MIT 位置环输出 (Nm)
        VofaSetChannel((uint8_t)(b + 10), inst->mit.speed_output); // MIT 速度环输出 (Nm)
        /* B+11: setref值，最终发送给电机的电流/力矩值 */
        VofaSetChannel((uint8_t)(b + 11), setref);
    }

    return setref;
}

#endif /* LIB_AXIS_MIT_LITE_USED */
