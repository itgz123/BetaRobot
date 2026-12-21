/**
 * @file lib_axis_lite_def.h
 * @brief axis lite 层公共类型（关节控制的输入/输出/参数）
 * @author TRW
 * @date 2026-06-07
 *
 * @note 重力使用实际位置，惯量和双向摩擦使用参考加速度、参考速度。
 *
 * @note axis lite 模块统一约定：只做控制律计算，不持有电机、不直接收发 CAN。
 *       反馈由 app 层读好后填进 AxisLiteState_s 传入，输出 setref 由 app 层交给 DrvXxxSetRef 下发。
 */
#ifndef LIB_AXIS_LITE_DEF_H
#define LIB_AXIS_LITE_DEF_H

#include <stdint.h>

/*============================================
 *              输入：关节反馈（电机侧）
 *============================================*/
/**
 * @brief  关节反馈量
 * @note   app 层从电机读出后填入本结构传入，lite 层不依赖 motor 类型。
 *         数值为**电机侧**（减速比之前），与 AxisLiteParams_s.gear_ratio 匹配；
 *         若 app 直接给输出侧数据，请把 gear_ratio 置 1。
 */
typedef struct
{
    float position; // 位置 (rad)，多圈累加值
    float speed;    // 速度 (rad/s)
    float torque;   // 力矩 (Nm)，仅用于 VOFA 观测，不参与控制律
} AxisLiteState_s;

/*============================================
 *              控制阶段枚举
 *============================================*/
typedef enum : uint8_t
{
    AXIS_LITE_STAGE_FIXED_TORQUE = 0,     // step1: 给定重力矩（计算重力矩，确定控制和反馈方向）
    AXIS_LITE_STAGE_IDENTIFY,             // step2: 给定重力矩+变频正弦力矩（频域法辨识惯量、双向摩擦）
    AXIS_LITE_STAGE_IDENTIFY_OLS,         // step3: 给定重力矩+多正弦力矩（时域正交可分离最小二乘法辨识惯量、双向摩擦）
    AXIS_LITE_STAGE_IDENTIFY_SINE_SWEEP,  // step4: 给定重力矩+多正弦扫频（同一时间只有一个正弦，
                                          //        如 5s@1Hz → 等待 1s → 5s@2Hz……逐频点激励，
                                          //        与 IDENTIFY_OLS 的同时多频不同，便于逐频点看稳态/频响）
    AXIS_LITE_STAGE_IDENTIFY_FRICTION_CV, // step5: 给定重力矩+恒速闭环（匀速辨识摩擦，取稳态段拟合库仑+粘性摩擦；
                                          //        限位模式在上下限之间往返扫，wrap 模式正向扫多圈再反向扫多圈）
    // step6的闭环设定值给正弦加速度和微分速度和位置；step7的闭环设定值给实际设定值。
    AXIS_LITE_STAGE_TUNE,   // step6: 给定重力矩+惯量力矩+摩擦力矩+闭环力矩（调闭环参数）
    AXIS_LITE_STAGE_NORMAL, // step7: 给定重力矩+惯量力矩+摩擦力矩+闭环力矩（正常控制）
} AxisLiteStage_e;

/*============================================
 *              轴参数结构体
 *============================================*/
/** @brief 输出侧动力学参数及本拍各项前馈力矩。 */
typedef struct
{
    float gear_ratio;              // 减速比 (电机转速 / 输出转速)
    float gravity;                 // 重力矩幅值 (Nm)
    float inertia;                 // 转动惯量 (kg·m²)
    float friction_coulomb_pos;    // 正向库仑摩擦 (Nm)
    float friction_coulomb_neg;    // 负向库仑摩擦 (Nm)
    float friction_viscous_pos;    // 正向粘性摩擦系数 (Nm·s/rad)
    float friction_viscous_neg;    // 负向粘性摩擦系数 (Nm·s/rad)
    float friction_speed_deadband; // tanh 速度尺度 (rad/s)，0 取极限 sign(v)，不平滑
    float gravity_offset;          // 重力相位 (rad)，重力矩 = gravity × cos(实测角 − gravity_offset) + torque_bias
    float torque_bias;             // 重力模型常量偏置 (Nm)
    float feedforward_delay_s;     // 执行器延迟 (s)，只提前惯量和摩擦前馈，0 不提前
    // 调试参数
    float gravity_ff;  // 重力前馈
    float inertia_ff;  // 惯量前馈
    float friction_ff; // 摩擦前馈
    float total_ff;    // 总前馈
} AxisLiteParams_s;

/*============================================
 *              扫频参数结构体
 *============================================*/
typedef struct
{
    float start_freq;      // 起始频率 (Hz)
    float end_freq;        // 结束频率 (Hz)
    float amplitude_start; // 起始力矩振幅 (Nm)
    float amplitude_end;   // 终止力矩振幅 (Nm)
    float duration;        // 扫频时长 (s)
} ChirpParam_s;

/*============================================
 *              正弦参数结构体
 *============================================*/
typedef struct
{
    float freq;      // 频率 (Hz)
    float amplitude; // 位置振幅 (rad)
} SineParam_s;

/*============================================
 *              多正弦叠加参数结构体
 *
 * 用于时域正交可分离最小二乘法辨识惯量、双向摩擦。
 * 频率自动设为 f_i = i / duration (i=1..num_freqs)，
 * 正交周期 = duration，满足 ∫₀ᵀ sin(2πfᵢt)·sin(2πfⱼt)dt = 0 (i≠j)。
 * 各频率等幅 excitation，计算复杂度 O(1)（三角恒等封闭形式），
 * num_freqs 增加不额外消耗算力。
 *============================================*/

typedef struct
{
    float amplitude;   // 统一振幅 (Nm)，所有频率等幅
    float duration;    // 正交周期 (s)，频率为 i / duration (i=1..num_freqs)
    uint8_t num_freqs; // 正弦波数量
} MultiSineParam_s;

/*============================================
 *              多正弦扫频参数结构体
 *
 * 用于 AXIS_LITE_STAGE_IDENTIFY_SINE_SWEEP：逐频点单音激励，
 * **同一时间只有一个正弦**（与 MultiSineParam_s 的同时多频叠加不同），
 * 便于逐频点观察稳态响应、逐点计算频响。
 *
 * 时序：第 i 个频点先输出 duration 秒正弦（初相 0，频率 f_i），
 *       再等待 interval 秒让系统稳定，然后切到下一频点；一轮结束后循环。
 *       f_i = start_freq + i * freq_step (i = 0 .. num_freqs-1)
 * 例如 start_freq=1, freq_step=1, num_freqs=3, duration=5, interval=1：
 *       5s@1Hz → 等 1s → 5s@2Hz → 等 1s → 5s@3Hz → 循环。
 *============================================*/
typedef struct
{
    float start_freq;  // 起始频率 (Hz)
    float freq_step;   // 频率步进 (Hz)
    float amplitude;   // 力矩振幅 (Nm)，各频点等幅
    float duration;    // 每个频点的正弦时长 (s)
    float interval;    // 频点间等待时间 (s)，用于观察稳态/衰减
    uint8_t num_freqs; // 频点数量
} SineSweepParam_s;

/*============================================
 *              匀速摩擦辨识参数结构体
 *
 * 用于 AXIS_LITE_STAGE_IDENTIFY_FRICTION_CV：速度环跟踪 ±speed，
 * 稳态段（加速度≈0）的力矩减去重力后即为摩擦，用于拟合库仑+粘性摩擦。
 * - 限位模式 (wrap_mode=0)：在下限 limit_min 与上限 limit_max 之间往返，
 *   到达换向阈值后反向；阈值应留好速度环的减速余量（略小于机械限位）。
 * - wrap 模式 (wrap_mode=1)：正向连续转 turns 圈后反向，再反向连续转 turns 圈，
 *   循环往复；适用于可多圈旋转的关节。
 * 到达换向点后立即反向，速度环会经历一次暂态，辨识时只取稳态段。
 *============================================*/
typedef struct
{
    float speed;       // 匀速幅值 (rad/s，输出侧)，取正，方向由状态机决定
    float limit_min;   // 限位模式：反向（负向）换向阈值 (rad，输出侧)
    float limit_max;   // 限位模式：正向换向阈值 (rad，输出侧)
    float turns;       // wrap 模式：单方向圈数，<=0 时不换向
    uint8_t wrap_mode; // 0=限位模式，1=wrap 模式
} FrictionCvParam_s;

/*============================================
 *              外部设定值结构体
 *============================================*/
/** @brief 当前时刻的输出侧运动参考，jerk 仅用于短时前馈预测。 */
typedef struct
{
    float position;     // 外部位置设定 (rad)
    float speed;        // 外部速度设定 (rad/s)
    float acceleration; // 外部加速度设定 (rad/s²)
    float jerk;         // 参考加加速度 (rad/s³)，没有规划值时填 0，按恒加速度预测
} AxisLiteRef_s;

#endif // !LIB_AXIS_LITE_DEF_H
