/**
 * @file lib_axis_pid_lite.h
 * @brief 轻量级单轴关节控制驱动模块（位置 + 速度串级或并联双 PID）
 * @author TRW
 * @date 2026-11-06
 *
 * @note total_ff = gravity * cos(pos - gravity_offset) + torque_bias + inertia * ff_acc + friction(ff_vel)
 *       延迟补偿只提前 ff_acc 和 ff_vel；可选陷波作用于合力矩，不改变 PID 设定值。
 *
 * @note 默认串级（AXIS_PID_LITE_CASCADE）：
 *       vel_set = POS_PID(ref_pos, pos, ref_vel)   // 位置环输出即速度设定值，前馈为设定速度
 *       output  = VEL_PID(vel_set, vel, total_ff)  // 速度环前馈为力矩前馈
 * @note 并联（AXIS_PID_LITE_PARALLEL）：
 *       output = POS_PID(ref_pos, pos, 0) + VEL_PID(ref_vel, vel, 0) + total_ff
 *       两支路只开启 P，pos_pid.kp = 原 kp、vel_pid.kp = 原 kd 时等价于 MIT。
 *       每支路的限幅仅约束自身，不限制相加后的总力矩。dt 由 DWT 测量，首帧为 0，可用 dt_max 钳位。
 *
 * @note 本文件轻量封装，不依赖 motor：
 *       Calculate 接收 AxisLiteState_s 反馈、计算并返回 setref，由 app 层手动调用 motor.set_ref 设置力矩。
 */

#ifndef LIB_AXIS_PID_LITE_H
#define LIB_AXIS_PID_LITE_H

#include "lib_pid.h"
#include "lib_axis_lite_def.h"
#include <stdbool.h>
#include <stdint.h>
#include "app_cfg.h"

typedef enum : uint8_t
{
    AXIS_PID_LITE_CASCADE = 0,
    AXIS_PID_LITE_PARALLEL,
} AxisPidLiteMode_e;

/*============================================
 *              VOFA 输出使能位
 *============================================*/
/**
 * @brief VOFA 调试输出使能位（按位或使用）
 * @note 每个位对应一个独立通道块，块起始通道由各自的 vofa_*_base_ch 指定：
 *       - AXIS_PID_LITE_VOFA_BASE    : 基础变量块，占 12 通道 (B+0 ~ B+11)
 *       - AXIS_PID_LITE_VOFA_POS_PID : 位置环内部变量，占 6 通道 (P+0 ~ P+5)
 *                                     error / p_out / i_out / d_out / ff / output
 *       - AXIS_PID_LITE_VOFA_VEL_PID : 速度环内部变量，占 6 通道 (V+0 ~ V+5)
 *                                     error / p_out / i_out / d_out / ff / output
 * @note 同时开启两个 PID 块时，两个 base 至少相隔 6 个通道。
 * @note 通道预算：基础块 12 + 位置环 6 + 速度环 6 = 24（CH1~CH24），
 *       正好不超过 VOFA_CHANNELS=25，三块可同帧输出。
 * @note `vofa_enable = 1` 等价于只开 AXIS_PID_LITE_VOFA_BASE，兼容旧配置。
 */
typedef enum : uint8_t
{
    AXIS_PID_LITE_VOFA_NONE = 0,          // 不输出
    AXIS_PID_LITE_VOFA_BASE = 1u << 0,    // 基础变量块（12 通道）
    AXIS_PID_LITE_VOFA_POS_PID = 1u << 1, // 位置环内部变量（6 通道：误差 + P/I/D + 前馈 + 总输出）
    AXIS_PID_LITE_VOFA_VEL_PID = 1u << 2, // 速度环内部变量（6 通道：误差 + P/I/D + 前馈 + 总输出）
} AxisPidLiteVofa_e;

/*============================================
 *              实例结构体
 *============================================*/
/** @brief 力矩二阶陷波器配置，depth_db 为 0 时旁路，不需要配置其他参数。 */
typedef struct
{
    float sample_hz;    // 轴控调用频率 (Hz)
    float frequency_hz; // 共振中心频率 (Hz)，低于采样频率的一半
    float quality;      // 品质因数 Q，越大抑制频带越窄
    float depth_db;     // 中心衰减量 (dB)，取正值
} AxisNotchConfig_s;

/** @brief 各轴独立的陷波系数和两级历史，b1 与 a1 相同，合并存储。 */
typedef struct
{
    float b0, b1, b2, a2;
    float delay1, delay2;
    bool enabled;
    bool seeded;
} AxisNotch_s;

/** @brief 单轴 PID 的参数、实验状态及控制历史。 */
typedef struct
{
    AxisLiteStage_e stage;                // 控制阶段
    AxisLiteParams_s params;              // 轴参数
    AxisNotch_s notch;                    // 合力矩陷波
    ChirpParam_s chirp_params;            // 扫频参数
    SineParam_s sine_params;              // 正弦参数
    MultiSineParam_s multi_sine_params;   // 多正弦叠加参数
    SineSweepParam_s sine_sweep_params;   // 多正弦扫频（逐频点单音）参数
    FrictionCvParam_s friction_cv_params; // 匀速摩擦辨识参数
    PIDInstance pos_pid;                  // 位置环 PID（串级输出速度，并联输出力矩）
    PIDInstance vel_pid;                  // 速度环 PID（输出 = 力矩）
    uint32_t delay_ms;                    // 延时时间 (ms)
    uint64_t init_time_us;                // 初始化时间戳 (us)
    uint64_t last_calc_us;                // 上次计算时间戳 (us)，用于自动计算 dt
    uint8_t init_flag;                    // init_time_us 初始化标志，0=未初始化
    uint8_t calc_flag;                    // last_calc_us 初始化标志，0=首帧 dt=0
    uint8_t pid_seeded;                   // PID 微分状态已播种标志，0=首次闭环需播种
    float dt_max;                         // 单帧 dt 上限 (s)，<=0 不钳位
    uint8_t vofa_enable;                  // VOFA 输出使能位掩码，见 AxisPidLiteVofa_e
    uint8_t vofa_base_ch;                 // 基础变量块起始通道，占 base_ch ~ base_ch+11，最小为 1
    uint8_t vofa_pos_pid_base_ch;         // 位置环内部变量起始通道，占 base ~ base+5
    uint8_t vofa_vel_pid_base_ch;         // 速度环内部变量起始通道，占 base ~ base+5
    float tune_base_angle;                // TUNE 阶段正弦参考基准角度 (rad)，延时结束时记录
    uint8_t tune_base_flag;               // 基准角度已记录标志，0=未记录
    float friction_cv_dir;                // 匀速辨识当前方向 (+1/-1)，首次进入时置 +1
    float friction_cv_travel;             // wrap 模式本方向累计行程 (rad)
    float friction_cv_last_angle;         // 上一拍角度 (rad)，用于展开 wrap 的 ±π 跳变
    uint8_t friction_cv_flag;             // 匀速辨识状态初始化标志，0=未初始化
    AxisPidLiteMode_e mode;
} AxisPidLiteInstance;

/*============================================
 *              配置结构体
 *============================================*/
/** @brief 单轴初始化配置，实验启动延时与执行器前馈延迟相互独立。 */
typedef struct
{
    AxisLiteStage_e stage;                // 控制阶段
    uint32_t delay_ms;                    // 延时时间 (ms)
    uint8_t vofa_enable;                  // VOFA 输出使能位掩码，按位或 AxisPidLiteVofa_e
                                          // 1 = 只输出基础变量块，兼容旧配置
    uint8_t vofa_base_ch;                 // 基础变量块起始通道，占 base_ch ~ base_ch+11，0 按 1 处理
                                          // 多轴同时输出时只开 BASE 块，分别设 1、13（每块占 12 通道）；
                                          // 再开 PID 块会超过 VOFA_CHANNELS=25，建议一次只调一轴
    uint8_t vofa_pos_pid_base_ch;         // 位置环内部变量起始通道，占 base ~ base+5，0 按 vofa_base_ch+18
    uint8_t vofa_vel_pid_base_ch;         // 速度环内部变量起始通道，占 base ~ base+5，0 按 vofa_base_ch+12
                                          // ⚠ 各通道号全局唯一，不要与基础块/其他轴重叠
    AxisLiteParams_s params;              // 轴参数
    SineParam_s sine_params;              // 正弦参数
    ChirpParam_s chirp_params;            // 扫频参数
    MultiSineParam_s multi_sine_params;   // 多正弦叠加参数
    SineSweepParam_s sine_sweep_params;   // 多正弦扫频（逐频点单音）参数
    FrictionCvParam_s friction_cv_params; // 匀速摩擦辨识参数

    // 双环 PID 配置（输出限幅/积分限幅/微分滤波/误差归一化等均由 lib_pid 掩码控制）
    PID_Init_Config_s pos_pid; // 位置环：串级输出速度 (rad/s)，并联输出力矩 (Nm)
    PID_Init_Config_s vel_pid; // 速度环：输出为力矩 (Nm)
    float dt_max;              // 单帧 dt 上限 (s)，<=0 不钳位，防止通信中断后积分/微分打尖峰

    // 位置环误差归一化（环绕轴 WRAP 设 2π：误差取最短路径 wrap 到 [-π, π)，边界处不跳变）
    // 置位时会自动写入 pos_pid.error_normalize_range 并开启 PID_ENABLE_ERROR_NORMALIZE
    float error_normalize_range;    // 位置误差归一化范围 (rad)，0=不启用
    uint8_t error_normalize_enable; // 归一化使能
    AxisPidLiteMode_e mode;
    AxisNotchConfig_s notch; // 合力矩陷波，默认旁路
} AxisPidLite_Init_Config_s;

/*============================================
 *              外部接口声明
 *============================================*/

/**
 * @brief 初始化轴控制实例
 * @param inst 实例指针
 * @param cfg 配置结构体指针（只读）
 * @return 0: 成功, -1: 失败
 */
int8_t AxisPidLiteInit(AxisPidLiteInstance *inst, const AxisPidLite_Init_Config_s *cfg);

void AxisPidLiteResetFeedback(AxisPidLiteInstance *inst);

float AxisPidLiteLimitTorque(AxisPidLiteInstance *inst, float requested, float motor_limit, float backcalc_gain);

/**
 * @brief 计算控制输出，返回 setref 力矩值（不调用 motor.set_ref，由 app 手动设置）
 * @param inst 实例指针
 * @param state 关节反馈指针（位置/速度/力矩，只读），由 app 层从电机读出后填入
 * @param ref 外部设定值指针（位置/速度/加速度，仅 NORMAL 阶段使用，只读）
 * @return setref 最终发送给电机的力矩值 (Nm)
 * @note 反馈数据坐标系由 app 决定：state 应填与 params.gear_ratio 匹配的电机侧数据，
 *       内部按 angle = angle/gear 换算到输出侧；若 app 直接给输出侧数据请将 gear_ratio 置 1
 * @note setref = 轴侧总力矩 / gear_ratio。串级前馈进入速度环，并联前馈在两个 PID 之外相加。
 * @note vofa_enable 为 AxisPidLiteVofa_e 的位或，按位分别输出三个独立通道块。
 *
 *       ① AXIS_PID_LITE_VOFA_BASE（旧配置的 vofa_enable=1 即此位）：
 *       起始通道由 vofa_base_ch 指定（记为 B，默认 1）：
 *       CH(B+0)~CH(B+2): 反馈量（轴侧，经 gear_ratio 转换）
 *       B+0:  position       — 反馈位置 (rad)
 *       B+1:  speed          — 反馈速度 (rad/s)
 *       B+2:  torque         — 轴侧实际力矩 (Nm)
 *
 *       CH(B+3)~CH(B+5): 设定值
 *       B+3:  ref_pos        — 位置设定值 (rad)
 *       B+4:  ref_vel        — 速度设定值 (rad/s)
 *       B+5:  ref_acc        — 加速度设定值 (rad/s^2)
 *
 *       CH(B+6)~CH(B+8): 前馈分量
 *       B+6:  gravity_ff     — 重力前馈 (Nm)
 *       B+7:  inertia_ff     — 惯量前馈 (Nm)
 *       B+8:  friction_ff    — 摩擦前馈 / chirp (Nm)
 *
 *       CH(B+9)~CH(B+10): PID 输出
 *       B+9:  pos_pid_out    — 串级为速度设定值 (rad/s)，并联为位置支路力矩 (Nm)
 *       B+10: vel_pid_out    — 速度环输出 (Nm)
 *
 *       CH(B+11): setref值，最终发送给电机的力矩值 (Nm)
 *
 *       ② AXIS_PID_LITE_VOFA_POS_PID：位置环内部变量，通道由 vofa_pos_pid_base_ch 指定（记为 P）：
 *       CH(P+0): pos_pid.error           — 位置环误差 ref_pos - angle (rad)
 *       CH(P+1): pos_pid.p_out           — 位置环比例项（P+1 至 P+5 串级为 rad/s，并联为 Nm）
 *       CH(P+2): pos_pid.i_out           — 位置环积分项
 *       CH(P+3): pos_pid.d_out           — 位置环微分项
 *       CH(P+4): pos_pid.feedforward_out — 串级为 ref_vel，并联为 0
 *       CH(P+5): pos_pid.output          — 位置环总输出
 *
 *       ③ AXIS_PID_LITE_VOFA_VEL_PID：速度环内部变量，通道由 vofa_vel_pid_base_ch 指定（记为 V）：
 *       CH(V+0): vel_pid.error           — 速度环误差 vel_set - speed (rad/s)
 *       CH(V+1): vel_pid.p_out           — 速度环比例项输出 (Nm)
 *       CH(V+2): vel_pid.i_out           — 速度环积分项输出 (Nm)
 *       CH(V+3): vel_pid.d_out           — 速度环微分项输出 (Nm)
 *       CH(V+4): vel_pid.feedforward_out — 串级为 total_ff，并联为 0 (Nm)
 *       CH(V+5): vel_pid.output          — 速度环总输出 (Nm)
 *
 * @note ②③ 的变量均为 LibPIDCalculate 内部值（error 已做误差归一化）。
 *       P+5/V+5 与基础块的 B+9/B+10 数值相同，提供它是为了让每个块自洽：
 *       output = p_out + i_out + d_out + feedforward_out（再经输出滤波/限幅）。
 * @note 对应 PID 未运行时保持上次值；死区触发时 LibPIDCalculate
 *       提前返回，只有 error/i_out 被更新（i_out 清零），其余项保持上次值。
 * @note 超出 VOFA_CHANNELS 的通道由 VofaSetChannel 自动忽略，不会越界写缓冲
 */
float AxisPidLiteCalculate(AxisPidLiteInstance *inst, const AxisLiteState_s *state, const AxisLiteRef_s *ref);

#endif // !LIB_AXIS_PID_LITE_H
