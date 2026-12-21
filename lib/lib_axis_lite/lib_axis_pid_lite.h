/**
 * @file lib_axis_pid_lite.h
 * @brief 轻量级单轴关节控制驱动模块（位置 + 速度串级或并联双 PID）
 * @author TRW
 * @date 2026-11-06
 *
 * @note 完整前馈 = gravity × cos(angle − gravity_offset) + torque_bias + inertia × ref_acc + friction(ref_vel)。
 *       各阶段会关闭尚未辨识的分量。实验注入力矩独立叠加，不属于模型前馈。
 *
 * @note 默认串级（AXIS_PID_LITE_CASCADE）：
 *       vel_set = POS_PID(ref_pos, pos, ref_vel)   // 位置环输出即速度设定值，前馈为设定速度
 *       output  = VEL_PID(vel_set, vel, total_ff)  // 速度环前馈为力矩前馈
 * @note 并联（AXIS_PID_LITE_PARALLEL）：
 *       output = POS_PID(ref_pos, pos, 0) + VEL_PID(ref_vel, vel, 0) + total_ff
 *       两支路只开启 P，pos_pid.kp = 原 kp、vel_pid.kp = 原 kd 时等价于 MIT。
 *       每支路限幅只约束自身，合力矩需另做最终限幅。Step 由调用方传 dt；只有旧接口 Calculate 读取 DWT。
 *
 * @note 当前云台调用顺序：Init 一次 → 每拍 Step → 叠加机构力矩 → LimitTorque → app 下发。
 *       软件失能时调用 ResetFeedback 并发零。Calculate 是旧接口，不与 Step 在同一拍混用。
 */

#ifndef LIB_AXIS_PID_LITE_H
#define LIB_AXIS_PID_LITE_H

#include "lib_pid.h"
#include "lib_axis_stages.h"
#include <stdint.h>
#include "app_cfg.h"

/** @brief 位置控制的两种 PID 连接方式。速度模式直接绕过位置支路。 */
typedef enum : uint8_t
{
    AXIS_PID_LITE_CASCADE = 0, ///< 串级：位置环给速度，速度环给力矩
    AXIS_PID_LITE_PARALLEL,    ///< 并联：位置与速度支路各给力矩，最后求和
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
 * @note 同时输出三块需要至少 24 个数据通道。此布局仅用于旧 Calculate，当前云台用 app 的 RecordAxis。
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
/**
 * @brief 一轴的 PID 包装实例。stages 管实验进度，axis 管模型、限幅和本拍结果，两个 PID 只管闭环。
 * @note 初始化后回调和模型指针指向实例自身，不能按值复制或在运行过程中搬移实例。
 */
typedef struct
{
    AxisStage_s stages;      // 调参时观察 stages.runtime.experiment.status 和 stages.runtime.elapsed_us
    AxisLiteParams_s params; // 轴参数
    PIDInstance pos_pid;     // 位置环 PID（串级输出速度，并联输出力矩）
    PIDInstance vel_pid;     // 速度环 PID（输出 = 力矩）
    AxisLiteInstance axis; // 通用控制核；axis.sample 中可对比 requested、applied 和 saturated
    uint64_t last_calc_us; // 仅旧 Calculate：上次计算时间戳 (μs)
    bool clock_started;    // 仅旧 Calculate：复位后首次调用以 dt=0 起步
    uint8_t pid_seeded;           // PID 微分状态已播种标志，0=首次闭环需播种
    uint8_t vofa_enable;          // VOFA 输出使能位掩码，见 AxisPidLiteVofa_e
    uint8_t vofa_base_ch;         // 基础变量块起始通道，占 base_ch ~ base_ch+11，最小为 1
    uint8_t vofa_pos_pid_base_ch; // 位置环内部变量起始通道，占 base ~ base+5
    uint8_t vofa_vel_pid_base_ch; // 速度环内部变量起始通道，占 base ~ base+5
    AxisPidLiteMode_e mode; // 实际采用的 PID 连接方式，启用基础增益时强制串级
} AxisPidLiteInstance;

/*============================================
 *              配置结构体
 *============================================*/
/** @brief 单轴初始化配置。Init 复制参数，不保存 cfg 指针；正式 PID、辨识期基础 PID 与实验保护分别配置。 */
typedef struct
{
    AxisLiteStage_e stage;        // 必填，01～03、06～17 内部激励/反馈检查，18 外部参考
    uint32_t delay_ms;            // 每次使能后等待时间 (ms)，03 和 NORMAL 忽略
    uint8_t vofa_enable;          // VOFA 输出使能位掩码，按位或 AxisPidLiteVofa_e
                                  // 1 = 只输出基础变量块，兼容旧配置
    uint8_t vofa_base_ch;         // 基础变量块起始通道，占 base_ch ~ base_ch+11，0 按 1 处理
                                  // 多轴同时输出时只开 BASE 块，分别设 1、13（每块占 12 通道）；
                                  // 多轴同时使用前核对实际 VOFA_CHANNELS，避免重叠或截断
    uint8_t vofa_pos_pid_base_ch; // 位置环内部变量起始通道，占 base ~ base+5，0 按 vofa_base_ch+18
    uint8_t vofa_vel_pid_base_ch; // 速度环内部变量起始通道，占 base ~ base+5，0 按 vofa_base_ch+12
                                  // ⚠ 各通道号全局唯一，不要与基础块/其他轴重叠
    AxisLiteParams_s params;      // 轴参数
    AxisStageConfig_s experiment; // 实验参数：单拍时限、力矩上限和对应波形，NORMAL 不使用
    /** @brief 06～12 的临时串级增益。位置闭环还需正 position_kp。其他阶段使用正式 PID。 */
    struct
    {
        bool enabled; // false 时不替换 pos_pid 和 vel_pid
        // 位置 P (1/s)、速度 P (Nm·s/rad)、速度 I (Nm/rad)、速度积分输出限幅 (Nm)
        float position_kp, velocity_kp, velocity_ki, integral_limit;
    } bootstrap;

    // 双环 PID 配置（输出限幅/积分限幅/微分滤波/误差归一化等均由 lib_pid 掩码控制）
    PID_Init_Config_s pos_pid; // 位置环：串级输出速度 (rad/s)，并联输出力矩 (Nm)
    PID_Init_Config_s vel_pid; // 速度环：输出为力矩 (Nm)
    float dt_max;              // PID 单拍 dt 上限 (s)，0 不钳位；实验另用 experiment.max_dt 判超时

    // 位置环误差归一化（环绕轴 WRAP 设 2π：误差取最短路径 wrap 到 [-π, π)，边界处不跳变）
    // 置位时会自动写入 pos_pid.error_normalize_range 并开启 PID_ENABLE_ERROR_NORMALIZE
    float error_normalize_range;    // 位置误差归一化范围 (rad)，0=不启用
    uint8_t error_normalize_enable; // 归一化使能
    AxisPidLiteMode_e mode;  // 正式 PID 连接方式，默认串级
    AxisNotchConfig_s notch; // 合力矩陷波，depth_db=0 旁路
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

/** @brief 软件失能时复位实验、控制器、陷波与兼容时钟。不会发送电机命令，app 仍须主动发零。 */
void AxisPidLiteResetFeedback(AxisPidLiteInstance *inst);

/**
 * @brief 运行所选 Stage 一拍。state 为电机侧实测值，ref 为输出侧外部参考，实验时可传 NULL。
 * @param dt_s 实际控制周期 (s)，不要传毫秒或预先钳位。
 * @return 限幅前电机力矩请求 (Nm)。除 01、02 外等待、结束时仍补重力，故障时返回 0。
 */
float AxisPidLiteStep(AxisPidLiteInstance *inst, const AxisLiteState_s *state, const AxisLiteRef_s *ref, float dt_s);

/**
 * @brief 每个 Step 后调用一次。requested 为含 app 附加项的总请求，motor_limit 为电机硬上限，均为 Nm。
 * @param backcalc_gain 反算增益 (1/s)，0 关闭反算但保留条件抗饱和。
 * @return 限幅后的电机力矩命令 (Nm)，尚未乘安装方向。
 */
float AxisPidLiteLimitTorque(AxisPidLiteInstance *inst, float requested, float motor_limit, float backcalc_gain);

/**
 * @brief 兼容旧工程：自动读取 DWT 间隔并写旧版 VOFA 通道，不直接发送电机命令。
 * @param inst 实例指针
 * @param state 关节反馈指针（位置/速度/力矩，只读），由 app 层从电机读出后填入
 * @param ref 外部设定值指针（位置/速度/加速度，仅 NORMAL 阶段使用，只读）
 * @return 电机侧力矩 (Nm)。实验已在内部限幅，不可重复限幅；NORMAL 仍需调用方完成最终限幅。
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
 *       B+8:  friction_ff    — 兼容布局将摩擦前馈与注入力矩相加 (Nm)
 *
 *       CH(B+9)~CH(B+10): PID 输出
 *       B+9:  pos_pid_out    — 串级为速度设定值 (rad/s)，并联为位置支路力矩 (Nm)
 *       B+10: vel_pid_out    — 速度环输出 (Nm)
 *
 *       CH(B+11): 本函数返回的 setref (Nm)，不含 app 后续附加项和方向修正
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
