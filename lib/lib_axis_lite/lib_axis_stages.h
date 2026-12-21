/** @file lib_axis_stages.h
 *  @brief 单轴调参入口：把选定的 Stage 翻译成一次或多档实验，再交给通用轴控求力矩。
 *  @note 配置看 AxisStageConfig_s，当前进度看 AxisStageRuntime_s。这里不发 CAN、不自动拟合或写回参数。
 */
#ifndef LIB_AXIS_STAGES_H
#define LIB_AXIS_STAGES_H

#include "lib_axis_experiment.h"

/** @brief 一轴全部实验的配置。只读当前阶段需要的激励字段；时间用秒，角度用 rad，力矩用 Nm。 */
typedef struct
{
    float max_dt; ///< 实验允许的最大实际拍间隔 (s)
    float motor_limit; ///< 实验电机力矩上限 (Nm)：启动前校验激励幅值，运行时限制最终合力矩
    float duration; ///< 01 反馈检查的运行时长 (s)，03 持续补偿，不读取此项
    bool velocity_sine; ///< 14 用正弦速度替代 Jerk 速度
    /** 02 判向：只发一次脉冲，幅值 (Nm)、脉宽 (s)。 */
    float pulse_first, pulse_width;
    /** 单程相对位移、速度/加速度/加加速度上限、端点停留、位置轨迹前馈预览时间。 */
    float distance, vmax, amax, jmax, dwell, preview;
    uint16_t cycles;        ///< 每档往返次数或正弦周期数
    uint8_t levels;         ///< 按 1/N 到 1 倍递增：09 只改 vmax，16 同步改 vmax、amax、jmax
    SineParam_s sine;       ///< 13/15 和可选的 14：位置正弦及其导数
    ChirpParam_s chirp;     ///< 11：连续扫频力矩
    SineSweepParam_s sweep; ///< 12：逐频单音力矩
} AxisStageConfig_s;

/** @brief 一次使能期间的状态。由轴控维护，切档不重置总时间，软件失能时整体清零。 */
typedef struct
{
    AxisExperiment_s experiment;          ///< 当前档的计划和运行状态，experiment.status 对应实验 I19 的状态位
    uint64_t elapsed_us;                  ///< 从本次使能首拍开始累计的控制时间 (μs)，包含等待
    float last_position, position; ///< 上拍原始角、展开后的连续角 (rad)
    uint8_t level;                        ///< 零起始档号；多档实验中当前倍率为 (level+1)/levels
} AxisStageRuntime_s;

/** @brief 每轴一个阶段调度器。配置在初始化时复制，runtime 可独立复位，不改变所选阶段。 */
typedef struct
{
    AxisLiteStage_e stage;      ///< 任务编号 01～03、06～18，不会自行切换
    uint32_t delay_ms;          ///< 每次使能到开始实验的等待时间 (ms)，03 和 NORMAL 忽略
    float wrap_range;           ///< 环绕轴周期 (rad)，Yaw 通常为 2π；0 不展开
    AxisStageConfig_s config;   ///< 各激励参数和实验保护阈值
    AxisStageRuntime_s runtime; ///< 当前使能周期的计时、档号和实验状态
} AxisStage_s;

/** @brief 软件失能时调用，回到 IDLE 并清控制器历史；下次 Step 按所选阶段重新开始。 */
void AxisStageReset(AxisStage_s *stage, AxisLiteInstance *axis);
/** @brief 锁存 ABORTED 并清输出。与 Reset 不同，继续调用 Step 不会重启实验。 */
void AxisStageAbort(AxisStage_s *stage, AxisLiteInstance *axis);
/** @brief 位置触限时停止实验运动，保留该阶段允许的重力补偿。当前拍 Step 前调用。 */
void AxisStageLimitMotion(AxisStage_s *stage, AxisLiteInstance *axis);
/**
 * @brief 推进一拍，返回电机侧、最终限幅前的力矩请求 (Nm)。随后调用 AxisLiteLimitTorque。
 * @param state 电机侧反馈，按 gear_ratio 换算到输出侧。
 * @param ref 仅 NORMAL 读取外部参考；混合调试时 NORMAL 传 NULL 只补重力。
 * @param dt_s 本拍真实间隔 (s)，不要提前钳位，否则无法检测控制任务超时。
 */
float AxisStageStep(AxisStage_s *stage, AxisLiteInstance *axis, const AxisLiteState_s *state, const AxisLiteRef_s *ref, float dt_s);

#endif
