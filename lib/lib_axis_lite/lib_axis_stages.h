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
    AxisExperiment_s experiment;           ///< 当前档的计划和运行状态，experiment.status 对应实验 I19 的状态位
    uint64_t elapsed_us;                   ///< 实验时间 (μs)：使能等待照常计时，运行中触限暂停计时
    float last_position, position;         ///< 上拍原始角、展开后的连续角 (rad)
    uint8_t level;                         ///< 零起始档号；多档实验中当前倍率为 (level+1)/levels
    AxisExperimentStatus_e resume_status;  ///< 仅在 LIMITED 期间有效，记录解除限位后应恢复的阶段状态
} AxisStageRuntime_s;

/** @brief 每轴一个阶段调度器。配置在初始化时复制，runtime 可独立复位，不改变所选阶段。 */
typedef struct
{
    AxisLiteStage_e stage;      ///< 任务编号 01～03、06～18，不会自行切换
    uint32_t delay_ms;          ///< 每次使能到开始实验的等待时间 (ms)，03 和 NORMAL 忽略
    float wrap_range;           ///< 环绕轴周期 (rad)，Yaw 通常为 2π；0 不展开
    AxisStageConfig_s config;   ///< 各激励参数
    AxisStageRuntime_s runtime; ///< 当前使能周期的计时、档号和实验状态
} AxisStage_s;

/** @brief 软件失能时调用，回到 IDLE 并清控制器历史；下次 Step 按所选阶段重新开始。 */
void AxisStageReset(AxisStage_s *stage, AxisLiteInstance *axis);
/** @brief 每拍 Step 前传入位置是否触限；触限暂停运动，解除后续跑，不重启已完成的实验。 */
void AxisStageSetMotionLimited(AxisStage_s *stage, AxisLiteInstance *axis, bool limited);
/**
 * @brief 推进一拍，返回电机侧、最终限幅前的力矩请求 (Nm)。随后调用 AxisLiteLimitTorque。
 * @param state 电机侧反馈，按 gear_ratio 换算到输出侧。
 * @param ref 仅 NORMAL 读取外部参考；NORMAL 显式传 NULL 时只补重力。
 * @param dt_s 本拍真实间隔 (s)，用于推进实验时间。
 */
float AxisStageStep(AxisStage_s *stage, AxisLiteInstance *axis, const AxisLiteState_s *state, const AxisLiteRef_s *ref, float dt_s);

#endif
