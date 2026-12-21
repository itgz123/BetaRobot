/** @file lib_axis_experiment.h
 *  @brief 有限时长的单档实验。只生成参考和注入命令，不做闭环或电机通信。
 */
#ifndef LIB_AXIS_EXPERIMENT_H
#define LIB_AXIS_EXPERIMENT_H

#include "lib_axis_lite.h"
#include "lib_traj_jerk.h"

/** @brief 激励生成方式，不是调参阶段编号。多个 Stage 可以复用一种波形。 */
typedef enum : uint8_t
{
    AXIS_TEST_TRACK = 1,  ///< Jerk 往返，默认位置跟踪
    AXIS_TEST_VELOCITY,   ///< 跟踪 Jerk 速度，参考位置仅用于录波
    AXIS_TEST_CHIRP,      ///< 保持起点，叠加连续扫频力矩
    AXIS_TEST_MULTI_SINE, ///< 保持起点，叠加同时存在的多个正弦力矩
    AXIS_TEST_SWEEP,      ///< 保持起点，逐个频点注入正弦力矩
    AXIS_TEST_HOLD,       ///< 定时恒力矩，可为 0；不是位置保持
    AXIS_TEST_PULSE,      ///< 单脉冲，脉宽结束即完成
    AXIS_TEST_SINE,       ///< 正弦位置参考及其解析速度、加速度
} AxisExperimentKind_e;

/** @brief 实验进度，对应 I19 的第 12～10 位，与 DM 协议使能相互独立。 */
typedef enum : uint8_t
{
    AXIS_TEST_IDLE,    ///< 0 尚未启动或已复位
    AXIS_TEST_DELAY,   ///< 1 Stage 等待中，尚未规划首档
    AXIS_TEST_RUNNING, ///< 2 当前档已启动，零注入间隔也属于运行期
    AXIS_TEST_DONE,    ///< 3 本档完成，末档完成后不自动重放
    AXIS_TEST_LIMITED = 5, ///< 4 留给旧录波；5 触限暂停运动，回到允许范围后自动继续
} AxisExperimentStatus_e;

/** @brief 单档实验输入。使用已展开的输出侧连续角，时间均为秒。由 kind 选择联合体成员。 */
typedef struct
{
    AxisExperimentKind_e kind;
    float delay; ///< 波形开始前的偏移 (s)，Stage 已自行等待，传入的 delay 为 0
    /** @brief 各种波形的参数共享内存，每档只填写一种。 */
    union
    {
        /** @brief TRACK/VELOCITY 的 Jerk 往返：只规划去程，回程反向取样。 */
        struct
        {
            /** 绝对目标角 (rad)、V/A/J 上限 (rad/s、rad/s²、rad/s³)、端点停留和前馈预览时间 (s)。 */
            float target, vmax, amax, jmax, dwell, preview;
            uint16_t cycles; ///< 一去一回计一次
        } move;
        ChirpParam_s chirp;     ///< CHIRP：线性变频
        MultiSineParam_s multi; ///< MULTI_SINE：多频同时叠加
        SineSweepParam_s sweep; ///< SWEEP：逐频单音
        /** @brief HOLD 的有符号注入力矩 (Nm) 和持续时间 (s)，不含重力模型。 */
        struct
        {
            float torque, duration;
        } hold;
        /** @brief PULSE 的有符号幅值 (Nm) 和脉宽 (s)。 */
        struct
        {
            float first, width;
        } pulse;
        /** @brief SINE 的位置波形和完整周期数，时长为 cycles / wave.freq。 */
        struct
        {
            SineParam_s wave;
            uint16_t cycles;
        } sine;
    };
} AxisExperimentConfig_s;

/** @brief 当前档运行记录。首次使用前零初始化；Start 复制配置并规划，Next 只采样，不重复规划。 */
typedef struct
{
    AxisExperimentStatus_e status; ///< 当前档运行进度
    AxisExperimentConfig_s config; ///< 当前档配置快照
    LibTraj_Traj_s trajectory;     ///< Jerk 去程的分段规划结果
    AxisLiteRef_s preview;         ///< command.preview 指向这里，下次采样会更新内容
    float origin, duration;        ///< 本档起点 (rad)、不含 delay 的波形总时长 (s)
    uint64_t start_us;             ///< 开始时刻 (μs)
} AxisExperiment_s;

/** @brief 从 joint 当前位置建立计划，轨迹无法生成时返回 false。 */
bool AxisExperimentStart(AxisExperiment_s *test, const AxisExperimentConfig_s *config, const AxisLiteState_s *joint, uint64_t now_us);
/** @brief 按 now_us 取样，重复取样不影响实验进度。结束时清空命令并返回 false。 */
bool AxisExperimentNext(AxisExperiment_s *test, uint64_t now_us, AxisLiteCommand_s *command);

#endif
