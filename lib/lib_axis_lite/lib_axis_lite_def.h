/**
 * @file lib_axis_lite_def.h
 * @brief axis lite 层公共类型（关节控制的输入/输出/参数）
 * @author TRW
 * @date 2026-06-07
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
/**
 * @brief Stage 表示这次要做什么，不是当前运行状态。每次使能只执行所选阶段，不会自动跳到下一项。
 * @note 编号写入 VOFA I19，且阶段顺序用于判断启用哪些前馈和临时增益。不要随意重排。
 *       运行进度看 AxisExperimentStatus_e，实际开了哪一层闭环看 AxisControlMode_e。
 */
typedef enum : uint8_t
{
    AXIS_LITE_STAGE_FEEDBACK_CHECK = 1, ///< 01 反馈检查：始终零力矩，手动移动看反馈，也用于非被测轴
    AXIS_LITE_STAGE_TORQUE_CHECK,       ///< 02 力矩判向：仅发一次 pulse_first，不补重力、不闭环
    AXIS_LITE_STAGE_GRAVITY_COARSE,     ///< 03 粗重力：使能首拍起持续按实测角补重力，不等待、不闭环
    AXIS_LITE_STAGE_VELOCITY_COARSE = 6, ///< 06 基础速度环：跟踪 Jerk 轨迹的速度，不闭位置环
    AXIS_LITE_STAGE_POSITION_COARSE,    ///< 07 基础位置环：串级跟踪小行程往返轨迹
    AXIS_LITE_STAGE_GRAVITY_FINE,       ///< 08 精重力：速度环低速往返，比较同角度正反向力矩
    AXIS_LITE_STAGE_FRICTION_FINE,      ///< 09 摩擦：多档速度往返，不叠加待辨识的摩擦补偿
    AXIS_LITE_STAGE_INERTIA_FINE,       ///< 10 精惯量：位置跟踪，保留摩擦，关闭惯量前馈
    AXIS_LITE_STAGE_RESONANCE,          ///< 11 共振：闭环保持位置并注入连续扫频力矩
    AXIS_LITE_STAGE_ACTUATOR,           ///< 12 执行器：闭环保持位置并逐个频点注入正弦力矩
    AXIS_LITE_STAGE_FEEDFORWARD_CHECK,  ///< 13 前馈验证：正弦参考只驱动模型，无闭环纠偏
    AXIS_LITE_STAGE_VELOCITY_TUNE,      ///< 14 正式速度环：Jerk 或正弦速度参考，启用完整模型
    AXIS_LITE_STAGE_POSITION_TUNE,      ///< 15 正式位置环：正弦跟踪，比较 PID 和 LQR/LQI
    AXIS_LITE_STAGE_MOTION_LIMIT,       ///< 16 运动能力：逐档提高规划速度、加速度和 jerk，不撞限位寻零
    AXIS_LITE_STAGE_BENCHMARK,          ///< 17 基准测试：按固定约束重复往返，比较跟踪效果
    AXIS_LITE_STAGE_NORMAL,             ///< 18 正常控制：直接读取 app 参考，无实验等待或内部激励
} AxisLiteStage_e;

/** @brief 04、05 已停用，保留 VOFA 编号空缺，避免旧录波被解释为其他阶段。 */
#define AXIS_LITE_STAGE_VALID(stage) \
    (((stage) >= AXIS_LITE_STAGE_FEEDBACK_CHECK && (stage) <= AXIS_LITE_STAGE_GRAVITY_COARSE) || \
     ((stage) >= AXIS_LITE_STAGE_VELOCITY_COARSE && (stage) <= AXIS_LITE_STAGE_NORMAL))

/*============================================
 *              轴参数结构体
 *============================================*/
/** @brief 库仑项在零速附近的过渡方式；NONE 同时关闭库仑和黏性补偿。 */
typedef enum : uint8_t
{
    AXIS_FRICTION_LINEAR, ///< 分段线性，超过过渡带后取全幅；带宽为 0 时直接取符号
    AXIS_FRICTION_TANH,   ///< 双曲正切平滑过零，过渡带宽必须大于 0
    AXIS_FRICTION_NONE,
} AxisFrictionMode_e;

/**
 * @brief 输出侧物理模型及本拍前馈结果。辨识后填写模型参数，四个 *_ff 由 AxisLiteStep 每拍更新。
 * @note 正、反向库仑参数填幅值；补偿方向由参考速度决定。每个轴独占一份，不能共享运行结果。
 */
typedef struct
{
    float gear_ratio;              // 减速比 (电机转速 / 输出转速)
    float gravity;                 // 重力矩 (Nm)
    float inertia;                 // 转动惯量 (kg·m²)
    float friction_coulomb_pos;    // 正向库仑摩擦 (Nm)
    float friction_coulomb_neg;    // 负向库仑摩擦 (Nm)
    float friction_viscous_pos;    // 正向粘性摩擦系数 (Nm·s/rad)
    float friction_viscous_neg;    // 负向粘性摩擦系数 (Nm·s/rad)
    float friction_speed_deadband; // 库仑项过渡速度 (rad/s)，不改变黏性项；关闭摩擦请用 NONE
    // 运行结果，单位均为输出侧 Nm，不含闭环纠偏或实验注入
    float gravity_ff;  // 重力前馈
    float inertia_ff;  // 惯量前馈
    float friction_ff; // 摩擦前馈
    float total_ff;    // 总前馈
    float gravity_offset;             // 重力相位偏置 (rad)：gravity × cos(angle − gravity_offset)
    float torque_bias;                // 重力模型的恒定偏置 (Nm)，关闭重力时一并关闭
    AxisFrictionMode_e friction_mode;  // 选择线性、tanh 或完全关闭
} AxisLiteParams_s;

/*============================================
 *              扫频参数结构体
 *============================================*/
/** @brief 连续线性扫频力矩。频率从起点连续变化到终点，终止幅值填 0 表示保持起始幅值。 */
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
/** @brief 位置正弦参考 q=q₀+A(1−cos(2πft))，从静止起步，向正方向最多移动 2A。 */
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

/** @brief 同时叠加多个谐波的力矩激励。amplitude 是单频幅值，不是合成波峰值。 */
typedef struct
{
    float amplitude;   // 统一振幅 (Nm)，所有频率等幅
    float duration;    // 正交周期 (s)，频率为 i / duration (i=1..num_freqs)
    uint8_t num_freqs; // 正弦波数量
} MultiSineParam_s;

/*============================================
 *              逐频单音扫频参数结构体
 *
 *============================================*/
/** @brief 每次只发一个频率的正弦力矩，停 interval 秒后换频；与多正弦同时叠加不同。 */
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
 *              外部设定值结构体
 *============================================*/
/** @brief 输出侧同一时刻的位置、速度和加速度参考。NORMAL 由 app 提供，实验阶段由轴内生成。 */
typedef struct
{
    float position;     // 外部位置设定 (rad)
    float speed;        // 外部速度设定 (rad/s)
    float acceleration; // 外部加速度设定 (rad/s²)
} AxisLiteRef_s;

#endif // !LIB_AXIS_LITE_DEF_H
