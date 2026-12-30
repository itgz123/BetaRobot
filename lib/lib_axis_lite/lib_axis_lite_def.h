/**
 * @file lib_axis_lite_def.h
 * @brief Axis Lite 的反馈、参考、激励、前馈及 PID、LQR、LQI 控制器配置与运行状态。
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

#include <stdbool.h>
#include <stdint.h>
#include "lib_pid.h"
#ifdef LIB_LQR_USED
#include "lib_lqr.h"
#endif
#ifdef LIB_TRAJ_USED
#include "lib_traj.h"
#endif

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
    float encoder;  // 位置表或编码器端点所用机械角 (rad)，不再除以减速比。用于端点时须与输出角同向、同尺度且行程内连续
} AxisLiteState_s;

/** @brief 前馈掩码，按位或组合。延迟只修正惯量、摩擦的取样时刻，不产生额外力矩。 */
typedef enum : uint8_t
{
    AXIS_LITE_FF_NONE = 0,           // 不输出模型前馈，反馈和力矩激励仍可独立工作
    AXIS_LITE_FF_GRAVITY = 1u << 0,  // 实测角重力模型，含相位
    AXIS_LITE_FF_FRICTION = 1u << 1, // 参考速度的双向 tanh 和黏性摩擦，装表时包含位置偏置
    AXIS_LITE_FF_INERTIA = 1u << 2,  // 参考加速度乘惯量
    AXIS_LITE_FF_DELAY = 1u << 3,    // 提前 feedforward_delay_s
    /** 启用全部动力学前馈和延迟补偿，延迟为 0 时不提前。 */
    AXIS_LITE_FF_ALL = AXIS_LITE_FF_GRAVITY | AXIS_LITE_FF_FRICTION | AXIS_LITE_FF_INERTIA | AXIS_LITE_FF_DELAY,
} AxisLiteFeedforward_e;

/** @brief 激励只生成运动参考或附加力矩，不决定是否运行 PID、是否补偿重力。 */
typedef enum : uint8_t
{
    AXIS_LITE_EXC_NONE = 0,            // 静止参考，位置取延时结束时的实测角
    AXIS_LITE_EXC_EXTERNAL,            // 使能后立即跟踪外部 p/v/a/j，不等待
    AXIS_LITE_EXC_TORQUE_PULSE,        // 周期性有符号矩形力矩脉冲
    AXIS_LITE_EXC_TORQUE_CHIRP,        // 连续线性扫频，间隔后从起始频率重扫
    AXIS_LITE_EXC_TORQUE_MULTISINE,    // 周期多正弦叠加
    AXIS_LITE_EXC_TORQUE_SINE_SWEEP,   // 逐档正弦力矩 (Nm)
    AXIS_LITE_EXC_CV,                  // 按实测行程换向，每往返一次切换速度档位
    AXIS_LITE_EXC_SINE,                // 连续单频位置正弦 (rad)
    AXIS_LITE_EXC_JERK,                // 静止到静止的限 jerk 往返，使用 lib_traj_jerk
    AXIS_LITE_EXC_POSITION_SINE_SWEEP, // 逐档位置正弦 (rad)，整周期回到静止端点后换档
    AXIS_LITE_EXC_BENCHMARK,           // 整程 JERK → 双向小台阶 → 多频位置正弦，重复到失能
} AxisLiteExcitation_e;

/** @brief 闭环类型；开环只去掉 PID，不失能电机，也不改变前馈和激励。 */
typedef enum : uint8_t
{
    AXIS_PID_LITE_CASCADE = 0, // 串级：位置环叠加参考速度，输出速度给定；速度环输出力矩
    AXIS_PID_LITE_PARALLEL,    // 并联：位置环、速度环各自输出力矩，再与模型前馈相加
    AXIS_PID_LITE_VELOCITY,    // 纯速度环：直接跟踪参考速度，不运行位置环
    AXIS_PID_LITE_OPEN,        // 开环：不运行两个 PID，仅输出所选前馈和附加力矩
    AXIS_PID_LITE_LQR,         // 位置、速度二状态反馈，初始化时根据本轴惯量及 Q/R 求 K
    AXIS_PID_LITE_LQI,         // 在 LQR 基础上增加位置误差积分，独立求解增广系统的 K
} AxisPidLiteMode_e;

/** @brief 单轴离散 LQR/LQI 设计参数。模型使用 params.inertia，与惯量前馈是否开启无关。 */
typedef struct
{
    float sample_period_s;   // 控制周期 (s)，同时用于模型离散化和 LQI 积分
    float q_position;        // Q 对角项：位置误差 (rad) 权重
    float q_speed;           // Q 对角项：速度误差 (rad/s) 权重
    float q_integral;        // Q 对角项：位置误差积分 (rad·s) 权重，仅 LQI 使用
    float r_torque;          // R：反馈力矩 (Nm) 权重，必须为正
    float integral_limit_nm; // LQI 积分项力矩上限 (Nm)，0 不单独限幅
} AxisLiteLqrConfig_s;

#ifdef LIB_LQR_USED
/** @brief 每轴独立的状态反馈运行数据。controller 引用本结构内部数组，初始化后不要按值复制实例。 */
typedef struct
{
    LibLqrInstance_s controller;               // lib_lqr 的运行实例，按负反馈约定计算
    float gain[3];                             // K = [位置, 速度, 位置误差积分]，LQR 只用前两项
    float storage[LIB_LQR_RUNTIME_SIZE(1, 1)]; // 单输入、至多一个积分通道的工作区，LQI 时首项是积分状态
    float integral_limit_rad_s;                // 由力矩上限除以 |Ki| 换算得到的积分上限 (rad·s)
    float integral_before;                     // 本拍输出使用的积分状态，最终力矩饱和时用于撤回新增积分
    bool integral_updated;                     // 本拍执行了 LQI 积分，等待期和闭环首拍不参与反算
    float feedback_torque;                     // 本拍状态反馈力矩 (Nm)，不含模型前馈和力矩激励
    uint32_t iterations;                       // 初始化时 Riccati 求解迭代次数，便于调试
} AxisLiteLqr_s;
#endif

/** @brief 单轴辨识数据占用的连续通道数，不含驱动时间戳和 App 的硬件观测。 */
#define AXIS_LITE_VOFA_CHANNELS 15u
/** @brief 周期矩形力矩脉冲，周期为 duration + interval，间隔期间只撤去注入力矩。 */
typedef struct
{
    float amplitude; // 输出侧力矩 (Nm)，正负号决定方向
    float duration;  // 脉宽 (s)
    float interval;  // 相邻脉冲之间的等待时间 (s)，0 表示连续给定恒力矩
} AxisLitePulseParam_s;

/** @brief 每轴最多预规划的往返档数，所有档位共享两端点。 */
#define AXIS_LITE_JERK_MAX_LEVELS 8

/** @brief 一档静止到静止的运动约束，跑完指定往返次数后在上端点换档。 */
typedef struct
{
    float vmax;      // 速度上限 (rad/s)
    float amax;      // 加速度上限 (rad/s²)
    float jmax;      // jerk 上限 (rad/s³)
    uint16_t cycles; // 上端→下端→上端算一次完整往返，省略或 0 表示一次
} AxisLiteJerkLevel_s;

/** @brief 限 jerk 往返参考，先用首档从实测角走到上端点，再逐档往返，末档结束后循环。 */
typedef struct
{
    float position_min; // 下端点 (rad)，坐标系由 encoder_endpoints 指定
    float position_max; // 上端点 (rad)，须大于下端点
    float hold_s;       // 每端停留时间 (s)
    uint8_t num_levels; // 有效档数，1～AXIS_LITE_JERK_MAX_LEVELS，单档填 1
    AxisLiteJerkLevel_s levels[AXIS_LITE_JERK_MAX_LEVELS]; // 各档独立约束与往返次数，按数组顺序循环
    bool encoder_endpoints; // true 用 state.encoder 规划进场与往返，false 沿用输出侧位置坐标
} AxisLiteJerkParam_s;

/** @brief 组合基准测试。复用 jerk_params 的行程、坐标和档位，正弦频点取 sine_sweep_params。 */
typedef struct
{
    uint16_t step_count; // 单向等分数，先下行再上行，小台阶及转场使用整程末档 V/A/J
    float step_hold_s;   // 每级到位后的参考停留时间 (s)，保持位置闭环
    float sine_start;    // 正弦的静止起点 (rad)，与 JERK 同坐标，每档另一端为 sine_start + 2A
} AxisLiteBenchmarkParam_s;

#ifdef LIB_TRAJ_USED
/** @brief 小台阶只规划一段，转场只规划一段；反向镜像复用，内存不随台阶数量增长。 */
typedef struct
{
    LibTraj_Traj_s step;     // 从 0 到一个台阶高度的轨迹
    LibTraj_Traj_s transfer; // 从 0 到上端与正弦起点之差的轨迹
    uint64_t step_us;        // 单级运动和停留总时长 (μs)
    uint64_t transfer_us;    // 单次转场和端点停留总时长 (μs)
    uint64_t sweep_us;       // 全部正弦档位，包括各档间隔 (μs)
    uint64_t period_us;      // 组合总周期，不含使能后的进场 (μs)
} AxisLiteBenchmarkPlan_s;
#endif

/*============================================
 *              轴参数结构体
 *============================================*/
/** @brief 位置负载表节点：偏置与运动方向无关，库仑幅值替代常量，不与常量相加。 */
typedef struct
{
    float encoder; // 实测机械角 (rad)，严格递增，可非等距
    float bias;    // 扣除世界角重力后的方向无关力矩 (Nm)
    float coulomb; // 非负库仑幅值 (Nm)，正负方向共用
} AxisLiteLoadPoint_s;

/** @brief 只读位置负载表。节点数组在轴实例整个使用期间必须有效；count=0 保留原摩擦模型。 */
typedef struct
{
    const AxisLiteLoadPoint_s *points; // 应用提供的常驻节点数组
    uint16_t count;                    // 非空表至少两个节点，区间外取最近端点
} AxisLiteLoadTable_s;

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
    float gravity_offset;          // 重力相位 (rad)，重力矩 = gravity × cos(实测角 − gravity_offset)
    float feedforward_delay_s;     // 执行器延迟 (s)，只提前惯量和摩擦前馈，0 不提前
    AxisLiteLoadTable_s load_table; // 可选：按实测编码器角插值位置偏置与库仑幅值，随 F 生效
    // 调试参数
    float gravity_ff;  // 重力前馈
    float inertia_ff;  // 惯量前馈
    float friction_ff; // 摩擦前馈，装表时包含方向无关的位置偏置
    float total_ff;    // 总前馈
} AxisLiteParams_s;

/*============================================
 *              扫频参数结构体
 *============================================*/
/** @brief 循环线性扫频力矩；每轮恢复起始频率、振幅和零相位。 */
typedef struct
{
    float start_freq;      // 起始频率 (Hz)
    float end_freq;        // 结束频率 (Hz)
    float amplitude_start; // 起始力矩振幅 (Nm)
    float amplitude_end;   // 终止力矩振幅 (Nm)，非正时全程使用起始振幅
    float duration;        // 扫频时长 (s)
    float interval;        // 每轮扫频结束后等待时间 (s)，0 表示立即重扫
} ChirpParam_s;

/*============================================
 *              正弦参数结构体
 *============================================*/
/** @brief 连续单频位置正弦。等待结束首拍取实测角 p0，按 p0 + A(1 − cos(ωt)) 运动。 */
typedef struct
{
    float freq;      // 频率 (Hz)
    float amplitude; // 有符号振幅 (rad)，另一端点为 p0 + 2A
} SineParam_s;

/*============================================
 *              多正弦叠加参数结构体
 *
 * 同时叠加多个频率的力矩，用于频响测试。惯量辨识用 POSITION_SINE_SWEEP 逐档切换位置正弦。
 * 频率自动设为 f_i = i / duration (i=1..num_freqs)，
 * 正交周期 = duration，满足 ∫₀ᵀ sin(2πfᵢt)·sin(2πfⱼt)dt = 0 (i≠j)。
 * 各频点振幅按序号线性插值，首末相等时为等幅叠加。
 *============================================*/
/** @brief 周期性叠加多个正弦力矩；振幅是单个频点的振幅，不是合力矩峰值。 */
typedef struct
{
    float amplitude_start; // 第一频点振幅 (Nm)，只有一个频点时用此值
    float amplitude_end;   // 最后一个频点振幅 (Nm)，可为 0
    float duration;        // 正交周期 (s)，频率为 i / duration (i=1..num_freqs)
    uint8_t num_freqs;     // 正弦波数量
} MultiSineParam_s;

/**
 * @brief 逐档正弦。第 i 档从零相位开始，频率和振幅分别为起始值加 i 倍步进，末档间隔结束后循环。
 * @note TORQUE_SINE_SWEEP 注入 A sin(ωt) 力矩，间隔内撤掉注入。
 *       POSITION_SINE_SWEEP 给定 p0 + A(1 − cos(ωt))，每档须为整数周期，间隔内保持 p0。
 */
typedef struct
{
    float start_freq;      // 首档频率 (Hz)
    float freq_step;       // 每档频率增量 (Hz)，0 表示同频
    float amplitude_start; // 首档振幅，位置用 rad，力矩用 Nm
    float amplitude_step;  // 每档振幅增量，0 表示等幅，负值递减
    float duration;        // 每档正弦持续时间 (s)
    float interval;        // 每档结束后的等待时间 (s)，含末档
    uint8_t num_freqs;     // 总档数，同频变幅时也是振幅档数
} SineSweepParam_s;

/*============================================
 *              匀速摩擦辨识参数结构体
 *
 * 用于 AXIS_LITE_EXC_CV：依次给定 +speeds[0]、-speeds[0]、+speeds[1]、-speeds[1]……
 * 匀速段扣除重力后仍可能有位置负载，需按相同机械角和速率配对正反向数据。
 * - 限位模式 (wrap_mode=0)：在下限 limit_min 与上限 limit_max 之间往返，
 *   到达换向阈值后反向；阈值应留好速度环的减速余量（略小于机械限位）。
 * - wrap 模式 (wrap_mode=1)：正向连续转 turns 圈后反向，再反向连续转 turns 圈，
 *   循环往复；适用于可多圈旋转的关节。
 * 到达换向点后立即反向，速度环会经历一次暂态，辨识时只取稳态段。
 *============================================*/
#define AXIS_LITE_CV_MAX_SPEEDS 16 // 每轴速度表容量，单位为档

/** @brief 多档匀速往返参考，按实测角度或累计圈数换向，最后一档往返完成后回到第一档。 */
typedef struct
{
    float speeds[AXIS_LITE_CV_MAX_SPEEDS]; // 各档输出侧速度幅值 (rad/s)，填正数
    uint8_t num_speeds;                    // 有效档数，1 表示固定一档往返
    float limit_min;                       // 限位模式：反向（负向）换向阈值 (rad，输出侧)
    float limit_max;                       // 限位模式：正向换向阈值 (rad，输出侧)
    float turns;                           // wrap 模式：单方向圈数，<=0 时不换向
    uint8_t wrap_mode;                     // 0=限位模式，1=wrap 模式
    bool encoder_endpoints;                // 限位模式下 true 按 state.encoder 换向，false 按输出侧位置换向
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

/*============================================
 *              合力矩陷波器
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
    float b0;     // 归一化分子常数项，直接作用于当前输入力矩
    float b1;     // 分子一次项，同时作为分母一次项 a1 使用
    float b2;     // 分子二次项
    float a2;     // 分母二次项，分母常数项 a0 已归一化为 1
    float delay1; // 第一级递推状态 (Nm)，本拍加到 b0 × 输入力矩上
    float delay2; // 第二级递推状态 (Nm)，用于更新下一拍的 delay1
    bool enabled; // true：使用陷波器；false：原样输出合力矩
    bool seeded;  // true：已按首拍输入初始化两级状态，失能复位后重新初始化
} AxisNotch_s;

/*============================================
 *              单轴控制运行实例
 *============================================*/
/**
 * @brief 每根轴独立持有的配置副本、激励进度、闭环和滤波器历史。
 * @note 由 AxisPidLiteInit 初始化，AxisPidLiteCalculate 逐拍更新；失能时调用 AxisPidLiteResetFeedback。
 */
typedef struct
{
    uint8_t ff_mask;                   // AxisLiteFeedforward_e 按位或
    AxisLiteExcitation_e excitation;   // 激励源
    AxisPidLiteMode_e loop;            // 闭环类型
    AxisLitePulseParam_s pulse_params; // 周期力矩脉冲
    AxisLiteJerkParam_s jerk_params;   // 限 jerk 往返参数
    AxisLiteBenchmarkParam_s benchmark_params; // 组合激励的台阶和正弦起点
#ifdef LIB_TRAJ_USED
    AxisLiteBenchmarkPlan_s benchmark_plan; // 组合激励的两段附加轨迹与时序
    LibTraj_Traj_s jerk_plan[AXIS_LITE_JERK_MAX_LEVELS]; // 初始化预规划各档单程轨迹，回程镜像复用
    LibTraj_Traj_s jerk_entry;                           // 每次使能后从实际位置到上端点的首段轨迹
    uint64_t jerk_leg_us[AXIS_LITE_JERK_MAX_LEVELS];     // 各档单程时间，含终点停留 (μs)
    uint64_t jerk_period_us;                             // 全部档位总周期，不含首次进场 (μs)
    uint8_t jerk_level_index;                            // 当前参考档号，从 0 开始，预览不改变档号
#endif
    float injection_torque;               // 本拍附加力矩 (Nm)，不计入模型前馈
    AxisLiteParams_s params;              // 轴参数
    AxisNotch_s notch;                    // 合力矩陷波
    ChirpParam_s chirp_params;            // 扫频参数
    SineParam_s sine_params;              // 正弦参数
    MultiSineParam_s multi_sine_params;   // 多正弦叠加参数
    SineSweepParam_s sine_sweep_params;   // 位置或力矩的逐档正弦参数
    FrictionCvParam_s friction_cv_params; // 匀速摩擦辨识参数
    PIDInstance pos_pid;                  // 位置环 PID（串级输出速度，并联输出力矩）
    PIDInstance vel_pid;                  // 速度环 PID（输出 = 力矩）
#ifdef LIB_LQR_USED
    AxisLiteLqr_s lqr; // 单轴 LQR/LQI 状态，仅选择对应闭环时求解增益
#endif
    uint32_t delay_ms;            // 每次使能后的启动等待时间 (ms)，EXTERNAL 不等待
    uint64_t init_time_us;        // 本次使能后首次调用 Calculate 的时间戳 (μs)
    uint64_t position_start_us;   // 正弦与编码器往返激励的实际起始拍 (μs)，从该拍的实测角进场
    uint64_t last_calc_us;        // 上次计算时间戳 (us)，用于自动计算 dt
    uint8_t init_flag;            // init_time_us 初始化标志，0=未初始化
    uint8_t calc_flag;            // last_calc_us 初始化标志，0=首帧 dt=0
    uint8_t pid_seeded;           // 1=已用实际测量值初始化所选闭环的微分历史
    float dt_max;                 // 单帧 dt 上限 (s)，<=0 不钳位
    bool vofa_enable;             // 是否写入固定格式的单轴辨识数据
    uint8_t vofa_base_ch;         // 首个数据通道，后续通道按固定偏移排列
    float base_angle;             // 延时结束时记录的起始角 (rad)
    float cv_position;            // 匀速参考的积分位置 (rad)
    uint8_t cv_speed_index;       // 当前速度档位下标，首次使能和重新使能均从 0 开始
    float friction_cv_dir;        // 匀速辨识当前方向 (+1/-1)，首次进入时置 +1
    float friction_cv_travel;     // wrap 模式本方向累计行程 (rad)
    float friction_cv_last_angle; // 上一拍角度 (rad)，用于展开 wrap 的 ±π 跳变
    uint8_t friction_cv_flag;     // 匀速辨识状态初始化标志，0=未初始化
} AxisPidLiteInstance;

/*============================================
 *              配置结构体
 *============================================*/
/**
 * @brief 传给 AxisPidLiteInit 的单轴配置，ff_mask、excitation、loop 分别选择前馈、激励和闭环。
 * @note 只需填写所选激励的参数。delay_ms 是启动等待时间，params.feedforward_delay_s 是前馈提前量。
 */
typedef struct
{
    uint8_t ff_mask;                      // AxisLiteFeedforward_e 按位或，0 不补偿
    AxisLiteExcitation_e excitation;      // 激励源
    AxisPidLiteMode_e loop;               // 闭环类型
    AxisLitePulseParam_s pulse_params;    // 周期力矩脉冲
    AxisLiteJerkParam_s jerk_params;      // 限 jerk 往返参数
    AxisLiteBenchmarkParam_s benchmark_params; // BENCHMARK 还需配置 jerk_params 和 sine_sweep_params
    uint32_t delay_ms;                    // 除 EXTERNAL 外每次使能后先等待 (ms)，期间仅按掩码补重力
    bool vofa_enable;                     // 是否输出单轴辨识数据
    uint8_t vofa_base_ch;                 // 起始通道，0 按 1 处理，每轴占 AXIS_LITE_VOFA_CHANNELS 个连续通道
    AxisLiteParams_s params;              // 轴参数
    SineParam_s sine_params;              // 正弦参数
    ChirpParam_s chirp_params;            // 扫频参数
    MultiSineParam_s multi_sine_params;   // 多正弦叠加参数
    SineSweepParam_s sine_sweep_params;   // 位置或力矩的逐档正弦参数
    FrictionCvParam_s friction_cv_params; // 匀速摩擦辨识参数

    // 双环 PID 配置（输出限幅/积分限幅/微分滤波/误差归一化等均由 lib_pid 掩码控制）
    PID_Init_Config_s pos_pid; // 位置环：串级输出速度 (rad/s)，并联输出力矩 (Nm)
    PID_Init_Config_s vel_pid; // 速度环：输出为力矩 (Nm)
    AxisLiteLqrConfig_s lqr;   // LQR/LQI：离散周期、Q/R 和积分力矩上限
    float dt_max;              // 单帧 dt 上限 (s)，<=0 不钳位，防止通信中断后积分/微分打尖峰

    // 位置环误差归一化（环绕轴 WRAP 设 2π：误差取最短路径 wrap 到 [-π, π)，边界处不跳变）
    // 置位时会自动写入 pos_pid.error_normalize_range 并开启 PID_ENABLE_ERROR_NORMALIZE
    float error_normalize_range;    // 位置误差归一化范围 (rad)，0=不启用
    uint8_t error_normalize_enable; // 归一化使能
    AxisNotchConfig_s notch;        // 合力矩陷波，默认旁路
} AxisPidLite_Init_Config_s;

#endif // !LIB_AXIS_LITE_DEF_H
