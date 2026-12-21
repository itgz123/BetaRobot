/** @file lib_axis_lite.h
 *  @brief PID 与 LQR 共用的单轴控制核。每拍先 Step 求请求，再 LimitTorque 限制最终给定。
 *  @note 电机侧反馈进入，轴内模型与闭环使用输出侧单位，最后返回电机侧力矩。这里不处理 CAN 或使能开关。
 */
#ifndef LIB_AXIS_LITE_H
#define LIB_AXIS_LITE_H

#include "lib_axis_lite_def.h"
#include <stdbool.h>

/** @brief 本拍实际闭环方式。Stage 是实验目的，同一个 Stage 在等待和运行时可能使用不同模式。 */
typedef enum : uint8_t
{
    AXIS_CONTROL_DISABLED, ///< 清空轴控运行状态，无有效力矩请求
    AXIS_CONTROL_TORQUE,   ///< 不闭环，只发允许的模型前馈与力矩注入，不等于电机失能
    AXIS_CONTROL_VELOCITY, ///< 只闭速度环，不用位置误差纠偏
    AXIS_CONTROL_POSITION, ///< 位置跟踪，由绑定的 PID 或 LQR/LQI 计算
} AxisControlMode_e;

/** @brief 一拍控制输入，由 Stage 或调用方构造。可选指针只在本拍 Step 内读取，传 NULL 使用默认值。 */
typedef struct
{
    AxisControlMode_e mode;       ///< 本拍要执行的闭环方式
    AxisLiteRef_s ref;            ///< 当前输出侧参考，供闭环跟踪
    const AxisLiteRef_s *preview; ///< 可选未来参考，只替换摩擦和惯量用的速度/加速度，不提前闭环参考
    const float *gravity_angle;   ///< 可选实际重力角 (rad)，默认取当前输出侧位置
    float injection;              ///< 额外输出侧力矩 (Nm)，在闭环之后、陷波之前相加
    bool gravity_only;            ///< 模型只保留重力和偏置，不关闭闭环与注入
    bool disable_gravity;         ///< 01、02 全程禁用重力和恒定偏置
    bool disable_inertia;         ///< 只去掉惯量项，供 10 精辨识使用
} AxisLiteCommand_s;

/** @brief 最近一拍的控制快照。requested 和 applied 为电机侧命令，其余运动量、力矩分量为输出侧。 */
typedef struct
{
    AxisLiteState_s state;    ///< 除以减速比后的角度/速度，乘以减速比后的反馈力矩
    AxisLiteRef_s ref;        ///< 当前参考，不是前馈预览点
    AxisControlMode_e mode;   ///< 本拍控制模式
    float dt;                 ///< 闭环实际使用的时间步长 (s)，首拍或切模式为 0
    float injection;          ///< 波形额外注入 (Nm)，与模型、反馈分开记录
    float feedback;           ///< 控制器返回值减总前馈 (Nm)，不是电机报告的力矩
    float requested;          ///< Step 后是轴请求，LimitTorque 后更新为含 app 附加项的限幅前总请求 (Nm)
    float applied;            ///< 最终限幅命令 (Nm)，不代表驱动器实测输出
    float stage_motor_limit;  ///< 实验附加的电机力矩上限 (Nm)，0 表示不额外限制
    bool saturated;           ///< 最终限幅是否改变了请求
    bool valid;               ///< 本拍轴控计算成功，不代表实验已离开等待阶段
} AxisLiteSample_s;

/** @brief 闭环接口。替换这一组回调即可切换 PID/LQR，不必复制模型、实验、陷波与限幅代码。 */
typedef struct
{
    void *context; ///< 指向具体控制器实例，由调用方持有
    /** @brief 接收输出侧前馈，返回含前馈的总力矩 (Nm)，不要在外部重复加前馈。 */
    float (*calculate)(void *context, const AxisLiteSample_s *sample, float feedforward);
    /** @brief 复位积分、微分等控制器内部状态，保留增益。 */
    void (*reset)(void *context);
    /** @brief 最终饱和时按输出侧的请求与实际给定修正积分，gain 为反算增益 (1/s)。 */
    void (*track)(void *context, float requested, float applied, float gain);
} AxisLiteController_s;

/** @brief 力矩通道二阶陷波配置，用于抑制已确认的机械共振，不用于滤波编码器反馈。 */
typedef struct
{
    float sample_hz;    ///< 轴控执行频率 (Hz)，不是 VOFA 实际收帧率
    float frequency_hz; ///< 共振中心频率 (Hz)，应小于 sample_hz/2
    float quality;      ///< 品质因数 Q，大于 0，越大阻带越窄
    float depth_db;     ///< 中心衰减量 (dB)，正值表示衰减，0 旁路
} AxisNotchConfig_s;

/** @brief 陷波器每轴独立的系数与延迟状态。初始化计算系数，复位只清延迟，不重新设计滤波器。 */
typedef struct
{
    float b0, b1, b2, a2; ///< 归一化二阶系数，a0=1 且 a1=b1，无需重复存储
    float delay1, delay2; ///< 两个递推状态，不是执行器时延
    bool enabled;         ///< false 时原样通过
} AxisNotch_s;

/** @brief 一根轴的通用运行实例。每个电机独占一份，不能跨轴共享控制器或滤波历史。 */
typedef struct
{
    AxisLiteParams_s *params;        ///< 指向调用方长期持有的模型参数和前馈结果
    AxisLiteController_s controller; ///< 闭环回调及具体实例
    AxisLiteSample_s sample;         ///< 本拍计算和最终限幅结果，供遥测读取
    AxisNotch_s notch;               ///< 力矩陷波器
    float dt_max;                    ///< PID 时间步长上限 (s)，0 不钳位；不同于实验超时保护 max_dt
    bool pending;                    ///< Step 已生成请求，正在等待本拍唯一一次 LimitTorque
} AxisLiteInstance;

/** @brief 校验并绑定参数和控制器，返回是否成功。notch 可为 NULL，params 与回调上下文须持续有效。 */
bool AxisLiteInit(AxisLiteInstance *axis, AxisLiteParams_s *params, AxisLiteController_s controller, float dt_max, const AxisNotchConfig_s *notch);
/** @brief 清控制历史和待发请求；要同时重置实验计时请用 AxisStageReset。 */
void AxisLiteReset(AxisLiteInstance *axis);
/** @brief 输入电机侧反馈和本拍命令，dt_s 单位为秒。成功且 sample.valid 时从 sample.requested 取力矩请求。 */
bool AxisLiteStep(AxisLiteInstance *axis, const AxisLiteState_s *state, const AxisLiteCommand_s *command, float dt_s);
/** @brief 对含 app 附加项的电机侧总请求限幅并处理积分饱和；返回电机侧给定 (Nm)，异常或重复调用返回 0。 */
float AxisLiteLimitTorque(AxisLiteInstance *axis, float requested, float motor_limit, float backcalc_gain);
/** @brief 按实测角和相位偏置 (rad) 计算重力补偿 (Nm)，无需创建轴控实例。 */
float AxisLiteGravity(float angle, float gravity, float gravity_offset, float torque_bias);
/** @brief 按参考速度 (rad/s) 求双向库仑与黏性摩擦补偿 (Nm)。 */
float AxisLiteFriction(const AxisLiteParams_s *params, float speed);
/** @brief 连续线性扫频：按经过时间 (s) 求注入力矩 (Nm)，超出时长返回 0。 */
float AxisLiteChirp(const ChirpParam_s *params, float elapsed);
/** @brief 等幅多正弦同时叠加：以秒为输入，返回周期性合成力矩 (Nm)。 */
float AxisLiteMultiSine(const MultiSineParam_s *params, float elapsed);
/** @brief 逐频单音：以秒为输入，返回当前频点力矩 (Nm)，频点间隔返回 0。 */
float AxisLiteSweep(const SineSweepParam_s *params, float elapsed);

#endif
