/** @file lib_axis_lqr_lite.h
 *  @brief 单轴位置反馈：K 的第三项为零时是 LQR，非零时增加位置误差积分成为 LQI。
 */
#ifndef LIB_AXIS_LQR_LITE_H
#define LIB_AXIS_LQR_LITE_H

#include "lib_axis_lite.h"
#include "lib_lqr.h"

/** @brief 离线设计好的单轴反馈配置。运行时只用 K 做状态反馈，不在实时控制任务内根据 Q/R 求解 K。 */
typedef struct
{
    AxisLiteParams_s params; ///< 独立 Init 使用的模型，Bind 已有轴时沿用原轴的模型
    AxisNotchConfig_s notch; ///< 独立 Init 使用的力矩陷波，Bind 不替换原轴滤波器
    float gain[3];           ///< K 依次乘实测减参考的位置误差、速度误差和位置误差积分；u = ff − Kx
    float design_dt;         ///< 离散设计及积分周期 (s)，须与控制周期匹配
    float integral_limit;    ///< 位置误差积分上限 (rad·s)，LQI 必须为正，不是力矩上限
    float wrap_range;        ///< 环绕角周期 (rad)，0 为普通直线误差，Yaw 通常填 2π
} AxisLqrLiteConfig_s;

/** @brief 单轴 LQR/LQI 实例。既可独立持有控制核，也可只为现有轴提供闭环回调，实例须持续有效。 */
typedef struct
{
    AxisLiteInstance axis;                    ///< 仅独立 Init 使用；Bind 时从被绑定轴读取 sample
    AxisLqrLiteConfig_s config;               ///< 存储增益和限幅，feedback 内部持有其地址
    LibLqrInstance_s feedback;                ///< 通用 lib_lqr 的离散状态反馈实例
    float storage[LIB_LQR_RUNTIME_SIZE(1, 1)]; ///< 一个积分状态、一个控制输入所需的工作区，LQI 时 [0] 为积分
    float previous_integral;                  ///< 本拍计算前的积分备份，用于饱和回退
    bool integral_updated;                    ///< 仅实际更新积分的拍允许做抗饱和修正
} AxisLqrLiteInstance;

/** @brief 从模型、陷波和反馈参数建立独立轴，成功后通过 inst->axis 调用通用 Step 和 LimitTorque。 */
bool AxisLqrLiteInit(AxisLqrLiteInstance *inst, const AxisLqrLiteConfig_s *config);
/** @brief 只替换已初始化 axis 的闭环回调并清控制历史；保留其模型和陷波。配置不合法时返回 false。 */
bool AxisLqrLiteBind(AxisLqrLiteInstance *inst, const AxisLqrLiteConfig_s *config, AxisLiteInstance *axis);

#endif
