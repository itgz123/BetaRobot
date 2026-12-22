/**
 * @file lib_gimbal.h
 * @brief 双轴云台前馈接口，不持有控制器或电机实例。
 */
#ifndef LIB_GIMBAL_H
#define LIB_GIMBAL_H

#include "lib_gimbal_def.h"

/**
 * @brief 由同一拍实测姿态和角速度计算双轴前馈增量，无历史状态。
 * @param params 两轴正交相交、Pitch 零位主轴对齐的刚体模型参数。
 * @param state 基座姿态、基座绝对轴向角速度和 Pitch 相对运动。
 * @return 两轴各自需要施加的补偿；变惯量由 Axis Lite 乘实际选用的参考加速度。
 * @note 只建模绕 Yaw 轴的旋转耦合和倾斜重力，不含底盘平动、横滚俯仰动态或交叉惯量。
 */
LibGimbalFF_s LibGimbalFeedforward(const LibGimbalParams_s *params, const LibGimbalState_s *state);

#endif
