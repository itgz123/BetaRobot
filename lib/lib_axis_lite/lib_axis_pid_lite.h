/**
 * @file lib_axis_pid_lite.h
 * @brief 单轴控制接口，支持开环、纯速度环、串级与并联 PID、LQR 和 LQI。
 * @author TRW
 * @date 2026-11-06
 *
 * @note total_ff = gravity * cos(pos - gravity_offset) + inertia * ff_acc + friction(encoder, ff_vel)
 *       装表时 F = bias(encoder) + coulomb(encoder) × tanh(ff_vel / 速度尺度) + 黏性项，表和 encoder 使用同一机械零点。
 *       延迟补偿只提前 ff_acc 和 ff_vel；可选陷波作用于合力矩，不改变 PID 设定值。
 *
 * @note 默认串级（AXIS_PID_LITE_CASCADE）：
 *       vel_set = POS_PID(ref_pos, pos, ref_vel)   // 位置环输出即速度设定值，前馈为设定速度
 *       output  = VEL_PID(vel_set, vel, total_ff)  // 速度环前馈为力矩前馈
 * @note 并联（AXIS_PID_LITE_PARALLEL）：
 *       output = POS_PID(ref_pos, pos, 0) + VEL_PID(ref_vel, vel, 0) + total_ff
 *       两支路只开启 P，pos_pid.kp = 原 kp、vel_pid.kp = 原 kd 时等价于 MIT。
 *       每支路的限幅仅约束自身，不限制相加后的总力矩。dt 由 DWT 测量，首帧为 0，可用 dt_max 钳位。
 * @note LQR / LQI：以实际值减参考值为误差，output = total_ff - K·[位置误差, 速度误差, 位置误差积分]。
 *       LQR 不含第三项；LQI 用配置的标称周期更新积分。加速度仅参与惯量前馈。
 *
 * @note 本文件轻量封装，不依赖 motor：
 *       Calculate 接收 AxisLiteState_s 反馈、计算并返回 setref，由 app 层手动调用 motor.set_ref 设置力矩。
 */

#ifndef LIB_AXIS_PID_LITE_H
#define LIB_AXIS_PID_LITE_H

#include "lib_axis_lite_def.h"

/*============================================
 *              外部接口声明
 *============================================*/

/**
 * @brief 初始化轴控制实例
 * @warning LQR/LQI 仅在此处由惯量、采样周期和 Q/R 迭代求 K，可能耗时数千轮，不能在实时循环中反复初始化。
 * @note 失能只调用 AxisPidLiteResetFeedback，不重算 K。LQR/LQI 实例内部持有指向自身的指针，初始化后不可按值搬移。
 * @param inst 实例指针
 * @param cfg 配置结构体指针（只读）
 * @return 0: 成功, -1: 失败
 */
int8_t AxisPidLiteInit(AxisPidLiteInstance *inst, const AxisPidLite_Init_Config_s *cfg);

/** @brief 失能时清空反馈历史；下次使能重新计时并记录激励起点。 */
void AxisPidLiteResetFeedback(AxisPidLiteInstance *inst);

/** @brief 失能时仅刷新本轴 VOFA 实测反馈，清空参考、力矩和激励记录，不改变控制状态。 */
void AxisPidLiteVofaDisabled(const AxisPidLiteInstance *inst, const AxisLiteState_s *state);

/**
 * @brief 限制电机侧请求力矩，饱和时对速度 PID 或 LQI 做条件积分和反算抗饱和。
 * @param inst 单轴控制实例
 * @param requested AxisPidLiteCalculate 返回的电机侧请求力矩 (Nm)
 * @param motor_limit 电机侧力矩绝对值上限 (Nm)
 * @param backcalc_gain 速度 PID 或 LQI 的反算增益 (1/s)，0 只做条件积分
 * @return 限幅后的电机侧力矩 (Nm)
 */
float AxisPidLiteLimitTorque(AxisPidLiteInstance *inst, float requested, float motor_limit, float backcalc_gain);

/**
 * @brief 计算控制输出，返回 setref 力矩值（不调用 motor.set_ref，由 app 手动设置）
 * @param inst 实例指针
 * @param state 关节反馈指针（位置/速度/力矩，只读），由 app 层从电机读出后填入
 * @param ref 外部运动参考，仅 EXTERNAL 需要；内部激励可传 NULL
 * @return setref 陷波后、App 限幅前的电机侧请求力矩 (Nm)
 * @note 反馈数据坐标系由 app 决定：state 应填与 params.gear_ratio 匹配的电机侧数据，
 *       内部按 angle = angle/gear 换算到输出侧；若 app 直接给输出侧数据请将 gear_ratio 置 1
 * @note setref = 轴侧总力矩 / gear_ratio。串级前馈进入速度环，并联前馈在两个 PID 之外相加。
 * @note vofa_enable 非零时从 vofa_base_ch 连续输出 15 路，起始通道 0 按 1 处理。
 *       +0～2：轴侧位置、速度、反馈力矩；+3～6：当前参考位置、速度、加速度、jerk。
 *       +7～9：重力、惯量、摩擦前馈（含可选位置偏置）；+10：净反馈力矩；+11：注入力矩（均为轴侧 Nm）。
 *       +12：陷波后、限幅前的电机请求力矩；+13：CV/JERK 档号或正弦类频率 (Hz)；+14：激励时间 (s)。
 *       BENCHMARK 的 +13 为整程档号、负的台阶序号或 100 + 正弦频率 (Hz)，进场、转场、正弦间隔为 0。
 *       失能时由 App 调用 AxisPidLiteVofaDisabled 刷新反馈，不执行控制器。
 */
float AxisPidLiteCalculate(AxisPidLiteInstance *inst, const AxisLiteState_s *state, const AxisLiteRef_s *ref);

#endif // !LIB_AXIS_PID_LITE_H
