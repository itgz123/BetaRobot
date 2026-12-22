/**
 * @file lib_axis_pid_lite.h
 * @brief 单轴控制接口，支持开环、纯速度环、串级与并联 PID、LQR 和 LQI。
 * @author TRW
 * @date 2026-11-06
 *
 * @note total_ff = gravity * cos(pos - gravity_offset) + torque_bias + inertia * ff_acc + friction(ff_vel)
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

/**
 * @brief 限制电机侧请求力矩，饱和时修正速度 PID 积分或撤回加剧饱和的 LQI 位置积分增量。
 * @param inst 单轴控制实例
 * @param requested AxisPidLiteCalculate 返回的电机侧请求力矩 (Nm)
 * @param motor_limit 电机侧力矩绝对值上限 (Nm)
 * @param backcalc_gain 速度 PID 反算增益 (1/s)，LQI 只做条件积分，不使用此参数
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
 *       B+8:  friction_ff    — 摩擦前馈，不含附加力矩 (Nm)
 *
 *       CH(B+9)~CH(B+10): 闭环输出
 *       B+9:  串级为速度设定值 (rad/s)，并联为位置支路力矩 (Nm)，LQI 为积分力矩 (Nm)，LQR 为 0
 *       B+10: 速度 PID 输出或 LQR/LQI 总反馈力矩 (Nm)，状态反馈包含积分项但不含模型前馈
 *
 *       CH(B+11): setref，App 限幅前的电机侧请求力矩 (Nm)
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

/**
 * @brief 同 AxisPidLiteCalculate，额外叠加本拍的外部模型前馈，不改实例标称参数或闭环增益。
 * @param extra 按 G/J 掩码合入 gravity_ff 和 inertia_ff，在闭环、陷波和减速比换算之前生效。
 * @return 陷波后、App 限幅前的电机侧请求力矩 (Nm)。
 */
float AxisPidLiteCalculateWithFF(AxisPidLiteInstance *inst, const AxisLiteState_s *state, const AxisLiteRef_s *ref, AxisLiteExtraFF_s extra);

#endif // !LIB_AXIS_PID_LITE_H
