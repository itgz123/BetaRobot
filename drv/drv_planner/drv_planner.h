/**
 * @file drv_planner.h
 * @brief 单轴运动规划器驱动
 * @author TRW
 * @date 2026-08-22
 *
 * @note 输入目标指令（-1~1，如 dbus 遥控器摇杆通道值），内部按 max_speed 缩放为目标速度，
 *       输出设定位置/设定速度/设定加速度，供 AxisPidLiteCalculate 等控制器使用。
 * @note 位置模式与电机驱动 MotorPositionMode_e 对应（限幅/环绕/连续），
 *       位置限幅、最大速度、最大加速度在初始化时写入。
 * @note 加速度设定 = 当前加速度 + acc_error_gain*(设定速度 - 当前速度)，并限幅到 ±max_acc；
 *       旧实现用 (设定速度 - 当前速度)/dt（500 Hz 下等效 500 1/s），会把实测速度的
 *       量化/测速噪声放大成 ±max_acc 的加速度前馈，再经 J·a 反作用于轴形成自激极限环；
 *       现改为有限增益，默认 PLANNER_ACC_ERROR_GAIN_DEFAULT（20 1/s）。
 *       位置设定为**内部开环累加**：ref_position += 设定速度*dt，再按位置模式处理
 *       （限幅/归一化/不限幅），处理结果写回累加器。位置设定不读反馈位置：外力
 *       （重力/手推/底盘甩）只体现为下游位置环的误差，指令不变时目标不变，松手后回到原目标。
 * @note 失能（stop）期间、以及视觉控制交还通道源时，调用方置 PlannerInput_s::seed=1，
 *       用当前反馈位置重置累加器，保证使能/接管瞬间目标不突变。
 */

#ifndef __DRV_PLANNER_H
#define __DRV_PLANNER_H

#include "lib_planner.h"

typedef uint8_t PlannerPositionMode_e;
typedef LibPlannerConfig_s Planner_Init_Config_s;
typedef LibPlannerInput_s PlannerInput_s;
typedef LibPlannerOutput_s PlannerOutput_s;
typedef LibPlannerInstance_s PlannerInstance;

#define PLANNER_POS_LIMITED LIB_PLANNER_POS_LIMITED
#define PLANNER_POS_WRAP LIB_PLANNER_POS_WRAP
#define PLANNER_POS_CONTINUOUS LIB_PLANNER_POS_CONTINUOUS

/*============================================
 *              外部接口声明
 *============================================*/

/**
 * @brief 初始化规划器实例
 * @param inst 实例指针
 * @param cfg 配置结构体指针（位置限幅/位置模式/最大加速度/最大速度，只读）
 * @return 0: 成功, -1: 失败
 */
int8_t PlannerInit(PlannerInstance *inst, const Planner_Init_Config_s *cfg);

/**
 * @brief 计算设定值（开环位置累加 + 速度/加速度前馈）
 * @param inst 实例指针
 * @param in 输入结构体指针（当前位置/速度/加速度 + 目标速度 + 播种标志，只读）
 * @param out 输出结构体指针（设定位置/速度/加速度）
 * @note 设定速度 = clamp(target_cmd × max_speed, ±max_speed)，作为"设定速度"输出不变。
 * @note 设定位置 = 内部累加器 += 设定速度×dt，再按位置模式处理并写回累加器：
 *       LIMITED 写回限幅值（防积分饱和），WRAP 写回归一化值（防多圈发散/精度丢失）。
 * @note LIMITED 模式下若位置已到限位且设定速度仍指向界外，本拍输出的设定速度与设定加速度
 *       会被清零（避免执行层持续顶着机械限位）；速度符号一反转立即恢复正常输出。
 *       不读 current_position 做外推；仅当 in->seed=1 或 position_valid=0（首次调用）时，
 *       用 current_position 重置累加器。
 * @note 相邻两次调用间隔超过 PLANNER_DT_MAX_S（50ms，见 lib_planner.c）时，本次积分按该值
 *       截断，避免任务被拖长导致目标跳变。
 */
void PlannerCalculate(PlannerInstance *inst, const PlannerInput_s *in, PlannerOutput_s *out);

#endif // !__DRV_PLANNER_H
