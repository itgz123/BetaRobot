/**
 * @file lib_axis_mit_lite.h
 * @brief 轻量级单轴关节控制驱动模块
 * @author TRW
 * @date 2026-06-07
 *
 * @note 控制算法: tau = kp*(ref_pos-pos) + kd*(ref_vel-vel) + tau_gravity + tau_friction + tau_inertia
 * @note 开发阶段:
 *       step1: 固定力矩，计算重力矩，确定控制和反馈方向
 *       step2: 重力基础上添加多频率正弦波（变频），辨识惯量、摩擦，校准重力
 *       step3: 固定频率正弦波位置设定值，kp,kd设置为0，检查辨识效果
 *       step4: 先调kd，再调kp，需要抗外界干扰（kp不能单独非零）
 *       step5: 正常控制
 * @note 这个文件轻量封装，不依赖 motor：AxisMitLiteCalculate 接收 AxisLiteState_s 反馈、计算并返回 setref，
 *       由 app 层手动调用 motor.set_ref 设置力矩
 * @note lib_axis_lite 下的辨识脚本可以辨识参数
 */

#ifndef LIB_AXIS_MIT_LITE_H
#define LIB_AXIS_MIT_LITE_H

#include "lib_mit.h"
#include "lib_axis_lite_def.h"
#include <stdint.h>
#include "app_cfg.h"

/*============================================
 *              实例结构体
 *============================================*/
typedef struct
{
    AxisLiteStage_e stage;                // 控制阶段
    AxisLiteParams_s params;              // 轴参数
    ChirpParam_s chirp_params;            // 扫频参数
    SineParam_s sine_params;              // 正弦参数
    MultiSineParam_s multi_sine_params;   // 多正弦叠加参数
    SineSweepParam_s sine_sweep_params;   // 多正弦扫频（逐频点单音）参数
    FrictionCvParam_s friction_cv_params; // 匀速摩擦辨识参数
    MITInstance mit;                      // MIT控制器实例
    uint32_t delay_ms;                    // 延时时间 (ms)
    uint64_t init_time_us;                // 初始化时间戳 (us)
    uint8_t init_flag;                    // init_time_us 初始化标志，0=未初始化
    uint8_t vofa_enable;                  // VOFA 调试输出使能，1=写 12 通道（多轴实例各自配置不同起始通道）
    uint8_t vofa_base_ch;                 // VOFA 起始通道，占用 base_ch ~ base_ch+11，最小为 1
    float tune_base_angle;                // TUNE 阶段正弦参考基准角度 (rad)，延时结束时记录
    float error_normalize_range;          // 位置误差归一化范围 (rad)，0=不启用
    uint8_t error_normalize_enable;       // 归一化使能
    uint8_t tune_base_flag;               // 基准角度已记录标志，0=未记录
    float friction_cv_dir;                // 匀速辨识当前方向 (+1/-1)，首次进入时置 +1
    float friction_cv_travel;             // wrap 模式本方向累计行程 (rad)
    float friction_cv_last_angle;         // 上一拍角度 (rad)，用于展开 wrap 的 ±π 跳变
    uint8_t friction_cv_flag;             // 匀速辨识状态初始化标志，0=未初始化
} AxisMitLiteInstance;

/*============================================
 *              配置结构体
 *============================================*/
typedef struct
{
    AxisLiteStage_e stage;                // 控制阶段
    uint32_t delay_ms;                    // 延时时间 (ms)
    uint8_t vofa_enable;                  // VOFA 调试输出使能，1=写 12 通道
    uint8_t vofa_base_ch;                 // VOFA 起始通道，占用 base_ch ~ base_ch+11，0 按 1 处理
                                          // 多个轴同时输出时分别设 1、13、25……即可一帧发多轴数据
    AxisLiteParams_s params;              // 轴参数
    SineParam_s sine_params;              // 正弦参数
    ChirpParam_s chirp_params;            // 扫频参数
    MultiSineParam_s multi_sine_params;   // 多正弦叠加参数
    SineSweepParam_s sine_sweep_params;   // 多正弦扫频（逐频点单音）参数
    FrictionCvParam_s friction_cv_params; // 匀速摩擦辨识参数
    // MIT控制器参数
    float kp;                    // 位置增益 (Nm/rad)
    float kd;                    // 速度增益
    float error_normalize_range; // 位置误差归一化范围 (rad)，0=不启用
    // 环绕轴(WRAP)设 2π：误差取最短路径 wrap 到 [-π, π)，边界处不跳变
    // 限幅轴(LIMITED)设 0 或 2π 均可（误差本就在范围内，归一化恒等）
    uint8_t error_normalize_enable; // 归一化使能
} AxisMitLite_Init_Config_s;

/*============================================
 *              外部接口声明
 *============================================*/

/**
 * @brief 初始化轴控制实例
 * @param inst 实例指针
 * @param cfg 配置结构体指针（只读）
 * @return 0: 成功, -1: 失败
 */
int8_t AxisMitLiteInit(AxisMitLiteInstance *inst, const AxisMitLite_Init_Config_s *cfg);

/**
 * @brief 计算控制输出，返回 setref 力矩值（不调用 motor.set_ref，由 app 手动设置）
 * @param inst 实例指针
 * @param state 关节反馈指针（位置/速度/力矩，只读），由 app 层从电机读出后填入
 * @param ref 外部设定值指针（位置/速度/加速度，仅 NORMAL 阶段使用，只读）
 * @return setref 最终发送给电机的力矩值 (Nm)
 * @note 反馈数据坐标系由 app 决定：state 应填与 params.gear_ratio 匹配的电机侧数据，
 *       内部按 angle = angle/gear 换算到输出侧；若 app 直接给输出侧数据请将 gear_ratio 置 1
 * @note setref =（重力前馈 + 惯量前馈 + 摩擦前馈） + （kp * 位置误差 + kd * 速度误差）
 * @note 当实例 vofa_enable 置 1 时，自动设定 12 个 VOFA 调试通道，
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
 *       B+8:  friction_ff    — 摩擦前馈 / chirp (Nm)
 *
 *       CH(B+9)~CH(B+10): MIT 控制器 PD 输出
 *       B+9:  pos_output     — 位置环输出 (Nm)
 *       B+10: speed_output   — 速度环输出 (Nm)
 *
 *       CH(B+11): setref值，最终发送给电机的力矩值 (Nm)
 * @note 超出 VOFA_CHANNELS 的通道由 VofaSetChannel 自动忽略，不会越界写缓冲
 */
float AxisMitLiteCalculate(AxisMitLiteInstance *inst, const AxisLiteState_s *state, const AxisMitLiteRef_s *ref);

#endif // !LIB_AXIS_MIT_LITE_H
