#ifndef LIB_MOTOR_DYNAMICS_H
#define LIB_MOTOR_DYNAMICS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 双向库仑 + 分段黏性摩擦。正负方向的系数均填非负幅值。 */
typedef struct
{
    bool calibrated;
    float inertia;                   // kg·m²，与速度、力矩折算到同一轴
    float friction_coulomb_pos;      // N·m
    float friction_coulomb_neg;      // N·m
    float friction_viscous_low_pos;  // B1，N·m·s/rad
    float friction_viscous_low_neg;
    float friction_viscous_high_pos; // B2，高速段完整斜率，N·m·s/rad
    float friction_viscous_high_neg;
    float friction_speed_deadband;   // rad/s，tanh 过零速度尺度
    float friction_break_radps; // 低速段转入高速段的速度幅值
} LibMotorDynamicsConfig_s;

typedef struct
{
    uint32_t max_gap_us; // 反馈最大年龄和最大帧间隔
    uint32_t tau_us;     // 低通时间常数，预热时间为 3 倍 tau
} LibMotorLoadConfig_s;

/* 每根轴单独持有，首次使用清零。 */
typedef struct
{
    uint64_t timestamp_us;
    uint64_t start_us;
    float omega_radps;
    float net_nm;  // 电流反馈折算的轴端力矩减传动摩擦
    float force_n; // 轴端等效外力，含未建模阻力
    bool valid;
} LibMotorLoadObserver_s;

/* 返回补偿力矩 (N·m)。角速度和角加速度单位为 rad/s 和 rad/s²。 */
float LibMotorDynamicsFrictionNm(const LibMotorDynamicsConfig_s *p, float omega_radps);
float LibMotorDynamicsFeedforwardNm(const LibMotorDynamicsConfig_s *p, float omega_radps, float alpha_radps2);

/* 时间戳共用单调微秒时基。drive_nm 为实测轴端驱动力矩，radius_m 为力臂。
 * 未标定、数据无效或陈旧时清空状态。重复样本不推进滤波。 */
void LibMotorDynamicsObserve(LibMotorLoadObserver_s *s, const LibMotorDynamicsConfig_s *p,
                             const LibMotorLoadConfig_s *filter, uint64_t now_us, uint64_t stamp_us,
                             float omega_radps, float drive_nm, float radius_m);

#ifdef __cplusplus
}
#endif
#endif
