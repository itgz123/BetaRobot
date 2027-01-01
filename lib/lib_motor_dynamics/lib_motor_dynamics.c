#include "lib_motor_dynamics.h"
#include <math.h>

float LibMotorDynamicsFrictionNm(const LibMotorDynamicsConfig_s *p, float omega_radps)
{
    if (!p || !p->calibrated || !(p->friction_speed_deadband > 0.0f) || !(p->friction_break_radps > 0.0f))
        return 0.0f;
    const bool forward = omega_radps > 0.0f;
    const float fc = forward ? p->friction_coulomb_pos : p->friction_coulomb_neg;
    const float b1 = forward ? p->friction_viscous_low_pos : p->friction_viscous_low_neg;
    const float b2 = forward ? p->friction_viscous_high_pos : p->friction_viscous_high_neg;
    /* 低速段累积到分段点，高速段只对超出部分计入 B2，保证正反向均连续。 */
    const float low = fminf(fmaxf(omega_radps, -p->friction_break_radps), p->friction_break_radps);
    return fc * tanhf(omega_radps / p->friction_speed_deadband) + b1 * low + b2 * (omega_radps - low);
}

float LibMotorDynamicsFeedforwardNm(const LibMotorDynamicsConfig_s *p, float omega_radps, float alpha_radps2)
{
    if (!p || !p->calibrated)
        return 0.0f;
    return LibMotorDynamicsFrictionNm(p, omega_radps) + p->inertia * alpha_radps2;
}

void LibMotorDynamicsObserve(LibMotorLoadObserver_s *s, const LibMotorDynamicsConfig_s *p,
                             const LibMotorLoadConfig_s *filter, uint64_t now_us, uint64_t stamp_us,
                             float omega_radps, float drive_nm, float radius_m)
{
    if (!s)
        return;
    if (!p || !filter || !filter->tau_us || !filter->max_gap_us ||
        stamp_us == 0u || stamp_us > now_us || now_us - stamp_us > filter->max_gap_us ||
        !isfinite(omega_radps) || !isfinite(drive_nm) || !isfinite(radius_m) || !(radius_m > 0.0f) ||
        !p->calibrated)
    {
        *s = (LibMotorLoadObserver_s){0};
        return;
    }
    if (stamp_us == s->timestamp_us)
        return; // 未收到新 CAN 帧，不重复积分

    const float net_nm = drive_nm - LibMotorDynamicsFrictionNm(p, omega_radps);
    if (s->timestamp_us == 0u || stamp_us < s->timestamp_us || stamp_us - s->timestamp_us > filter->max_gap_us)
    {
        *s = (LibMotorLoadObserver_s){.timestamp_us = stamp_us, .start_us = stamp_us,
                                  .omega_radps = omega_radps, .net_nm = net_nm};
        return;
    }

    /* R·∫F dt = ∫(τ电机 - τ传动) dt - J·Δω。梯形积分后与一阶低通合并，
     * 不单独差分轮速求加速度，电流与角动量使用同一反馈时间窗。 */
    const float dt = (float)(stamp_us - s->timestamp_us) * 1e-6f;
    const float tau = (float)filter->tau_us * 1e-6f;
    const float impulse = 0.5f * (net_nm + s->net_nm) * dt -
                          p->inertia * (omega_radps - s->omega_radps);
    s->force_n = (tau * s->force_n + impulse / radius_m) / (tau + dt);
    s->valid = stamp_us - s->start_us >= 3ull * filter->tau_us;
    s->timestamp_us = stamp_us;
    s->omega_radps = omega_radps;
    s->net_nm = net_nm;
}
