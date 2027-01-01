#include "lib_motor_dynamics.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    LibMotorDynamicsConfig_s p = {.calibrated = true, .inertia = 0.02f,
        .friction_coulomb_pos = 0.2f, .friction_coulomb_neg = 0.1f,
        .friction_viscous_low_pos = 0.01f, .friction_viscous_high_pos = 0.005f,
        .friction_viscous_low_neg = 0.02f, .friction_viscous_high_neg = 0.01f,
        .friction_speed_deadband = 0.1f, .friction_break_radps = 10.0f};
    assert(fabsf(LibMotorDynamicsFrictionNm(&p, -20) + 0.4f) < 1e-6f);
    assert(fabsf(LibMotorDynamicsFeedforwardNm(&p, 20, 10) - 0.55f) < 1e-6f);
    LibMotorLoadObserver_s state = {0};
    LibMotorLoadObserver_s other = {0};
    LibMotorDynamicsConfig_s second = p;
    second.inertia = 0.04f;
    second.friction_coulomb_pos = 0.5f;
    const LibMotorLoadConfig_s filter = {.tau_us = 10000, .max_gap_us = 15000};
    for (uint64_t t = 1000; t <= 201000; t += 2000)
    {
        const float omega = 10.0f + 1e-5f * (float)t;
        const float drive = LibMotorDynamicsFeedforwardNm(&p, omega, 10) + 1.0f;
        LibMotorDynamicsObserve(&state, &p, &filter, t, t, omega, drive, 0.1f);
        assert(state.valid == (t >= 31000));
        const float second_drive = LibMotorDynamicsFeedforwardNm(&second, omega, 10) - 1.0f;
        LibMotorDynamicsObserve(&other, &second, &filter, t, t, omega, second_drive, 0.05f);
    }
    assert(fabsf(state.force_n - 10.0f) < 1e-3f);
    const float saved = state.force_n;
    LibMotorDynamicsObserve(&state, &p, &filter, 202000, 201000, 0, 0, 0.1f);
    assert(state.force_n == saved);
    LibMotorDynamicsObserve(&state, &p, &filter, 230000, 201000, 0, 0, 0.1f);
    assert(!state.valid && !state.timestamp_us);
    assert(other.valid && fabsf(other.force_n + 20.0f) < 1e-3f);
    p.calibrated = false;
    assert(LibMotorDynamicsFeedforwardNm(&p, 20, 10) == 0.0f);
    puts("motor dynamics: PASS");
}
