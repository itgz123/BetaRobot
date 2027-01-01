#include "lib_motor_power.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

LIB_MOTOR_POWER_INSTANCE_DEF(first);
LIB_MOTOR_POWER_INSTANCE_DEF(second);

int main(void)
{
    LibMotorPowerConfig_s cfg = {
        .kt_init_nm_per_a = 0.02f, .k1_init_w_per_radps = 0.01f, .k2_init_w_per_a2 = 0.10f,
        .kt_scale_nm_per_a = 0.02f, .k1_scale_w_per_radps = 0.01f, .k2_scale_w_per_a2 = 0.10f,
        .k3_idle_w = 4.0f,
        .lambda = 0.999f, .p_init = 100.0f, .p_min = 1.0e-9f, .p_max = 1.0e6f,
        .param_min = 0.0f, .param_max = 10.0f, .innovation_limit_w = 0.0f, .update_enable = 1u,
    };
    assert(LibMotorPowerInit(&first, &cfg) == 0);
    assert(LibMotorPowerInit(&second, &cfg) == 0);
    float current[] = {2, -1, 1}, speed[] = {100, 100, -50};
    LibMotorPowerInput_s in = {.count = 3, .current_a = current, .speed_radps = speed, .power_meas_w = 7.0f};
    LibMotorPowerOutput_s out;
    LibMotorPowerUpdate(&first, &in, &out);
    assert(out.valid && !out.updated && fabsf(out.predicted_power_w - 8.1f) < 1e-5f);
    in.valid = 1;
    LibMotorPowerUpdate(&first, &in, &out);
    assert(out.updated && out.update_count == 1 && fabsf(out.predicted_power_w - 7.0f) < 0.01f);
    in.valid = 0;
    in.count = 1;
    LibMotorPowerUpdate(&second, &in, &out);
    assert(out.update_count == 0 && fabsf(out.predicted_power_w - 9.4f) < 1e-5f);
    LibMotorPowerSetK3(&first, 1.0f);
    LibMotorPowerReset(&first);
    LibMotorPowerUpdate(&first, &in, &out);
    assert(out.update_count == 0 && fabsf(out.predicted_power_w - 6.4f) < 1e-5f);
    current[0] = NAN;
    LibMotorPowerUpdate(&first, &in, &out);
    assert(!out.valid && !out.updated && out.k3_idle_w == 1.0f);
    cfg.kt_scale_nm_per_a = 0;
    assert(LibMotorPowerInit(&first, &cfg) != 0);
    puts("motor power: PASS");
}
