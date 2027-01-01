/* PC 端整次 Solve 对照。只使用公开 API，同一文件也能编译旧版分配器。 */
#include "lib_chassis_torque_alloc.h"
#include <math.h>
#include <stdio.h>
#include <time.h>

static LibChassisTorqueAllocInstance_s instance;

static int Run(LibChassisTorqueWheelKind_e kind, int limited)
{
    const char *names[] = {"rudder", "omni", "mecanum"};
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocDefaultConfig(&cfg);
    cfg.joint_yaw_weight = 0.5f;
    cfg.use_structured_ipm = cfg.use_sparse_residuals = cfg.prune_redundant_torque_bounds = 1;
    LibChassisTorqueAllocInput_s in = {.power_enable = 1, .power_limit_w = 70};
    for (int i = 0; i < 4; ++i)
    {
        cfg.wheel_kind[i] = kind;
        cfg.x_m[i] = i == 0 || i == 3 ? 0.16f : -0.16f;
        cfg.y_m[i] = i < 2 ? 0.15f : -0.15f;
        cfg.radius_m[i] = 0.05f;
        cfg.torque_max_nm[i] = 3.0f;
        if (kind == LTA_WHEEL_OMNI) cfg.mount_angle_rad[i] = atan2f(cfg.x_m[i], -cfg.y_m[i]);
        cfg.roller_angle_rad[i] = (i % 2 ? -1.0f : 1.0f) * 0.78539816f;
        in.normal_force_n[i] = 32.0f + (float)i;
        in.k3_w_per_nm2[i] = 0.4f;
        in.k_mech_w_per_n[i] = 0.5f;
        in.feedforward_nm[i] = 0.05f;
        in.steer_angle_rad[i] = 0.2f;
    }
    if (LibChassisTorqueAllocInit(&instance, &cfg) != 0) return 1;
    const int samples = 20000;
    int fallback = 0, fast = 0;
    unsigned iterations = 0;
    double sum = 0;
    clock_t start = clock();
    for (int i = 0; i < samples; ++i)
    {
        LibChassisTorqueAllocOutput_s out;
        in.wrench_fx_n = (limited ? 150.0f : 12.0f) + (float)(i % 11);
        in.wrench_fy_n = (float)(i % 17 - 8);
        in.wrench_mz_nm = (float)(i % 23 - 11) * 0.2f;
        if (LibChassisTorqueAllocSolve(&instance, &in, &out) != 0 || !out.valid) return 1;
        fallback += !out.converged;
        fast += out.min_norm_fast_path;
        iterations += out.iterations[0];
        sum += out.k_xy;
    }
    double us = (double)(clock() - start) * 1e6 / CLOCKS_PER_SEC / samples;
    printf("%-7s %-3s %.3f us  it=%.2f  fast=%d  fallback=%d  mean_kxy=%.6f\n",
           names[kind], limited ? "IPM" : "min", us, (double)iterations / samples, fast, fallback, sum / samples);
    return 0;
}

int main(void)
{
    if (LTA_WHEEL_NUM != 4) return 1;
    printf("instance=%zu bytes\n", sizeof(instance));
    for (int kind = 0; kind <= LTA_WHEEL_MECANUM; ++kind)
        for (int limited = 0; limited <= 1; ++limited)
            if (Run((LibChassisTorqueWheelKind_e)kind, limited)) return 1;
    return 0;
}
