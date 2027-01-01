#include "lib_chassis_torque_alloc.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

/* 同时保留不同几何、轮数、目标和求解路径，检查相互影响。 */
static void Configure(LibChassisTorqueAllocInstance_s *inst, uint8_t count, float radius, float mu, uint8_t sparse)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocDefaultConfig(&cfg);
    cfg.wheel_count = count;
    cfg.joint_yaw_weight = sparse ? 0.4f : 0.7f;
    cfg.joint_force_weight = sparse ? 0.06f : 0.1f;
    cfg.joint_target = sparse ? 1.2f : 1.5f;
    cfg.use_structured_ipm = cfg.use_sparse_residuals = sparse;
    cfg.mu = mu;
    for (int i = 0; i < count; ++i)
    {
        const float phi = 6.2831853f * (float)i / count;
        cfg.x_m[i] = 0.22f * cosf(phi);
        cfg.y_m[i] = 0.17f * sinf(phi);
        cfg.radius_m[i] = radius;
        cfg.torque_max_nm[i] = 10.0f;
    }
    assert(LibChassisTorqueAllocInit(inst, &cfg) == 0);
}

static float Solve(LibChassisTorqueAllocInstance_s *inst, int count, float radius, float mu)
{
    LibChassisTorqueAllocInput_s in = {.wrench_fx_n = 10.0f, .power_enable = 1, .power_limit_w = 100.0f};
    for (int i = 0; i < LTA_WHEEL_NUM; ++i)
    {
        in.normal_force_n[i] = i < count ? 30.0f : 500.0f;
        in.k1_w[i] = i < count ? 1.0f : NAN;
        in.k3_w_per_nm2[i] = 0.1f;
        in.steer_angle_rad[i] = i < count ? 0.0f : NAN;
    }
    LibChassisTorqueAllocOutput_s out;
    assert(!LibChassisTorqueAllocSolve(inst, &in, &out) && out.converged && out.min_norm_fast_path);
    assert(fabsf(out.drive_torque_nm[0] - 10.0f * radius / (float)count) < 1e-4f);
    assert(out.power_model_valid && out.power_constraint_active && out.power_budget_w == 100.0f - (float)count);
    if (count >= 3)
    {
        in.force_weight[0] = 5;
        assert(!LibChassisTorqueAllocSolve(inst, &in, &out) && out.converged && out.redistribution == LTA_REDISTRIBUTION_QR);
        assert(fabsf(out.wrench_fx_n - 10.0f) < 1e-3f && out.radial_force_n[0] < out.radial_force_n[1]);
        in.force_weight[0] = 1;
    }
    in.wrench_fx_n = 80.0f * (float)count;
    assert(!LibChassisTorqueAllocSolve(inst, &in, &out) && out.converged && out.iterations[0] > 0);
    assert(fabsf(out.k_xy - mu * 30.0f / 80.0f) < 0.002f);
    assert(fabsf(out.wrench_fx_n - in.wrench_fx_n * out.k_xy) < 0.01f);
    for (int i = count; i < LTA_WHEEL_NUM; ++i)
        assert(out.drive_torque_nm[i] == 0.0f && out.lateral_force_n[i] == 0.0f);
    return out.k_xy;
}

int main(void)
{
    static LibChassisTorqueAllocInstance_s a, b;
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocDefaultConfig(&cfg);
    LibChassisTorqueAllocInput_s input = {0};
    LibChassisTorqueAllocOutput_s output;
    assert(LibChassisTorqueAllocInit(NULL, &cfg) < 0);
    assert(LibChassisTorqueAllocSolve(NULL, &input, &output) < 0);
    assert(LibChassisTorqueAllocSolve(&a, &input, &output) < 0);
    cfg.wheel_count = LTA_WHEEL_NUM + 1;
    assert(LibChassisTorqueAllocInit(&a, &cfg) < 0);
    cfg.wheel_count = 0;
    assert(LibChassisTorqueAllocInit(&a, &cfg) < 0);
    Configure(&a, LTA_WHEEL_NUM, 0.05f, 1.2f, 1);
    const float reference = Solve(&a, LTA_WHEEL_NUM, 0.05f, 1.2f);
    for (uint8_t count = 1; count <= LTA_WHEEL_NUM; ++count)
    {
        Configure(&b, count, 0.07f, 0.6f, count % 2u);
        assert(Solve(&b, count, 0.07f, 0.6f) < reference);
        assert(Solve(&a, LTA_WHEEL_NUM, 0.05f, 1.2f) == reference);
    }
    printf("allocator instances (capacity %d): PASS\n", LTA_WHEEL_NUM);
}
