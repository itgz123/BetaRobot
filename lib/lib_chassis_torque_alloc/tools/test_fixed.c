/* 固定轮专用容量。用四个同向全向轮和四麦轮验证等价变换。 */
#include "lib_chassis_torque_alloc.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static LibChassisTorqueAllocInstance_s ws;

int main(void)
{
    static_assert(LTA_VAR_NUM == 6 && LTA_MAX_INEQ == 13);
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocDefaultConfig(&cfg);
    cfg.mu = 1.0f;
    cfg.tol = 1.0e-5f;
    LibChassisTorqueAllocInput_s in = {0};
    LibChassisTorqueAllocOutput_s out;
    for (int i = 0; i < 4; ++i)
    {
        cfg.x_m[i] = i == 0 || i == 3 ? 0.2f : -0.2f;
        cfg.y_m[i] = i < 2 ? 0.2f : -0.2f;
        cfg.radius_m[i] = 0.05f;
        cfg.torque_max_nm[i] = 1.0f;
        cfg.wheel_kind[i] = LTA_WHEEL_OMNI;
        cfg.roller_angle_rad[i] = (i % 2 ? -1.0f : 1.0f) * 0.523598776f;
        in.steer_angle_rad[i] = NAN;
        in.normal_force_n[i] = 50.0f;
        in.feedforward_nm[i] = 0.25f;
        in.k3_w_per_nm2[i] = 1.0f;
    }
    cfg.wheel_kind[3] = LTA_WHEEL_RUDDER;
    assert(LibChassisTorqueAllocInit(&ws, &cfg) < 0);
    for (int kind = LTA_WHEEL_OMNI; kind <= LTA_WHEEL_MECANUM; ++kind)
    {
        for (int i = 0; i < 4; ++i) cfg.wheel_kind[i] = (LibChassisTorqueWheelKind_e)kind;
        for (int mode = 0; mode < 4; ++mode)
        {
            cfg.joint_yaw_weight = mode ? 0.5f : 0.0f;
            cfg.use_structured_ipm = mode >= 2;
            cfg.use_sparse_residuals = mode == 3;
            assert(!LibChassisTorqueAllocInit(&ws, &cfg));
            for (int sign = -1; sign <= 1; sign += 2)
            {
                in.wrench_fx_n = 140.0f * (float)sign;
                in.power_enable = 0;
                assert(!LibChassisTorqueAllocSolve(&ws, &in, &out) && out.converged);
                assert(ws.ipm.n == 6 && ws.ineq_num == 12);
                /* 20 N 轮矩上限，正向前馈 5 N。麦轮合力上限折成 25 N 轮向力。 */
                const float limit = sign > 0 ? 60.0f : -100.0f;
                const float actual = mode ? out.wrench_fx_n : in.wrench_fx_n * out.k_xy_raw;
                assert(fabsf(actual - limit) < 0.03f);
                for (int i = 0; i < 4; ++i)
                {
                    assert(fabsf(out.drive_torque_nm[i]) < 1.0001f);
                    assert(out.friction_utilization[i] < 1.0001f);
                }
            }
            in.power_enable = 1;
            in.power_limit_w = 1.0f;
            in.wrench_fx_n = 90.0f;
            assert(!LibChassisTorqueAllocSolve(&ws, &in, &out) && out.converged);
            assert(ws.ineq_num == 13 && fabsf(in.wrench_fx_n * out.k_xy_raw - 20.0f) < 0.03f);
            assert(out.power_w <= 1.0001f);
        }
    }
    printf("fixed wheel capacity: PASS (%zu bytes)\n", sizeof(ws));
}
