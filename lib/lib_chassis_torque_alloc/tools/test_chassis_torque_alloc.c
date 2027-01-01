/**
 * @file test_chassis_torque_alloc.c
 * @brief lib_chassis_torque_alloc 主机端自检
 *
 * 覆盖：
 *   1) 名义工况：k_xy=k_z=1，结果与 lib_chassis 最小范数解一致；
 *   2) 摩擦限制：k_xy<1，摩擦圆/转矩/功率/等式约束满足；
 *   3) 功率限制：目标 k 由 p·F_r² 约束决定；
 *   4) 字典序优先级：先保 k_xy，再在固定 k_xy 下最大 k_z；
 *   5) 零法向力、单轮/双轮可用、全不可用、零需求等退化；
 *   6) 纯横摆、Mz=0、带机械功率线性项的功率约束；
 *   7) 随机工况压力测试。
 *
 * 编译见同目录 test_chassis_torque_alloc.sh。
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "lib_chassis.h"
#include "lib_chassis_torque_alloc.h"

#define TEST_PI 3.14159265358979323846f
#define TEST_RADIUS 0.05025f
#define TEST_MU 0.7f
#define TEST_FMAX 125.5f
#define TEST_TORQUE_MAX (TEST_FMAX * TEST_RADIUS)
#define TEST_HALF 0.1535f
#ifndef TEST_TOL
#define TEST_TOL 1e-4f
#endif
#ifndef TEST_MAX_ITER
#define TEST_MAX_ITER 40u
#endif
#define TEST_JOINT_MAX_ITER 16u
#ifndef TEST_K_MARGIN
#define TEST_K_MARGIN 1e-3f
#endif
#ifndef TEST_K_REL_MARGIN
#define TEST_K_REL_MARGIN 1e-2f
#endif
#ifndef TEST_RANDOM_CASES
#define TEST_RANDOM_CASES 1000
#endif

static LibChassisTorqueAllocInstance_s allocator;
static int g_checks = 0;
static int g_fails = 0;
static LibChassisInstance_s s_lib_chassis;

#define CHECK(cond, msg)                                                     \
    do                                                                       \
    {                                                                        \
        g_checks++;                                                          \
        if (!(cond))                                                         \
        {                                                                    \
            g_fails++;                                                       \
            fprintf(stderr, "FAIL [line %d]: %s\n", __LINE__, (msg));        \
        }                                                                    \
    } while (0)

static void TestBuildChassis(void)
{
    LibChassisConfig_s cfg = {0};
    const float px[4] = {TEST_HALF, -TEST_HALF, -TEST_HALF, TEST_HALF};
    const float py[4] = {TEST_HALF, TEST_HALF, -TEST_HALF, -TEST_HALF};

    cfg.num = 4u;
    for (uint8_t i = 0u; i < 4u; i++)
    {
        cfg.wheel[i].x = px[i];
        cfg.wheel[i].y = py[i];
        cfg.wheel[i].mount_angle = 0.0f;
        cfg.wheel[i].roller_angle = TEST_PI * 0.5f;
        cfg.wheel[i].radius = TEST_RADIUS;
        cfg.wheel[i].kind = LIB_CHASSIS_WHEEL_RUDDER;
    }
    if (LibChassisInit(&s_lib_chassis, &cfg) != 0)
    {
        fprintf(stderr, "FAIL: LibChassisInit\n");
        g_fails++;
    }
}

static void TestConfig(LibChassisTorqueAllocConfig_s *cfg)
{
    LibChassisTorqueAllocDefaultConfig(cfg);
    for (uint8_t i = 0u; i < 4u; i++)
    {
        const float px[4] = {TEST_HALF, -TEST_HALF, -TEST_HALF, TEST_HALF};
        const float py[4] = {TEST_HALF, TEST_HALF, -TEST_HALF, -TEST_HALF};
        cfg->x_m[i] = px[i];
        cfg->y_m[i] = py[i];
        cfg->radius_m[i] = TEST_RADIUS;
        cfg->torque_max_nm[i] = TEST_TORQUE_MAX;
    }
    cfg->mu = TEST_MU;
    cfg->tol = (float)TEST_TOL;
    cfg->k_fix_margin = (float)TEST_K_MARGIN;
    cfg->k_fix_rel_margin = (float)TEST_K_REL_MARGIN;
    cfg->max_iter = (uint16_t)TEST_MAX_ITER;
}

static void TestInput(LibChassisTorqueAllocInput_s *in,
                      const float n[4],
                      float fx,
                      float fy,
                      float mz)
{
    memset(in, 0, sizeof(*in));
    for (uint8_t i = 0u; i < 4u; i++)
    {
        in->steer_angle_rad[i] = 0.0f;
        in->normal_force_n[i] = n[i];
    }
    in->wrench_fx_n = fx;
    in->wrench_fy_n = fy;
    in->wrench_mz_nm = mz;
    in->power_enable = 0u;
    in->power_limit_w = 1.0e9f;
}

static void CheckConstraints(const char *name,
                             const LibChassisTorqueAllocInput_s *in,
                             const LibChassisTorqueAllocOutput_s *out,
                             float eq_tol,
                             float ineq_tol)
{
    const float px[4] = {TEST_HALF, -TEST_HALF, -TEST_HALF, TEST_HALF};
    const float py[4] = {TEST_HALF, TEST_HALF, -TEST_HALF, -TEST_HALF};
    float fx = 0.0f;
    float fy = 0.0f;
    float mz = 0.0f;
    float power = 0.0f;

    for (uint8_t i = 0u; i < 4u; i++)
    {
        const float theta = in->steer_angle_rad[i];
        const float c = cosf(theta);
        const float s = sinf(theta);
        const float fr = out->radial_force_n[i];
        const float ft = out->lateral_force_n[i];
        const float keep = out->redistribution >= 1u && out->redistribution <= 3u ?
                           1.0f - in->feedforward_reduction[i] : 1.0f;
        const float drive = TEST_RADIUS * fr + out->feedforward_scale * in->feedforward_nm[i] * keep;
        CHECK(fabsf(out->wheel_torque_nm[i] - TEST_RADIUS * fr) < 1e-5f, "contact torque");
        CHECK(fabsf(out->drive_torque_nm[i] - drive) < 1e-5f, "drive includes feedforward once");
        fx += fr * c - ft * s;
        fy += fr * s + ft * c;
        mz += px[i] * (fr * s + ft * c) - py[i] * (fr * c - ft * s);
        if ((in->power_enable != 0u) && (out->power_model_valid != 0u))
        {
            const float w = in->omega_radps[i];
            power += in->k1_w[i] + in->k2_w_per_radps2[i] * w * w +
                     in->k4_w_per_radps[i] * w +
                     in->k3_w_per_nm2[i] * drive * drive +
                     in->k_mech_w_per_n[i] * (drive / TEST_RADIUS);
        }
    }

    const float want_fx = out->k_xy * in->wrench_fx_n;
    const float want_fy = out->k_xy * in->wrench_fy_n;
    const float want_mz = out->k_z * in->wrench_mz_nm;
    if (fabsf(fx - want_fx) > eq_tol || fabsf(fy - want_fy) > eq_tol ||
        fabsf(mz - want_mz) > eq_tol)
    {
        fprintf(stderr, "FAIL %-20s eq out=(%.4f,%.4f,%.4f) want=(%.4f,%.4f,%.4f)\n",
                name, (double)fx, (double)fy, (double)mz,
                (double)want_fx, (double)want_fy, (double)want_mz);
        g_fails++;
    }
    g_checks++;

    for (uint8_t i = 0u; i < 4u; i++)
    {
        const float n = (in->normal_force_n[i] > 0.0f) ? in->normal_force_n[i] : 0.0f;
        const float fric = TEST_MU * n * (1.0f - in->friction_reduction[i]);
        const float force = hypotf(out->radial_force_n[i], out->lateral_force_n[i]);
        if (force > fric + ineq_tol)
        {
            fprintf(stderr, "FAIL %-20s wheel %u force %.4f > muN %.4f\n",
                    name, (unsigned)i, (double)force, (double)fric);
            g_fails++;
        }
        if (fabsf(out->drive_torque_nm[i]) > TEST_TORQUE_MAX + ineq_tol)
        {
            fprintf(stderr, "FAIL %-20s wheel %u torque > limit\n", name, (unsigned)i);
            g_fails++;
        }
        if (n <= 0.0f)
        {
            if (hypotf(out->radial_force_n[i], out->lateral_force_n[i]) > ineq_tol)
            {
                fprintf(stderr, "FAIL %-20s wheel %u nonzero force at N=0\n",
                        name, (unsigned)i);
                g_fails++;
            }
        }
    }
    g_checks++;

    if ((in->power_enable != 0u) && (out->power_model_valid != 0u))
    {
        CHECK(fabsf(power - out->power_w) < 1e-3f, "power matches total drive torque");
        if (power > in->power_limit_w + ineq_tol)
        {
            fprintf(stderr, "FAIL %-20s power %.4f > %.4f\n",
                    name, (double)power, (double)in->power_limit_w);
            g_fails++;
        }
    }
    if (out->k_xy < -1.0e-4f || out->k_xy > 1.0f + 1.0e-4f ||
        out->k_z < -1.0e-4f || out->k_z > 1.0f + 1.0e-4f)
    {
        fprintf(stderr, "FAIL %-20s k out of range (%.4f,%.4f)\n",
                name, (double)out->k_xy, (double)out->k_z);
        g_fails++;
    }
    g_checks++;
}

static void TestNominal(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init nominal");
    TestInput(&in, n, 20.0f, 0.0f, 3.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve nominal");
    CHECK(out.valid == 1u && out.converged == 1u, "nominal valid/converged");
    CHECK(fabsf(out.k_xy - 1.0f) < 1e-4f && fabsf(out.k_z - 1.0f) < 1e-4f,
          "nominal kxy=kz=1");
    CHECK(fabsf(out.wrench_fx_n - 20.0f) < 1e-3f &&
              fabsf(out.wrench_fy_n - 0.0f) < 1e-3f &&
              fabsf(out.wrench_mz_nm - 3.0f) < 1e-3f,
          "nominal wrench restored");
    CHECK(out.fallback == (uint8_t)LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_NONE,
          "nominal no fallback");
    CHECK(out.min_norm_fast_path == 1u, "nominal min-norm fast path");

    /* 无约束最小范数应与 lib_chassis 的 (J^+)ᵀW 一致 */
    LibChassisState_s st = {0};
    LibChassisTorque_s mn;
    const vector3_t w = {.x = 20.0f, .y = 0.0f, .z = 3.0f};
    CHECK(LibChassisAllocateTorque(&s_lib_chassis, &st, w, &mn) == 0,
          "lib_chassis min-norm solve");
    for (uint8_t i = 0u; i < 4u; i++)
    {
        CHECK(fabsf(out.wheel_torque_nm[i] - mn.wheel_torque[i]) < 2e-3f,
              "nominal matches min-norm torque");
        CHECK(fabsf(out.lateral_force_n[i] - mn.lateral_force[i]) < 2e-3f,
              "nominal matches min-norm lateral");
    }
    CheckConstraints("nominal", &in, &out, 1e-3f, 1e-3f);
}

static void TestFrictionLimited(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init friction");
    TestInput(&in, n, 200.0f, 0.0f, 0.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve friction");
    CHECK(out.valid == 1u && out.converged == 1u, "friction valid/converged");
    CHECK(out.min_norm_violation_mask == LIB_CHASSIS_TORQUE_ALLOC_VIOL_FRICTION,
          "fast path rejected by friction alone");
    CHECK(out.k_xy > 0.47f && out.k_xy < 0.481f, "friction kxy limited");
    CHECK(fabsf(out.k_z - 1.0f) < 1e-3f, "friction kz=1");
    CheckConstraints("friction", &in, &out, 1e-2f, 2e-2f);
}

static uint64_t s_mock_us;

static uint64_t TestNowUs(void)
{
    return s_mock_us++;
}

static void TestSolveBudget(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s input;
    LibChassisTorqueAllocOutput_s reference;
    LibChassisTorqueAllocOutput_s output;
    const float loads[4] = {34.3f, 34.3f, 34.3f, 34.3f};
    TestConfig(&cfg);
    TestInput(&input, loads, 200.0f, 0.0f, 0.0f);
    input.power_enable = 1u;
    input.power_limit_w = 5.0f;
    for (uint8_t wheel = 0u; wheel < 4u; wheel++)
    {
        input.k3_w_per_nm2[wheel] = 0.004f / (TEST_RADIUS * TEST_RADIUS);
    }
    cfg.retry_stage_max_iter = 12u;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init budget reference");
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &reference) == 0 && reference.converged &&
          reference.retry_count == 0u, "budget reference converges");
    cfg.solve_budget_us = 1u;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) < 0, "time budget requires clock");
    cfg.now_us = TestNowUs;
    cfg.solve_budget_us = 2u;
    const uint8_t fallback[] = {LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_ZERO,
                                LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_STAGE1,
                                LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_STAGE2};
    for (uint8_t stage = 0u; stage < 3u; stage++)
    {
        CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init budget");
        CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0, "budget returns a fallback");
        CHECK(output.budget_stop_stage == stage + 1u && output.converged == 0u &&
              output.fallback == fallback[stage] && output.valid != 0u, "budget keeps last successful stage");
        CHECK(output.iterations[stage] == 0u && output.retry_count == 0u, "no Newton step or retry after cancellation");
        CheckConstraints("budget", &input, &output, input.wrench_fx_n * cfg.tol, 2e-2f);
        cfg.solve_budget_us++;
        CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init mid-stage budget");
        CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.iterations[stage] == 1u &&
              output.budget_stop_stage == stage + 1u && output.fallback == fallback[stage] &&
              output.retry_count == 0u && output.converged == 0u, "cancel after one Newton step");
        CheckConstraints("mid-stage budget", &input, &output, input.wrench_fx_n * cfg.tol, 2e-2f);
        cfg.solve_budget_us--;
        cfg.solve_budget_us += reference.iterations[stage] + 2u;
    }
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init sufficient budget");
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.converged,
          "sufficient budget converges");
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.converged &&
          output.budget_stop_stage == 0u, "budget resets each solve");
    cfg.retry_stage_max_iter = 1u;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init short retries");
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.iterations[1] == 3u &&
          output.retry_count == 2u && output.budget_stop_stage == 0u, "per-attempt limit is not a timeout");
    cfg.solve_budget_us = 1u;
    for (uint8_t wheel = 0u; wheel < 4u; wheel++)
    {
        cfg.torque_max_nm[wheel] = TEST_RADIUS * 25.0f;
    }
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init triple violation");
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.min_norm_violation_mask == 7u,
          "record all three constraint violations");
}

static void TestJoint(uint8_t structured, uint8_t sparse)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s input;
    LibChassisTorqueAllocOutput_s output;
    const float loads[4] = {34.3f, 34.3f, 34.3f, 34.3f};
    TestConfig(&cfg);
    cfg.use_structured_ipm = structured;
    cfg.use_sparse_residuals = sparse;
    cfg.joint_yaw_weight = -1.0f;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) < 0, "reject negative yaw weight");
    cfg.joint_yaw_weight = 0.5f;
    cfg.max_iter = TEST_JOINT_MAX_ITER;
    cfg.now_us = TestNowUs;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init joint objective");
    TestInput(&input, loads, 20.0f, 0.0f, 3.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.min_norm_fast_path &&
          output.converged && output.iterations[0] == 0u && output.ipm_us == 0u, "joint preserves fast path");
    TestInput(&input, loads, 200.0f, 0.0f, 50.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.converged &&
          output.iterations[0] > 0u && output.iterations[1] == 0u && output.iterations[2] == 0u &&
          output.retry_count == 0u && output.ipm_us == 1u, "joint times one solve");
    CHECK(output.k_xy > 0.3f && output.k_xy < 0.48f && output.k_z > 0.05f &&
          output.k_xy_raw == output.k_xy && output.k_z_raw == output.k_z, "joint trades translation for yaw");
    CheckConstraints("joint", &input, &output, 2e-2f, 2e-2f);
    TestInput(&input, loads, 60.0f, 0.0f, 0.0f);
    input.power_enable = 1u;
    input.power_limit_w = 20.0f;
    for (uint8_t wheel = 0u; wheel < 4u; wheel++)
    {
        input.k_mech_w_per_n[wheel] = 1.0f;
    }
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.converged &&
          output.min_norm_violation_mask == LIB_CHASSIS_TORQUE_ALLOC_VIOL_POWER &&
          fabsf(output.k_xy - 1.0f / 3.0f) < 1e-3f && output.k_z > 0.999f, "joint power-only limit");
    CheckConstraints("joint power", &input, &output, 2e-2f, 2e-2f);

    cfg.solve_budget_us = 3u;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init joint cancellation");
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.valid && !output.converged &&
          output.fallback == LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_SCALED && output.budget_stop_stage == 1u &&
          output.iterations[0] == 1u && output.ipm_us == 3u && output.k_xy == output.k_z &&
          fabsf(output.k_xy - 1.0f / 3.0f) < 1e-3f,
          "cancelled joint solve keeps scaled linear power candidate");
    CheckConstraints("scaled linear", &input, &output, 2e-2f, 2e-2f);
    for (uint8_t wheel = 0u; wheel < 4u; wheel++)
    {
        input.k_mech_w_per_n[wheel] = -1.0f;
        input.k3_w_per_nm2[wheel] = 0.2f / (TEST_RADIUS * TEST_RADIUS);
    }
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 &&
          output.fallback == LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_SCALED &&
          fabsf(output.k_xy - (60.0f + sqrtf(18000.0f)) / 360.0f) < 1e-3f,
          "scaled quadratic power with negative linear term");
    CheckConstraints("scaled quadratic", &input, &output, 2e-2f, 2e-2f);
    TestInput(&input, loads, 200.0f, 0.0f, 0.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 &&
          fabsf(output.k_xy - 0.4802f) < 1e-3f, "scaled friction limit");
    CheckConstraints("scaled friction", &input, &output, 2e-2f, 2e-2f);
    cfg.torque_max_nm[0] = TEST_RADIUS * 10.0f;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init joint torque limit");
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 &&
          fabsf(output.k_xy - 0.2f) < 1e-3f && fabsf(output.radial_force_n[0]) <= 10.0f,
          "scaled torque and friction limit");
    const float unloaded[4] = {0.0f};
    TestInput(&input, unloaded, 200.0f, 0.0f, 0.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && !output.converged &&
          output.fallback == LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_ZERO && output.k_xy == 0.0f,
          "no compatible min-norm direction uses zero fallback");
}

static void TestPowerLimited(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init power");
    TestInput(&in, n, 200.0f, 0.0f, 0.0f);
    in.power_enable = 1u;
    in.power_limit_w = 5.0f;
    for (uint8_t i = 0u; i < 4u; i++)
    {
        in.k3_w_per_nm2[i] = 0.004f / (TEST_RADIUS * TEST_RADIUS);
    }
    in.k_mech_w_per_n[0] = 0.0f;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve power");
    CHECK(out.valid == 1u && out.converged == 1u, "power valid/converged");
    CHECK(out.power_constraint_active == 1u, "power active");
    CHECK(out.k_xy > 0.35f && out.k_xy < 0.36f, "power limits kxy");
    CHECK(out.power_w <= 5.0f + 2e-2f, "power within limit");
    CheckConstraints("power", &in, &out, 1e-2f, 2e-2f);

    /* 加机械功率线性项后，同样功率预算下 k_xy 应更小 */
    in.k_mech_w_per_n[0] = 0.05f;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve power+mech");
    CHECK(out.valid == 1u, "power+mech valid");
    CHECK(out.power_w <= 5.0f + 2e-2f, "power+mech within limit");
    CheckConstraints("power+mech", &in, &out, 1e-2f, 2e-2f);
}

static void TestDegenerate(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n_all[4] = {34.3f, 34.3f, 34.3f, 34.3f};
    const float n_zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float n_one[4] = {34.3f, 0.0f, 0.0f, 0.0f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init degenerate");

    /* 全零法向力：所有轮力=0，kxy=0 */
    TestInput(&in, n_zero, 20.0f, 0.0f, 0.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve all-zero N");
    CHECK(out.valid == 1u, "all-zero N valid");
    CHECK(fabsf(out.k_xy) < 1e-4f && fabsf(out.k_z - 1.0f) < 1e-3f,
          "all-zero N kxy=0 kz=1");
    for (uint8_t i = 0u; i < 4u; i++)
    {
        CHECK(fabsf(out.radial_force_n[i]) < 1e-4f &&
                  fabsf(out.lateral_force_n[i]) < 1e-4f,
              "all-zero N forces zero");
    }

    /* 零需求：k 取满，力为 0 */
    TestInput(&in, n_all, 0.0f, 0.0f, 0.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve zero demand");
    CHECK(fabsf(out.k_xy - 1.0f) < 1e-4f && fabsf(out.k_z - 1.0f) < 1e-4f,
          "zero demand k=1");

    /* 单轮可用：无法满足任意 3 维需求，kxy 应被削到 0（或接近 0） */
    TestInput(&in, n_one, 20.0f, 0.0f, 0.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve one wheel");
    CHECK(out.valid == 1u, "one wheel valid");
    CHECK(out.k_xy < 1e-3f, "one wheel kxy~0");
}

static void TestPureYawAndMisc(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init misc");

    /* 纯横摆 */
    TestInput(&in, n, 0.0f, 0.0f, 10.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve pure yaw");
    CHECK(fabsf(out.k_xy - 1.0f) < 1e-3f && fabsf(out.k_z - 1.0f) < 1e-3f,
          "pure yaw k=1");
    CHECK(fabsf(out.wrench_mz_nm - 10.0f) < 2e-2f, "pure yaw moment restored");
    CheckConstraints("pure yaw", &in, &out, 1e-2f, 2e-2f);

    /* 无横摆需求，摩擦限制 */
    TestInput(&in, n, 200.0f, 50.0f, 0.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve zero Mz");
    CHECK(fabsf(out.k_z - 1.0f) < 1e-3f, "zero Mz kz=1");
    CHECK(fabsf(out.wrench_mz_nm) < 2e-2f, "zero Mz moment ~0");
    CheckConstraints("zero Mz", &in, &out, 1e-2f, 2e-2f);

    /* 角度注入：45° 舵角 */
    TestInput(&in, n, 50.0f, 0.0f, 0.0f);
    for (uint8_t i = 0u; i < 4u; i++)
    {
        in.steer_angle_rad[i] = TEST_PI * 0.25f;
    }
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve 45deg");
    CHECK(out.valid == 1u, "45deg valid");
    CheckConstraints("45deg", &in, &out, 1e-2f, 2e-2f);
}

static uint32_t s_rng = 0x12345678u;

static float RandUnit(void)
{
    s_rng ^= s_rng << 13u;
    s_rng ^= s_rng >> 17u;
    s_rng ^= s_rng << 5u;
    return (float)((s_rng >> 8u) & 0xFFFFu) / 65535.0f;
}

static float RandRange(float lo, float hi)
{
    return lo + (hi - lo) * RandUnit();
}

static void TestRedistribution(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s base, out;
    const float loads[4] = {34.3f, 34.3f, 34.3f, 34.3f};
    TestConfig(&cfg);
    cfg.joint_yaw_weight = 0.5f;
    cfg.use_structured_ipm = cfg.prune_redundant_torque_bounds = cfg.use_sparse_residuals = 1u;
    cfg.max_iter = 16u;
    cfg.retry_stage_max_iter = 12u;
    cfg.feedforward_power_fraction = 0.95f;
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg), "init redistribution");
    TestInput(&in, loads, 4, 0, 0);
    in.friction_reduction[0] = in.friction_reduction[2] = 0.95f;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &base) && base.min_norm_fast_path && base.k_xy == 1,
          "small request fits reduced circles");
    CheckConstraints("reduced fast", &in, &base, 1e-3f, 1e-3f);
    in.wrench_fx_n = 70;
    in.power_enable = 1;
    in.power_limit_w = 70;
    in.feedforward_nm[0] = -0.5f;
    in.k3_w_per_nm2[0] = 2.0f;
    in.k_mech_w_per_n[0] = 1.0f;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &base) && base.converged && base.k_xy > 0.7f && base.k_xy < 0.73f,
          "reduced circles constrain baseline");
    in.force_weight[0] = in.force_weight[2] = 10;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.converged && out.k_xy == base.k_xy && out.k_z == base.k_z,
          "weight keeps reduced-circle scales");
    CheckConstraints("reduced weighted", &in, &out, 1e-2f, 1e-2f);
    in.friction_reduction[1] = NAN;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG, "invalid radius reduction");
    in.friction_reduction[1] = 1.1f;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG, "excessive radius reduction");
    TestInput(&in, loads, 22, 11, 0);
    in.power_enable = 1u;
    in.power_limit_w = 70;
    in.feedforward_nm[0] = 0.4f;
    in.k3_w_per_nm2[0] = 2.0f;
    in.k_mech_w_per_n[0] = 1.0f;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &base) && !base.redistribution, "neutral baseline");
    in.force_weight[0] = in.force_weight[2] = 10;
    in.feedforward_reduction[0] = 0.75f;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.redistribution == 1u &&
          out.k_xy == base.k_xy && out.k_z == base.k_z, "weighted QR fixes both scales");
    for (int i = 0; i < 4; ++i)
    {
        const float expected = (i % 2) ? 10.0f : 1.0f;
        CHECK(fabsf(out.radial_force_n[i] - expected) < 1e-4f &&
              fabsf(out.lateral_force_n[i] - 0.5f * expected) < 1e-4f, "shared radial and lateral cost");
    }
    CheckConstraints("weighted QR", &in, &out, 1e-3f, 1e-3f);
    in.wrench_fx_n = 70;
    in.wrench_fy_n = 0;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.redistribution == 2u && out.k_xy == 1 && out.k_z == 1 &&
          fabsf(out.radial_force_n[1] - TEST_MU * loads[1]) < 0.15f, "weighted constrained optimum");
    CheckConstraints("weighted IPM", &in, &out, 1e-2f, 1e-2f);
    cfg.now_us = TestNowUs;
    cfg.solve_budget_us = 1u;
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg) && !LibChassisTorqueAllocSolve(&allocator, &in, &out) &&
          out.budget_stop_stage == 3u && out.redistribution == 3u && out.converged &&
          out.k_xy == 1 && out.k_z == 1, "shared budget preserves baseline with reduced feedforward");
    CheckConstraints("weighted budget", &in, &out, 1e-3f, 1e-3f);
    cfg.solve_budget_us = 0u;
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg), "init paired solves");
    TestInput(&in, loads, 30, 0, 0);
    in.normal_force_n[2] = 0;
    in.force_weight[0] = 10;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.converged && out.radial_force_n[2] == 0.0f &&
          out.lateral_force_n[2] == 0.0f, "unloaded wheel stays zero");
    CheckConstraints("weighted unloaded", &in, &out, 1e-2f, 1e-2f);
    int scaled = 0, counts[5] = {0};
    for (int t = 0; t < TEST_RANDOM_CASES; ++t)
    {
        TestInput(&in, loads, RandRange(-100, 100), RandRange(-60, 60), RandRange(-15, 15));
        in.power_enable = 1u;
        in.power_limit_w = RandRange(10, 90);
        for (int i = 0; i < 4; ++i)
        {
            in.steer_angle_rad[i] = RandRange(-TEST_PI, TEST_PI);
            in.normal_force_n[i] = RandRange(10, 55);
            in.k3_w_per_nm2[i] = 2.0f;
            in.k_mech_w_per_n[i] = RandRange(-3, 3);
            in.feedforward_nm[i] = in.k_mech_w_per_n[i] * 0.1f;
        }
        CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &base), "paired baseline");
        in.force_weight[0] = 10;
        in.feedforward_reduction[0] = 1;
        CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.k_xy == base.k_xy && out.k_z == base.k_z &&
              out.converged == base.converged && out.fallback == base.fallback, "q never changes either scale");
        if (!out.converged) continue;
        scaled += out.k_xy < 0.999f || out.k_z < 0.999f;
        ++counts[out.redistribution];
        CheckConstraints("weighted random", &in, &out, 0.03f, 0.01f);
    }
    CHECK(scaled > 0, "scaled cases covered");
    printf("paired: %d scaled, QR %d IPM %d FF-only %d baseline %d\n", scaled, counts[1], counts[2], counts[3], counts[4]);
}

static void TestRandom(const char *name, float joint_yaw_weight, uint8_t structured, uint8_t prune, uint8_t sparse)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    int fails = 0;
    int nonconv = 0;
    int total = 0;
    int fails_force = 0;
    int fails_torque = 0;
    int fails_power = 0;
    int fails_wrench = 0;

    TestConfig(&cfg);
    cfg.use_structured_ipm = structured;
    cfg.prune_redundant_torque_bounds = prune;
    cfg.use_sparse_residuals = sparse;
    cfg.joint_yaw_weight = joint_yaw_weight;
    if (joint_yaw_weight > 0.0f)
    {
        cfg.max_iter = TEST_JOINT_MAX_ITER;
    }
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init random");

    for (int k = 0; k < (int)TEST_RANDOM_CASES; k++)
    {
        float n[4];
        for (uint8_t i = 0u; i < 4u; i++)
        {
            n[i] = RandRange(0.0f, 60.0f);
            if (RandUnit() < 0.1f)
            {
                n[i] = 0.0f;
            }
        }
        TestInput(&in, n, RandRange(-300.0f, 300.0f),
                  RandRange(-300.0f, 300.0f), RandRange(-150.0f, 150.0f));
        for (uint8_t i = 0u; i < 4u; i++)
        {
            in.steer_angle_rad[i] = RandRange(-TEST_PI, TEST_PI);
        }
        in.power_enable = 1u;
        in.power_limit_w = powf(10.0f, RandRange(-1.0f, 3.0f));
        for (uint8_t i = 0u; i < 4u; i++)
        {
            in.k3_w_per_nm2[i] = RandRange(0.0f, 0.02f);
            in.k_mech_w_per_n[i] = (joint_yaw_weight > 0.0f) ? RandRange(-5.0f, 5.0f) : 0.0f;
        }

        if (LibChassisTorqueAllocSolve(&allocator, &in, &out) != 0)
        {
            fails++;
            continue;
        }
        total++;
        if (joint_yaw_weight > 0.0f)
        {
            CHECK(out.iterations[0] <= TEST_JOINT_MAX_ITER && out.iterations[1] == 0u &&
                  out.iterations[2] == 0u && out.retry_count == 0u, "joint iteration limit");
        }
        if (out.converged == 0u)
        {
            nonconv++;
            if (nonconv <= 5)
            {
                printf("nonconv case %d: fb=%u conv=%u k=(%.4f,%.4f) raw=(%.4f,%.4f) retry=%u it=%u/%u/%u\n", k, (unsigned)out.fallback, (unsigned)out.converged, (double)out.k_xy, (double)out.k_z, (double)out.k_xy_raw, (double)out.k_z_raw, (unsigned)out.retry_count, (unsigned)out.iterations[0], (unsigned)out.iterations[1], (unsigned)out.iterations[2]);
                printf("  N=%.3f %.3f %.3f %.3f W=%.3f %.3f %.3f P=%.4f th=%.3f %.3f %.3f %.3f k3=%.5f %.5f %.5f %.5f\n", (double)n[0], (double)n[1], (double)n[2], (double)n[3], (double)in.wrench_fx_n, (double)in.wrench_fy_n, (double)in.wrench_mz_nm, (double)in.power_limit_w, (double)in.steer_angle_rad[0], (double)in.steer_angle_rad[1], (double)in.steer_angle_rad[2], (double)in.steer_angle_rad[3], (double)in.k3_w_per_nm2[0], (double)in.k3_w_per_nm2[1], (double)in.k3_w_per_nm2[2], (double)in.k3_w_per_nm2[3]);
            }
        }
        for (uint8_t i = 0u; i < 4u; i++)
        {
            const float n_i = (n[i] > 0.0f) ? n[i] : 0.0f;
            const float force = hypotf(out.radial_force_n[i], out.lateral_force_n[i]);
            if (force > TEST_MU * n_i + 2e-2f)
            {
                fails++;
                fails_force++;
                if (fails_force <= 3)
                {
                    printf("rand force fail %d wheel %u: %.4f > %.4f\n", k, (unsigned)i, (double)force, (double)(TEST_MU * n_i));
                }
                break;
            }
            if (fabsf(out.radial_force_n[i] * TEST_RADIUS) > TEST_TORQUE_MAX + 2e-2f)
            {
                fails++;
                fails_torque++;
                break;
            }
        }
        if (out.power_model_valid != 0u)
        {
            if (out.power_w > in.power_limit_w + 5e-2f)
            {
                fails++;
                fails_power++;
                if (fails_power <= 3)
                {
                    printf("rand power fail %d: %.4f > %.4f\n", k, (double)out.power_w, (double)in.power_limit_w);
                }
            }
        }
        if (fabsf(out.wrench_fx_n - out.k_xy * in.wrench_fx_n) > 5e-2f ||
            fabsf(out.wrench_fy_n - out.k_xy * in.wrench_fy_n) > 5e-2f ||
            fabsf(out.wrench_mz_nm - out.k_z * in.wrench_mz_nm) > 5e-2f)
        {
            fails++;
            fails_wrench++;
            if (fails_wrench <= 3)
            {
                printf("rand wrench fail %d: out=(%.3f,%.3f,%.3f) want=(%.3f,%.3f,%.3f) k=(%.4f,%.4f)\n", k,
                       (double)out.wrench_fx_n, (double)out.wrench_fy_n, (double)out.wrench_mz_nm,
                       (double)(out.k_xy * in.wrench_fx_n), (double)(out.k_xy * in.wrench_fy_n), (double)(out.k_z * in.wrench_mz_nm),
                       (double)out.k_xy, (double)out.k_z);
                printf("  fb=%u conv=%u it=%u/%u/%u power=%.6f/%.6f active=%u pmodel=%u masks=%u/%u\n", (unsigned)out.fallback, (unsigned)out.converged, (unsigned)out.iterations[0], (unsigned)out.iterations[1], (unsigned)out.iterations[2], (double)out.power_w, (double)in.power_limit_w, (unsigned)out.power_constraint_active, (unsigned)out.power_model_valid, (unsigned)out.radial_fixed_mask, (unsigned)out.lateral_fixed_mask);
                printf("  input N=%.9g %.9g %.9g %.9g W=%.9g %.9g %.9g P=%.9g th=%.9g %.9g %.9g %.9g k3=%.9g %.9g %.9g %.9g\n",
                       (double)n[0], (double)n[1], (double)n[2], (double)n[3],
                       (double)in.wrench_fx_n, (double)in.wrench_fy_n, (double)in.wrench_mz_nm,
                       (double)in.power_limit_w,
                       (double)in.steer_angle_rad[0], (double)in.steer_angle_rad[1],
                       (double)in.steer_angle_rad[2], (double)in.steer_angle_rad[3],
                       (double)in.k3_w_per_nm2[0], (double)in.k3_w_per_nm2[1],
                       (double)in.k3_w_per_nm2[2], (double)in.k3_w_per_nm2[3]);
            }
        }
    }

    printf("random (%s): %d solved, %d non-converged, %d failures (force %d torque %d power %d wrench %d)\n",
           name, total, nonconv, fails,
           fails_force, fails_torque, fails_power, fails_wrench);
    CHECK(fails == 0, "random stress no failures");
    CHECK(nonconv <= (TEST_RANDOM_CASES / 10), "random stress float fallback <= 10%");
}

static void TestPrunedTorqueBounds(uint8_t sparse)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s input;
    LibChassisTorqueAllocOutput_s output;
    TestConfig(&cfg);
    CHECK(!cfg.prune_redundant_torque_bounds, "torque pruning opt-in");
    cfg.use_structured_ipm = 1u;
    cfg.prune_redundant_torque_bounds = 1u;
    cfg.use_sparse_residuals = sparse;
    cfg.joint_yaw_weight = 0.5f;
    cfg.max_iter = TEST_JOINT_MAX_ITER;
    cfg.torque_max_nm[0] = 14.0f * TEST_RADIUS;
    cfg.torque_max_nm[2] = cfg.torque_max_nm[0];
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init mixed torque limits");
    const float loads[] = {10.0f, 20.0f, 40.0f, 200.0f};
    for (size_t index = 0; index < sizeof(loads) / sizeof(loads[0]); ++index)
    {
        const float normal[4] = {loads[index], 30.0f, loads[index], 30.0f};
        const float limit = fminf(TEST_MU * loads[index], 14.0f);
        for (int sign = -1; sign <= 1; sign += 2)
        {
            const float direction = (float)sign;
            TestInput(&input, normal, direction * 200.0f, 0.0f, 0.0f);
            CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.converged &&
                  !output.min_norm_fast_path, "pruned mixed solve");
            CHECK(fabsf(output.radial_force_n[0] - direction * limit) < 0.02f &&
                  fabsf(output.radial_force_n[2] - direction * limit) < 0.02f, "tighter bound per wheel");
            CheckConstraints("pruned mixed", &input, &output, 2e-2f, 2e-2f);
        }
    }
    cfg.torque_max_nm[0] = 0.0f;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init pruned fixed wheels");
    const float unloaded[4] = {30.0f, 0.0f, 40.0f, 30.0f};
    TestInput(&input, unloaded, 200.0f, 0.0f, 0.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &input, &output) == 0 && output.converged &&
          output.radial_fixed_mask == 3u && output.lateral_fixed_mask == 2u &&
          fabsf(output.radial_force_n[0]) < 1e-3f, "fixed wheels preserved");
    CheckConstraints("pruned fixed", &input, &output, 2e-2f, 2e-2f);
}

static void TestTorqueLimited(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    cfg.torque_max_nm[0] = 0.0f;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init torque-limited");
    TestInput(&in, n, 20.0f, 0.0f, 3.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve torque-limited");
    CHECK(out.valid == 1u, "torque-limited valid");
    CHECK(fabsf(out.radial_force_n[0]) < 1e-3f, "torque-limited wheel radial=0");
    CheckConstraints("torque-limited", &in, &out, 1e-2f, 2e-2f);
}

static void TestFeedforward(uint8_t structured)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float loads[4] = {34.3f, 34.3f, 34.3f, 34.3f};
    TestConfig(&cfg);
    cfg.joint_yaw_weight = 0.5f;
    cfg.max_iter = TEST_JOINT_MAX_ITER;
    cfg.use_structured_ipm = structured;
    cfg.use_sparse_residuals = structured;
    cfg.prune_redundant_torque_bounds = structured;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init drive feedforward");
    TestInput(&in, loads, 0.0f, 0.0f, 0.0f);
    in.power_enable = 1u;
    in.power_limit_w = 70.0f;
    for (int i = 0; i < 4; ++i)
    {
        in.k1_w[i] = 1.0f;
        in.k3_w_per_nm2[i] = 2.0f;
        in.omega_radps[i] = 20.0f;
        in.k_mech_w_per_n[i] = TEST_RADIUS * in.omega_radps[i];
        in.feedforward_nm[i] = 0.4f;
    }
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0 && out.min_norm_fast_path, "zero contact fast path");
    CHECK(fabsf(out.power_w - 37.28f) < 0.001f, "nonzero power at zero wrench");
    CheckConstraints("zero contact", &in, &out, 1e-3f, 1e-3f);
    in.wrench_fx_n = 50.0f;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0 && out.converged && !out.min_norm_fast_path &&
          out.min_norm_violation_mask == LIB_CHASSIS_TORQUE_ALLOC_VIOL_POWER, "feedforward activates power row");
    CHECK(out.k_xy > 0.57f && out.k_xy < 0.60f && fabsf(out.power_w - 70.0f) < 0.02f,
          "IPM handles copper cross term and constant");
    CheckConstraints("shifted power", &in, &out, 0.01f, 0.01f);
    in.power_limit_w = 15.0f;
    in.wrench_fx_n = -40.0f;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0 && out.min_norm_fast_path && out.power_w < 0.0f,
          "braking feasible even when feedforward alone exceeds budget");
    CheckConstraints("braking", &in, &out, 0.01f, 0.01f);
    cfg.feedforward_power_fraction = 0.95f;
    in.wrench_fx_n = 0.0f;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0 && LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0 &&
          out.min_norm_fast_path && out.feedforward_scale > 0.0f && out.feedforward_scale < 1.0f &&
          fabsf(out.power_w - (4.0f + 0.95f * 11.0f)) < 0.001f, "feedforward capped before solving");
    CheckConstraints("capped feedforward", &in, &out, 0.01f, 0.01f);
    in.wrench_fx_n = 50.0f;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0 && out.converged && out.k_xy > 0.0f &&
          out.feedforward_scale < 1.0f && fabsf(out.power_w - 15.0f) < 0.02f, "use remaining budget");
    CheckConstraints("capped power IPM", &in, &out, 0.01f, 0.01f);
    in.power_limit_w = 70.0f;
    cfg.now_us = TestNowUs;
    cfg.solve_budget_us = 1u;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0 && LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0 &&
          out.fallback == LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_SCALED, "scaled power fallback");
    CheckConstraints("scaled power", &in, &out, 0.01f, 0.01f);

    /* μN < 25 N，但加上 5 N 前馈后必须保留力矩盒。反向制动可用更多余量。 */
    cfg.solve_budget_us = 0u;
    for (int i = 0; i < 4; ++i) cfg.torque_max_nm[i] = 25.0f * TEST_RADIUS;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init shifted torque");
    for (int sign = -1; sign <= 1; sign += 2)
    {
        TestInput(&in, loads, (float)sign * 92.0f, 0.0f, 0.0f);
        for (int i = 0; i < 4; ++i) in.feedforward_nm[i] = (float)sign * 5.0f * TEST_RADIUS;
        CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0 && out.converged &&
              out.min_norm_violation_mask == LIB_CHASSIS_TORQUE_ALLOC_VIOL_TORQUE, "shifted torque bound kept");
        CHECK(fabsf(out.k_xy - 80.0f/92.0f) < 0.001f, "asymmetric drive limit");
        CheckConstraints("shifted torque", &in, &out, 0.01f, 0.01f);
        in.wrench_fx_n *= -1.0f;
        CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0 && out.min_norm_fast_path, "opposing torque fits");
        CheckConstraints("opposing torque", &in, &out, 0.01f, 0.01f);
    }
    in.feedforward_nm[0] = NAN;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) < 0 && !out.valid, "NaN feedforward rejected");
}

static void TestPowerZero(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init power-zero");
    TestInput(&in, n, 0.0f, 0.0f, 20.0f);
    in.power_enable = 1u;
    in.power_limit_w = 0.0f;
    for (uint8_t i = 0u; i < 4u; i++)
    {
        in.k3_w_per_nm2[i] = 0.004f / (TEST_RADIUS * TEST_RADIUS);
    }
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve power-zero");
    CHECK(out.valid == 1u && out.converged == 1u, "power-zero valid/converged");
    CHECK(out.power_constraint_active == 1u, "power-zero active");
    for (uint8_t i = 0u; i < 4u; i++)
    {
        CHECK(fabsf(out.radial_force_n[i]) < 5e-3f, "power-zero radial force~0");
    }
    CHECK(out.k_xy > 0.99f, "power-zero kxy=1");
    CHECK(out.k_z > 0.70f && out.k_z < 0.76f, "power-zero yaw limit");
    CheckConstraints("power-zero", &in, &out, 2e-2f, 2e-2f);

    /* 负功率预算：保守地禁止耗功率的径向力，并置诊断位 */
    in.power_limit_w = -1.0f;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve negative power budget");
    CHECK(out.power_budget_negative == 1u, "negative power budget flag");
    CHECK(out.k_z > 0.70f && out.k_z < 0.76f, "negative power budget still lateral yaw");
}

static void TestPriority(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init priority");

    /* 平移已到摩擦极限、同时要求很大横摆：第一优先的 kx 不应为横摆让步 */
    TestInput(&in, n, 200.0f, 0.0f, 50.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve priority translate first");
    CHECK(out.valid == 1u && out.converged == 1u, "priority translate converged");
    CHECK(fabsf(out.k_xy_raw - 0.4802f) < 2e-3f, "priority kxy raw is translation limit");
    CHECK(out.k_xy <= out.k_xy_raw + 1e-4f, "priority final kxy <= raw");
    CHECK(out.k_z_raw < 0.05f, "priority kz only uses leftover");
    CheckConstraints("priority translate", &in, &out, 2e-2f, 2e-2f);

    /* 纯横摆：kxy=1，kz 尽量大 */
    TestInput(&in, n, 0.0f, 0.0f, 30.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve priority pure yaw");
    CHECK(fabsf(out.k_xy_raw - 1.0f) < 1e-3f, "priority pure yaw kxy=1");
    CHECK(fabsf(out.k_z_raw - 0.6950f) < 3e-3f, "priority pure yaw kz limit");
    CheckConstraints("priority yaw", &in, &out, 2e-2f, 2e-2f);
}

static void TestPowerModelInvalid(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init power-invalid");
    TestInput(&in, n, 20.0f, 0.0f, 3.0f);
    in.power_enable = 1u;
    in.power_limit_w = NAN;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) == 0, "solve invalid power model");
    CHECK(out.valid == 1u, "invalid power model still allocates");
    CHECK(out.power_model_valid == 0u && out.power_constraint_active == 0u,
          "invalid power model flags");
}

static void TestInvalid(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in;
    LibChassisTorqueAllocOutput_s out;
    const float n[4] = {34.3f, 34.3f, 34.3f, 34.3f};

    TestConfig(&cfg);
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) == 0, "init invalid");
    TestInput(&in, n, 1.0f, 2.0f, 3.0f);
    CHECK(LibChassisTorqueAllocSolve(&allocator, NULL, &out) < 0, "null input rejected");
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, NULL) < 0, "null output rejected");
    in.wrench_fx_n = NAN;
    CHECK(LibChassisTorqueAllocSolve(&allocator, &in, &out) < 0, "NaN wrench rejected");
}

/* 舵轮朝前，整车纯侧向力只能由四个独立 Ft 提供。检查快路径、IPM 和固定 k 重分配。 */
static void TestRudderLateral(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in = {.normal_force_n = {40, 40, 40, 40}};
    LibChassisTorqueAllocOutput_s out;
    TestConfig(&cfg);
    cfg.joint_yaw_weight = 0.5f;
    cfg.use_structured_ipm = cfg.use_sparse_residuals = 1;
    cfg.prune_redundant_torque_bounds = 1;
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg) && allocator.kxy == 8, "eight independent forces");
    in.wrench_fy_n = 40;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.min_norm_fast_path, "lateral minimum norm");
    for (int i = 0; i < 4; ++i)
        CHECK(fabsf(out.radial_force_n[i]) < 1e-4f && fabsf(out.lateral_force_n[i] - 10) < 1e-4f,
              "each rudder retains lateral force");
    in.force_weight[0] = 4;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.redistribution == LTA_REDISTRIBUTION_QR &&
          out.k_xy == 1 && out.k_z == 1 && out.lateral_force_n[0] < 10 &&
          fabsf(out.wrench_fy_n - 40) < 1e-3f, "weighted independent lateral forces");
    in.force_weight[0] = 0;
    in.wrench_fy_n = 160;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.converged && allocator.ipm.n == 10 &&
          out.lateral_fixed_mask == 0 && fabsf(out.wrench_fy_n - 112) < 0.15f,
          "four rudders retain ten variables under friction saturation");
    for (int i = 0; i < 4; ++i)
        CHECK(fabsf(out.radial_force_n[i]) < 1e-4f && fabsf(out.lateral_force_n[i] - 28) < 0.04f,
              "saturated lateral force");
}

/* 固定轮与 lib_chassis 使用相同的轮面和滚子角。由电机轮矩独立还原广义力。 */
static void TestRollers(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    LibChassisTorqueAllocInput_s in = {0};
    LibChassisTorqueAllocOutput_s out;
    TestConfig(&cfg);
    cfg.joint_yaw_weight = 0.5f;
    cfg.use_structured_ipm = cfg.use_sparse_residuals = 1;
    cfg.prune_redundant_torque_bounds = 1;
    for (int i = 0; i < 4; ++i)
    {
        cfg.wheel_kind[i] = LTA_WHEEL_OMNI;
        in.steer_angle_rad[i] = NAN;
        in.normal_force_n[i] = 40.0f;
    }
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg), "parallel omni init");
    in.wrench_fy_n = 20.0f;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.converged &&
          fabsf(out.k_xy) < 1e-4f && out.wrench_fy_n == 0 && out.lateral_fixed_mask == 15,
          "parallel omni cannot create lateral thrust");

    const vector3_t requests[] = {{.x=20}, {.y=20}, {.z=3}, {.x=12,.y=-9,.z=2}};
    for (int layout = 0; layout < 3; ++layout)
    {
        /* 全向轮切向安装、麦轮 O 型、麦轮 X 型。 */
        LibChassisConfig_s reference = {.num = 4};
        for (int i = 0; i < 4; ++i)
        {
            cfg.wheel_kind[i] = layout ? LTA_WHEEL_MECANUM : LTA_WHEEL_OMNI;
            cfg.mount_angle_rad[i] = layout ? ((layout == 1 && i >= 2) ? TEST_PI : 0.0f) :
                                       atan2f(cfg.x_m[i], -cfg.y_m[i]);
            cfg.roller_angle_rad[i] = layout ? (i % 2 ? -0.25f : 0.25f) * TEST_PI : 0.5f * TEST_PI;
            reference.wheel[i] = (LibChassisWheel_s){.x = cfg.x_m[i], .y = cfg.y_m[i],
                .radius = TEST_RADIUS, .mount_angle = cfg.mount_angle_rad[i],
                .roller_angle = cfg.roller_angle_rad[i],
                .kind = layout ? LIB_CHASSIS_WHEEL_MECANUM : LIB_CHASSIS_WHEEL_OMNI};
        }
        CHECK(!LibChassisInit(&s_lib_chassis, &reference), "fixed wheel reference");
        CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg), "fixed wheel init");
        for (int j = 0; j < 4; ++j)
        {
            LibChassisTorque_s mn;
            LibChassisState_s state = {0};
            in.wrench_fx_n = requests[j].x;
            in.wrench_fy_n = requests[j].y;
            in.wrench_mz_nm = requests[j].z;
            CHECK(!LibChassisAllocateTorque(&s_lib_chassis, &state, requests[j], &mn), "fixed wheel reference solve");
            CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.min_norm_fast_path,
                  "fixed wheel nominal solve");
            for (int i = 0; i < 4; ++i)
            {
                const float ratio = layout ? (i % 2 ? 1.0f : -1.0f) : 0.0f;
                CHECK(fabsf(out.drive_torque_nm[i] - mn.wheel_torque[i]) < 1e-4f, "roller torque vs J");
                CHECK(fabsf(out.lateral_force_n[i] - ratio * out.radial_force_n[i]) < 1e-4f, "roller force direction");
            }
        }
    }

    /* 45° 麦轮纯横移时每轮合力为 sqrt(2) |Fr|。 */
    in.wrench_fx_n = in.wrench_mz_nm = 0;
    in.wrench_fy_n = 160.0f;
    const float fy_max = 4.0f * cfg.mu * 40.0f / sqrtf(2.0f);
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.converged &&
          out.wrench_fy_n <= fy_max + 0.001f && out.wrench_fy_n > 0.998f * fy_max, "mecanum friction bound");
    cfg.tol = 1.0e-6f;
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg) && !LibChassisTorqueAllocSolve(&allocator, &in, &out) &&
          out.converged && fabsf(out.wrench_fy_n - fy_max) < 0.001f, "mecanum friction analytical limit");
    cfg.tol = TEST_TOL;
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg), "restore solver tolerance");
    in.wrench_fy_n = 20.0f;
    in.force_weight[0] = 4.0f;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.redistribution == LTA_REDISTRIBUTION_QR &&
          fabsf(out.wrench_fy_n - 20.0f) < 0.001f && fabsf(out.radial_force_n[0]) < 5.0f, "mecanum weighted QR");
    in.force_weight[0] = 1.0f;
    in.power_enable = 1;
    in.power_limit_w = 10.0f;
    in.wrench_fy_n = 0;
    in.wrench_fx_n = 60.0f;
    for (int i = 0; i < 4; ++i)
    {
        in.k_mech_w_per_n[i] = TEST_RADIUS * 10.0f;
        in.omega_radps[i] = 10.0f;
        in.feedforward_nm[i] = 0.05f;
    }
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.converged &&
          fabsf(out.power_w - 10.0f) < 0.01f && fabsf(out.wrench_fx_n - 0.8f / TEST_RADIUS) < 0.03f,
          "mecanum motor power includes feedforward");
    cfg.roller_angle_rad[0] = 0.0f;
    CHECK(LibChassisTorqueAllocInit(&allocator, &cfg) < 0, "reject singular roller angle");
    cfg.wheel_kind[0] = LTA_WHEEL_OMNI;
    cfg.wheel_kind[1] = LTA_WHEEL_RUDDER;
    cfg.roller_angle_rad[2] = TEST_PI / 3.0f;
    in = (LibChassisTorqueAllocInput_s){.wrench_fx_n = 10, .wrench_fy_n = 4, .wrench_mz_nm = 1,
        .normal_force_n = {30, 30, 30, 0}, .steer_angle_rad = {NAN, 0.3f, NAN, NAN}};
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg) && !LibChassisTorqueAllocSolve(&allocator, &in, &out) &&
          out.min_norm_fast_path && out.lateral_force_n[0] == 0.0f &&
          fabsf(out.lateral_force_n[2] + out.radial_force_n[2] / sqrtf(3.0f)) < 1e-4f &&
          out.radial_force_n[3] == 0.0f && out.lateral_force_n[3] == 0.0f, "mixed contact models");
    in.normal_force_n[3] = 30;
    in.wrench_fx_n = 120;
    in.power_enable = 1;
    in.power_limit_w = 25;
    in.k_mech_w_per_n[0] = 2.0f;
    CHECK(!LibChassisTorqueAllocSolve(&allocator, &in, &out) && out.converged && allocator.ipm.n == 7 &&
          out.power_w < 25.01f && fabsf(out.wrench_fx_n - out.k_xy * 120) < 0.01f &&
          fabsf(out.wrench_fy_n - out.k_xy * 4) < 0.01f, "mixed compact IPM");
    const float kxy = out.k_xy, kz = out.k_z;
    cfg.use_structured_ipm = 0;
    CHECK(!LibChassisTorqueAllocInit(&allocator, &cfg) && !LibChassisTorqueAllocSolve(&allocator, &in, &out) &&
          out.converged && fabsf(out.k_xy - kxy) < 0.001f && fabsf(out.k_z - kz) < 0.001f,
          "mixed dense vs structured");
}

int main(void)
{
    TestBuildChassis();
    TestNominal();
    TestFrictionLimited();
    TestSolveBudget();
    TestJoint(0u, 0u);
    TestJoint(1u, 0u);
    TestJoint(1u, 1u);
    TestPowerLimited();
    TestDegenerate();
    TestPureYawAndMisc();
    TestTorqueLimited();
    TestPrunedTorqueBounds(0u);
    TestPrunedTorqueBounds(1u);
    TestPowerZero();
    TestFeedforward(0u);
    TestFeedforward(1u);
    TestPriority();
    TestPowerModelInvalid();
    TestRandom("priority", 0.0f, 0u, 0u, 0u);
    const uint32_t joint_seed = s_rng;
    TestRandom("joint", 0.5f, 0u, 0u, 0u);
    s_rng = joint_seed;
    TestRandom("structured", 0.5f, 1u, 0u, 0u);
    s_rng = joint_seed;
    TestRandom("pruned", 0.5f, 1u, 1u, 0u);
    s_rng = joint_seed;
    TestRandom("sparse", 0.5f, 1u, 1u, 1u);
    TestRedistribution();
    TestInvalid();
    TestRudderLateral();
    TestRollers();

    printf("lib_chassis_torque_alloc_test: %d checks, %d failures\n", g_checks, g_fails);
    return (g_fails == 0) ? 0 : 1;
}
