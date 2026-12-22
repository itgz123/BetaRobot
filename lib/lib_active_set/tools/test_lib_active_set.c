#include "lib_active_set.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static LibActiveSetWorkspace_s workspace;
static LibActiveSetConfig_s config;
static LibActiveSetResult_s result;
static float solution[LIB_ACTIVE_SET_MAX_VAR];

static void Solve(const LibActiveSetProblem_s *problem)
{
    const LibActiveSetStatus_e status = LibActiveSetSolve(&workspace, &config, problem, solution, &result);
    if (status != LIB_ACTIVE_SET_OK)
    {
        fprintf(stderr, "status=%d iter=%u cuts=%u drops=%u violation=%g stationarity=%g\n",
                status, result.iterations, result.cuts, result.drops,
                (double)result.max_violation, (double)result.stationarity);
    }
    assert(status == LIB_ACTIVE_SET_OK);
    assert(result.max_violation <= config.tol && result.stationarity <= config.tol);
}

static void TestLinearRows(void)
{
    LibActiveSetProblem_s problem = {.n = 2, .diagonal = {2, 1}, .linear = {-6, -2}};
    Solve(&problem);
    assert(fabsf(solution[0] - 3) < config.tol && fabsf(solution[1] - 2) < config.tol);
    const LibActiveSetAffine_s eq[] = {{{1, 1}, -2}, {{-2, -2}, 4}};
    problem.eq = eq;
    problem.meq = 2;
    Solve(&problem);
    assert(fabsf(solution[0] - 2) < config.tol && fabsf(solution[1]) < config.tol);
    const LibActiveSetAffine_s bounds[] = {{{10, 0}, -15}, {{1, 0}, -1}, {{0, -1}, 0}};
    problem.mineq = 3;
    problem.ineq = bounds;
    Solve(&problem);
    assert(result.drops == 1 && result.active == 1);
    assert(fabsf(solution[0] - 1) < config.tol && fabsf(solution[1] - 1) < config.tol);
    assert(fabsf(result.objective + 6.5f) < config.tol);
    problem.meq = 0;
    problem.mineq = 1;
    problem.ineq = &bounds[1];
    problem.diagonal[0] = 1;
    problem.linear[0] = -1.0e8f;
    Solve(&problem);
    assert(solution[0] == 1.0f);
}

static void TestCones(void)
{
    const LibActiveSetAffine_s rows[] = {{{1, 0}, 0}, {{0, 1}, 0}};
    LibActiveSetCone_s cone = {.dim = 2, .rows = rows, .axis = {.offset = 1}};
    LibActiveSetProblem_s problem = {.n = 2, .ncones = 1, .cones = &cone, .linear = {-3, -4}};
    Solve(&problem);
    assert(fabsf(solution[0] - 0.6f) < config.tol && fabsf(solution[1] - 0.8f) < config.tol);
    assert(fabsf(result.objective + 5.0f) < config.tol);
    problem.n = 3;
    cone.axis = (LibActiveSetAffine_s){.coeff = {0, 0, 1}};
    problem.diagonal[0] = 1;
    problem.diagonal[1] = 1;
    problem.diagonal[2] = 1;
    problem.linear[2] = 1;
    Solve(&problem);
    assert(fabsf(solution[0] - 1.2f) < config.tol && fabsf(solution[1] - 1.6f) < config.tol);
    assert(fabsf(solution[2] - 2) < config.tol);
    problem.linear[0] = 0;
    problem.linear[1] = 0;
    Solve(&problem);
    assert(fabsf(solution[2]) < config.tol);
    problem.linear[0] = -0.25f;
    Solve(&problem);
    assert(fabsf(solution[0]) < config.tol && fabsf(solution[2]) < config.tol);
    problem.linear[0] = -3;
    problem.linear[1] = -4;
    problem.diagonal[2] = 0;
    Solve(&problem);
    assert(fabsf(solution[2] - 4) < 2.0f * config.tol);
}

static void TestChassis(void)
{
    LibActiveSetAffine_s friction[4][2] = {0};
    LibActiveSetAffine_s power[5] = {0};
    LibActiveSetCone_s cones[5] = {0};
    LibActiveSetAffine_s eq[3] = {0};
    LibActiveSetAffine_s bounds[12] = {0};
    LibActiveSetProblem_s problem = {.n = 10, .meq = 3, .eq = eq, .mineq = 12, .ineq = bounds,
                                     .ncones = 5, .cones = cones};
    for (uint16_t wheel = 0; wheel < 4; ++wheel)
    {
        friction[wheel][0].coeff[wheel] = 1;
        friction[wheel][1].coeff[wheel + 4] = 1;
        cones[wheel].dim = 2;
        cones[wheel].rows = friction[wheel];
        cones[wheel].axis.offset = 1;
        eq[0].coeff[wheel] = 1;
        eq[1].coeff[wheel + 4] = 1;
        eq[2].coeff[wheel] = (wheel % 2 == 0) ? 1.0f : -1.0f;
        bounds[wheel].coeff[wheel] = 1;
        bounds[wheel].offset = (wheel == 0) ? -0.6f : -0.9f;
        bounds[wheel + 4].coeff[wheel] = -1;
        bounds[wheel + 4].offset = -0.9f;
        power[wheel].coeff[wheel] = 2;
        power[4].coeff[wheel] = -0.2f;
        problem.diagonal[wheel] = 1;
        problem.diagonal[wheel + 4] = 1;
        problem.linear[wheel] = (wheel == 0) ? -1.06f : -0.91f;
        problem.linear[wheel + 4] = -0.985f;
    }
    eq[0].coeff[8] = -4;
    eq[1].coeff[9] = -4;
    for (uint16_t idx = 8; idx < 10; ++idx)
    {
        bounds[idx].coeff[idx] = 1;
        bounds[idx].offset = -1;
        bounds[idx + 2].coeff[idx] = -1;
        problem.diagonal[idx] = 1;
    }
    power[4].offset = 0.92f;
    cones[4].dim = 5;
    cones[4].rows = power;
    cones[4].axis = power[4];
    cones[4].axis.offset += 2;
    problem.linear[8] = -0.4f;
    problem.linear[9] = -0.7f;
    Solve(&problem);
    float used = 0.0f;
    for (uint16_t wheel = 0; wheel < 4; ++wheel)
    {
        const float radial = solution[wheel];
        const float lateral = solution[wheel + 4];
        assert(fabsf(radial - 0.6f) < 0.01f && fabsf(lateral - 0.8f) < 0.01f);
        assert(hypotf(radial, lateral) <= 1.0f + config.tol);
        used += radial * (radial + 0.2f);
    }
    assert(used <= 1.92f + 2.0f * config.tol && solution[0] <= 0.6f + config.tol);
    assert(fabsf(solution[8] - 0.6f) < 0.01f && fabsf(solution[9] - 0.8f) < 0.01f);
    printf("chassis: iterations=%u cuts=%u drops=%u residual=%.7g\n", result.iterations,
           result.cuts, result.drops, (double)result.max_violation);
}

static float Sample(void)
{
    static uint32_t state = 1234567u;
    state = 1664525u * state + 1013904223u;
    return (float)(state >> 8) / 16777216.0f;
}

static void TestEllipses(void)
{
    LibActiveSetAffine_s rows[2] = {0};
    const LibActiveSetCone_s cone = {.dim = 2, .rows = rows, .axis = {.offset = 1}};
    LibActiveSetProblem_s problem = {.n = 2, .ncones = 1, .cones = &cone};
    unsigned max_iter = 0;
    for (unsigned trial = 0; trial < 3000; ++trial)
    {
        const float theta = 6.2831853f * Sample();
        const float normal[] = {cosf(theta), sinf(theta)};
        const float multiplier = 0.1f + 2.0f * Sample();
        float expected[2];
        for (uint16_t col = 0; col < 2; ++col)
        {
            const float scale = 0.5f + 1.5f * Sample();
            rows[col].coeff[col] = scale;
            rows[col].offset = Sample() - 0.5f;
            expected[col] = (normal[col] - rows[col].offset) / scale;
            problem.diagonal[col] = 0.5f + 1.5f * Sample();
            problem.linear[col] = -problem.diagonal[col] * expected[col] - multiplier * scale * normal[col];
        }
        Solve(&problem);
        float error_sq = 0;
        float norm_sq = 0;
        for (uint16_t col = 0; col < 2; ++col)
        {
            const float diff = solution[col] - expected[col];
            error_sq += diff * diff;
            const float value = rows[col].coeff[col] * solution[col] + rows[col].offset;
            norm_sq += value * value;
        }
        assert(sqrtf(norm_sq) <= 1.0f + config.tol);
        assert(error_sq < 0.001f);
        if (result.iterations > max_iter)
        {
            max_iter = result.iterations;
        }
    }
    printf("3000 ellipses: max iterations=%u\n", max_iter);
}

static uint8_t Cancel(void *ctx)
{
    unsigned *calls = ctx;
    return (uint8_t)(++*calls > 1u);
}

static void TestErrors(void)
{
    LibActiveSetAffine_s rows[] = {{{1}, 0}, {{-1}, 1}};
    LibActiveSetProblem_s problem = {.n = 1, .diagonal = {1}, .mineq = 2, .ineq = rows};
    solution[0] = 42;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, NULL) == LIB_ACTIVE_SET_CONFLICT);
    problem.meq = 2;
    problem.eq = rows;
    problem.mineq = 0;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, NULL) == LIB_ACTIVE_SET_CONFLICT);
    problem.meq = 0;
    problem.mineq = 2;
    rows[0].offset = -2;
    config.max_iter = 1;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, &result) == LIB_ACTIVE_SET_MAX_ITER);
    assert(result.iterations == 1);
    LibActiveSetDefaultConfig(&config);
    unsigned calls = 0;
    config.should_cancel = Cancel;
    config.ctx = &calls;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, &result) == LIB_ACTIVE_SET_CANCELLED);
    assert(result.iterations == 1 && calls == 2);
    LibActiveSetDefaultConfig(&config);
    rows[1].offset = NAN;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, NULL) == LIB_ACTIVE_SET_ERR_ARG);
    problem.mineq = 0;
    problem.diagonal[0] = -1;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, NULL) == LIB_ACTIVE_SET_ERR_ARG);
    problem.diagonal[0] = 1;
    problem.n = LIB_ACTIVE_SET_MAX_VAR + 1;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, NULL) == LIB_ACTIVE_SET_ERR_ARG);
    problem.n = 1;
    problem.ncones = 1;
    LibActiveSetCone_s cone = {.dim = LIB_ACTIVE_SET_MAX_DIM + 1, .rows = rows};
    problem.cones = &cone;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, NULL) == LIB_ACTIVE_SET_ERR_ARG);
    cone.dim = 1;
    cone.axis.offset = -1;
    rows[0] = (LibActiveSetAffine_s){0};
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, NULL) == LIB_ACTIVE_SET_CONFLICT);
    cone.axis.offset = 1;
    rows[0].offset = 1.0e30f;
    assert(LibActiveSetSolve(&workspace, &config, &problem, solution, NULL) == LIB_ACTIVE_SET_NUMERIC);
    assert(solution[0] == 42);
}

int main(void)
{
    LibActiveSetDefaultConfig(&config);
    memset(&workspace, 0xa5, sizeof(workspace));
    TestLinearRows();
    TestCones();
    TestChassis();
    TestEllipses();
    TestErrors();
    printf("lib_active_set: OK, workspace=%zu B\n", sizeof(workspace));
    return 0;
}
