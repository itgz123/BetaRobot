#include "lib_addm.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static LibAddmWorkspace_s workspace;

static void Check(const LibSocpProblem_s *problem, const float *initial, const float *expected)
{
    float solution[LIB_SOCP_MAX_VAR];
    LibAddmConfig_s config;
    LibAddmResult_s result;
    LibAddmDefaultConfig(&config);
    assert(LibAddmSolve(&workspace, &config, problem, initial, solution, &result) == LIB_ADDM_OK);
    assert(result.primal_residual <= config.tol && result.stationarity <= config.tol);
    assert(result.max_violation <= config.tol && result.iterations <= config.max_iter);
    for (unsigned col = 0; col < problem->n; ++col)
    {
        assert(fabsf(solution[col] - expected[col]) < 5.0e-4f);
    }
}

static void TestMixed(void)
{
    const LibSocpAffine_s equality = {.coeff = {1.0f, 0.0f, 1.0f}, .offset = -1.1f};
    const LibSocpAffine_s bound = {.coeff = {[3] = 1.0f}, .offset = -0.4f};
    const LibSocpAffine_s rows[2] = {{.coeff = {1.0f}}, {.coeff = {0.0f, 1.0f}}};
    const LibSocpCone_s circle = {.dim = 2, .rows = rows, .axis.offset = 1.0f};
    const LibSocpProblem_s problem = {.n = 4, .diagonal = {1.0f, 1.0f, 1.0f, 1.0f},
                                       .linear = {-1.45f, -1.6f, -0.75f, -0.7f}, .meq = 1, .eq = &equality,
                                       .mineq = 1, .ineq = &bound, .ncones = 1, .cones = &circle};
    const float expected[] = {0.6f, 0.8f, 0.5f, 0.4f};
    Check(&problem, NULL, expected);
    Check(&problem, expected, expected);
}

static void TestCones(void)
{
    const LibSocpAffine_s rows[2] = {{.coeff = {1.0f}}, {.coeff = {0.0f, 1.0f}}};
    LibSocpCone_s cone = {.dim = 2, .rows = rows, .axis.coeff = {[2] = 1.0f}};
    LibSocpProblem_s problem = {.n = 3, .diagonal = {1.0f, 1.0f, 1.0f}, .linear = {-3.0f, -4.0f, -1.0f},
                                 .ncones = 1, .cones = &cone};
    Check(&problem, NULL, (float[]){1.8f, 2.4f, 3.0f});
    problem.linear[2] = 6.0f;
    Check(&problem, NULL, (float[]){0.0f, 0.0f, 0.0f});
    problem.linear[2] = -6.0f;
    Check(&problem, NULL, (float[]){3.0f, 4.0f, 6.0f});
    const LibSocpAffine_s power[2] = {{.coeff = {2.0f}}, {.coeff = {-1.0f}, .offset = 1.0f}};
    cone = (LibSocpCone_s){.dim = 2, .rows = power, .axis = {.coeff = {-1.0f}, .offset = 3.0f}};
    problem.n = 1;
    Check(&problem, NULL, (float[]){1.0f});
    cone = (LibSocpCone_s){.dim = 2, .rows = rows, .axis.offset = 1.0f};
    problem.n = 2;
    for (unsigned sample = 0; sample < 1000u; ++sample)
    {
        const float angle = 0.73f * (float)sample;
        const float distance = 0.01f * (float)(sample % 400u);
        problem.linear[0] = -distance * cosf(angle);
        problem.linear[1] = -distance * sinf(angle);
        const float target = fminf(distance, 1.0f);
        Check(&problem, NULL, (float[]){target * cosf(angle), target * sinf(angle)});
    }
}

static uint8_t Cancel(void *ctx)
{
    unsigned *calls = ctx;
    return (uint8_t)(++*calls > 1u);
}

static void TestStatus(void)
{
    LibSocpAffine_s bound = {.coeff = {1.0f}, .offset = -2.0f};
    LibSocpProblem_s problem = {.n = 1, .linear = {-1.0f}, .mineq = 1, .ineq = &bound};
    Check(&problem, NULL, (float[]){2.0f});
    LibAddmConfig_s config;
    LibAddmDefaultConfig(&config);
    float output = 123.0f;
    LibAddmResult_s result;
    config.max_iter = 1u;
    assert(LibAddmSolve(&workspace, &config, &problem, NULL, &output, &result) == LIB_ADDM_MAX_ITER);
    assert(result.iterations == 1u && output == 123.0f);
    unsigned calls = 0u;
    config.max_iter = 20u;
    config.should_cancel = Cancel;
    config.ctx = &calls;
    assert(LibAddmSolve(&workspace, &config, &problem, NULL, &output, &result) == LIB_ADDM_CANCELLED);
    assert(result.iterations == 1u && output == 123.0f);
    config.should_cancel = NULL;
    problem.mineq = LIB_ADDM_MAX_ROWS + 1u;
    assert(LibAddmSolve(&workspace, &config, &problem, NULL, &output, NULL) == LIB_ADDM_ERR_ARG);
    problem.mineq = 1u;
    bound.offset = NAN;
    assert(LibAddmSolve(&workspace, &config, &problem, NULL, &output, NULL) == LIB_ADDM_ERR_ARG);
    bound.offset = -2.0f;
    problem.diagonal[0] = -1.0f;
    assert(LibAddmSolve(&workspace, &config, &problem, NULL, &output, NULL) == LIB_ADDM_ERR_ARG);
    problem.diagonal[0] = 1.0f;
    bound.coeff[0] = 1.0e30f;
    assert(LibAddmSolve(&workspace, &config, &problem, NULL, &output, NULL) == LIB_ADDM_NUMERIC);
    assert(output == 123.0f);
}

int main(void)
{
    TestMixed();
    TestCones();
    TestStatus();
    printf("ADMM self-test passed, workspace=%zu bytes\n", sizeof(workspace));
    return 0;
}
