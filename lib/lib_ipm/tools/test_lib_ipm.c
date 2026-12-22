/**
 * @file test_lib_ipm.c
 * @brief lib_ipm 通用 IPM 主机自检：一个小型凸二次规划
 *
 * 问题：
 *   min 0.5*(x0^2+x1^2)
 *   s.t. x0+x1 = 1
 *        x0 - 0.3 <= 0
 * 解析解 x=(0.3,0.7)，不等式 x0<=0.3 起作用，目标 0.29。
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "lib_ipm.h"

typedef struct
{
    unsigned evaluations;
    unsigned initializations;
} TestCtx_s;

static void test_grad(void *ctx, const lib_ipm_real_t *x, lib_ipm_real_t *grad)
{
    (void)ctx;
    grad[0] = x[0];
    grad[1] = x[1];
}

static void test_hess(void *ctx, const lib_ipm_real_t *x,
                      const lib_ipm_real_t *y, const lib_ipm_real_t *lambda,
                      lib_ipm_real_t (*hess)[LIB_IPM_MAX_VAR])
{
    (void)ctx;
    (void)x;
    (void)y;
    (void)lambda;
    for (int i = 0; i < 2; i++)
    {
        for (int j = 0; j < 2; j++)
        {
            hess[i][j] = (i == j) ? LIB_IPM_REAL(1.0) : LIB_IPM_REAL(0.0);
        }
    }
}

static void test_eq(void *ctx, const lib_ipm_real_t *x,
                    lib_ipm_real_t *h,
                    lib_ipm_real_t (*J)[LIB_IPM_MAX_VAR])
{
    (void)ctx;
    h[0] = x[0] + x[1] - LIB_IPM_REAL(1.0);
    J[0][0] = LIB_IPM_REAL(1.0);
    J[0][1] = LIB_IPM_REAL(1.0);
}

static void test_ineq(void *ctx, const lib_ipm_real_t *x,
                      lib_ipm_real_t *g,
                      lib_ipm_real_t (*Jg)[LIB_IPM_MAX_VAR])
{
    (void)ctx;
    g[0] = x[0] - LIB_IPM_REAL(0.3);
    Jg[0][0] = LIB_IPM_REAL(1.0);
    Jg[0][1] = LIB_IPM_REAL(0.0);
}

static void coupled_grad(void *ctx, const lib_ipm_real_t *point, lib_ipm_real_t *grad)
{
    (void)ctx;
    grad[0] = LIB_IPM_REAL(2.0) * point[0] + point[1];
    grad[1] = point[0] + LIB_IPM_REAL(2.0) * point[1];
    grad[2] = point[2];
}

static void coupled_hess(void *ctx, const lib_ipm_real_t *point,
                         const lib_ipm_real_t *dual, const lib_ipm_real_t *lambda,
                         lib_ipm_real_t (*hess)[LIB_IPM_MAX_VAR])
{
    (void)ctx;
    (void)point;
    (void)dual;
    (void)lambda;
    const lib_ipm_real_t matrix[3][3] = {{2, 1, 0}, {1, 2, 0}, {0, 0, 1}};
    for (int row = 0; row < 3; row++)
    {
        memcpy(hess[row], matrix[row], sizeof(matrix[row]));
    }
}

static void coupled_eq(void *ctx, const lib_ipm_real_t *point, lib_ipm_real_t *residual,
                       lib_ipm_real_t (*jacobian)[LIB_IPM_MAX_VAR])
{
    (void)ctx;
    const lib_ipm_real_t rows[2][3] = {{1, 1, 0}, {0, 1, 1}};
    for (int row = 0; row < 2; row++)
    {
        residual[row] = point[row] + point[row + 1] - LIB_IPM_REAL(1.0);
        memcpy(jacobian[row], rows[row], sizeof(rows[row]));
    }
}

static int test_block_solve(LibIpmWorkspace_s *ws, const LibIpmConfig_s *cfg)
{
    LibIpmProblem_s problem = {.n = 3u, .meq = 2u, .grad = coupled_grad, .hess = coupled_hess, .eq = coupled_eq};
    lib_ipm_real_t point[3] = {0};
    if ((LibIpmSolve(ws, cfg, &problem, point, NULL) != LIB_IPM_OK) ||
        !(fabs((double)point[0] - 1.0 / 3.0) < 1e-5) ||
        !(fabs((double)point[1] - 2.0 / 3.0) < 1e-5) ||
        !(fabs((double)point[2] - 1.0 / 3.0) < 1e-5))
    {
        return 0;
    }
    problem.meq = 0u;
    problem.eq = NULL;
    return (LibIpmSolve(ws, cfg, &problem, point, NULL) == LIB_IPM_OK) &&
           (fabs((double)point[0]) < 1e-5) && (fabs((double)point[1]) < 1e-5) &&
           (fabs((double)point[2]) < 1e-5);
}

static uint8_t test_cancel(void *ctx)
{
    (void)ctx;
    return 1u;
}

static uint8_t decline_block(void *ctx, LibIpmWorkspace_s *ws, const LibIpmConfig_s *cfg)
{
    (void)ctx;
    (void)cfg;
    ws->h_solve[0][0] = NAN;
    return 0u;
}

static void evaluate_test_problem(void *ctx, const lib_ipm_real_t *point, LibIpmWorkspace_s *ws, uint8_t first)
{
    TestCtx_s *counts = ctx;
    counts->evaluations++;
    counts->initializations += first;
    test_grad(ctx, point, ws->grad);
    test_eq(ctx, point, ws->h, ws->J);
    test_ineq(ctx, point, ws->g, ws->Jg);
    ws->rdual[0] = ws->grad[0] + ws->y[0] + ws->lam[0];
    ws->rdual[1] = ws->grad[1] + ws->y[0];
}

int main(void)
{
    LibIpmWorkspace_s ws;
    LibIpmConfig_s cfg;
    LibIpmProblem_s problem;
    LibIpmResult_s result;
    lib_ipm_real_t x[2] = {LIB_IPM_REAL(0.5), LIB_IPM_REAL(0.5)};
    TestCtx_s ctx = {0};

    LibIpmDefaultConfig(&cfg);
    cfg.tol = LIB_IPM_REAL(1.0e-6);

    memset(&problem, 0, sizeof(problem));
    problem.n = 2u;
    problem.meq = 1u;
    problem.mineq = 1u;
    problem.ctx = (void *)&ctx;
    problem.grad = test_grad;
    problem.hess = test_hess;
    problem.eq = test_eq;
    problem.ineq = test_ineq;

    problem.should_cancel = test_cancel;
    if ((LibIpmSolve(&ws, &cfg, &problem, x, &result) != LIB_IPM_CANCELLED) ||
        result.iterations != 0u || result.converged != 0u || result.early_stopped != 0u ||
        x[0] != LIB_IPM_REAL(0.5) || x[1] != LIB_IPM_REAL(0.5))
    {
        fprintf(stderr, "lib_ipm: cancellation before first Newton step failed\n");
        return 1;
    }
    problem.should_cancel = NULL;
    const int8_t ret = LibIpmSolve(&ws, &cfg, &problem, x, &result);
    const int ok = (ret == LIB_IPM_OK) && (result.converged != 0u) &&
                   (fabs((double)x[0] - 0.3) < 1e-3) &&
                   (fabs((double)x[1] - 0.7) < 1e-3);
    printf("lib_ipm: ret=%d conv=%u it=%u x=(%.6f, %.6f) tol=%.1e\n",
           (int)ret, (unsigned)result.converged, (unsigned)result.iterations,
           (double)x[0], (double)x[1], (double)cfg.tol);
    const LibIpmBlockSolver_s block = {.solve = decline_block};
    lib_ipm_real_t fallback[2] = {LIB_IPM_REAL(0.5), LIB_IPM_REAL(0.5)};
    if (LibIpmSolveWithBlock(&ws, &cfg, &problem, fallback, NULL, &block) != LIB_IPM_OK ||
        fallback[0] != x[0] || fallback[1] != x[1])
    {
        fprintf(stderr, "lib_ipm: dense fallback failed\n");
        return 1;
    }
    const LibIpmBlockSolver_s fused = {.solve = decline_block, .evaluate = evaluate_test_problem};
    LibIpmConfig_s limited = cfg;
    limited.max_iter = result.iterations;
    lib_ipm_real_t point[2] = {LIB_IPM_REAL(0.5), LIB_IPM_REAL(0.5)};
    if (LibIpmSolveWithBlock(&ws, &limited, &problem, point, NULL, &fused) != LIB_IPM_OK ||
        ctx.initializations != 1u || ctx.evaluations != (unsigned)limited.max_iter + 1u ||
        point[0] != x[0] || point[1] != x[1])
    {
        fprintf(stderr, "lib_ipm: fused evaluation, final residual or dense fallback failed\n");
        return 1;
    }
    if (!test_block_solve(&ws, &cfg))
    {
        fprintf(stderr, "lib_ipm: multi-RHS or unconstrained solve failed\n");
        return 1;
    }
    cfg.hess_reg = LIB_IPM_REAL(0.1);
    cfg.schur_reg = LIB_IPM_REAL(1.0e-7);
    if (!test_block_solve(&ws, &cfg))
    {
        fprintf(stderr, "lib_ipm: independent Schur regularization failed\n");
        return 1;
    }
    cfg.hess_reg = LIB_IPM_REAL(1.0);
    cfg.schur_reg = LIB_IPM_REAL(0.125);
    cfg.max_iter = 1u;
    problem.mineq = 0u;
    x[0] = LIB_IPM_REAL(0.0);
    x[1] = LIB_IPM_REAL(0.0);
    if ((LibIpmSolve(&ws, &cfg, &problem, x, NULL) != LIB_IPM_MAX_ITER) ||
        !(fabs((double)x[0] - 0.44) < 1e-6) || !(fabs((double)x[1] - 0.44) < 1e-6))
    {
        fprintf(stderr, "lib_ipm: incorrect regularized Newton step\n");
        return 1;
    }
    cfg.schur_reg = LIB_IPM_REAL(-1.0);
    if (LibIpmSolve(&ws, &cfg, &problem, x, NULL) != LIB_IPM_ERR_ARG)
    {
        return 1;
    }
    return ok ? 0 : 1;
}
