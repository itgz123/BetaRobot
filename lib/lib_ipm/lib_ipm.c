/**
 * @file lib_ipm.c
 * @brief 通用原对偶内点法（IPM）求解器实现
 *
 * 结构：
 *   rdual = ∇f + Jᵀy + Jgᵀλ
 *   r_eq  = h(x)
 *   r_ineq = g(x) + s
 *   H = Hess L + Jgᵀ diag(λ/s) Jg + hess_reg
 *   解 [H Jᵀ; J 0] [dx; dy] = [rhs_x; h]，这里 rhs_x =
 *      -rdual + Jgᵀ (rcomp/s - (λ/s)r_ineq)
 *   无 line search，固定 sigma，分数步长到边界；与当前 SOCP 求解器一致。
 */
#include "lib_ipm.h"

#include <stddef.h>
#include <string.h>

static uint8_t LipmFinite(lib_ipm_real_t v)
{
    return (uint8_t)(LIB_IPM_ISFINITE(v) != 0);
}

static lib_ipm_real_t LipmMax(lib_ipm_real_t a, lib_ipm_real_t b)
{
    return (a > b) ? a : b;
}

static lib_ipm_real_t LipmMin(lib_ipm_real_t a, lib_ipm_real_t b)
{
    return (a < b) ? a : b;
}

static uint8_t LipmCholeskyFactor(const lib_ipm_real_t *matrix,
                                  int size, int stride,
                                  lib_ipm_real_t *lower,
                                  lib_ipm_real_t eps)
{
    for (int row = 0; row < size; row++)
    {
        for (int col = 0; col <= row; col++)
        {
            lib_ipm_real_t sum = matrix[row * stride + col];
            for (int inner = 0; inner < col; inner++)
            {
                sum -= lower[row * stride + inner] * lower[col * stride + inner];
            }
            if (row == col)
            {
                if (sum <= eps)
                {
                    return 0u;
                }
                lower[row * stride + col] = LIB_IPM_SQRT(sum);
            }
            else
            {
                lower[row * stride + col] = (sum == LIB_IPM_REAL(0.0)) ? sum : sum / lower[col * stride + col];
            }
        }
    }
    return 1u;
}

static void LipmCholeskySolveBlock(LibIpmWorkspace_s *ws, int size, int meq)
{
    const int stride = (int)LIB_IPM_MAX_VAR;
    for (int row = 0; row < size; row++)
    {
        lib_ipm_real_t *values = ws->h_solve[row];
        for (int eq = 0; eq < meq; eq++)
        {
            values[eq + 1] = ws->J[eq][row];
        }
        for (int col = 0; col < row; col++)
        {
            const lib_ipm_real_t coeff = ws->hchol[row * stride + col];
            if (coeff != LIB_IPM_REAL(0.0))
            {
                for (int rhs = 0; rhs <= meq; rhs++)
                {
                    values[rhs] -= coeff * ws->h_solve[col][rhs];
                }
            }
        }
        for (int rhs = 0; rhs <= meq; rhs++)
        {
            values[rhs] /= ws->hchol[row * stride + row];
        }
    }
    for (int row = size - 1; row >= 0; row--)
    {
        lib_ipm_real_t *values = ws->h_solve[row];
        for (int col = row + 1; col < size; col++)
        {
            const lib_ipm_real_t coeff = ws->hchol[col * stride + row];
            if (coeff != LIB_IPM_REAL(0.0))
            {
                for (int rhs = 0; rhs <= meq; rhs++)
                {
                    values[rhs] -= coeff * ws->h_solve[col][rhs];
                }
            }
        }
        for (int rhs = 0; rhs <= meq; rhs++)
        {
            values[rhs] /= ws->hchol[row * stride + row];
        }
    }
}

static void LipmCholeskySolveEq(lib_ipm_real_t *l,
                                uint8_t n,
                                const lib_ipm_real_t *b,
                                lib_ipm_real_t *x)
{
    lib_ipm_real_t y[LIB_IPM_MAX_EQ];
    for (int i = 0; i < (int)n; i++)
    {
        lib_ipm_real_t sum = b[i];
        for (int j = 0; j < i; j++)
        {
            sum -= l[i * (int)LIB_IPM_MAX_EQ + j] * y[j];
        }
        y[i] = sum / l[i * (int)LIB_IPM_MAX_EQ + i];
    }
    for (int i = (int)n - 1; i >= 0; i--)
    {
        lib_ipm_real_t sum = y[i];
        for (int j = i + 1; j < (int)n; j++)
        {
            sum -= l[j * (int)LIB_IPM_MAX_EQ + i] * x[j];
        }
        x[i] = sum / l[i * (int)LIB_IPM_MAX_EQ + i];
    }
}

static void LipmEvalEquality(const LibIpmProblem_s *p, const lib_ipm_real_t *x,
                             lib_ipm_real_t *h, lib_ipm_real_t (*J)[LIB_IPM_MAX_VAR])
{
    if (p->meq == 0u)
    {
        return;
    }
    p->eq(p->ctx, x, h, J);
}

static void LipmEvalInequality(const LibIpmProblem_s *p, const lib_ipm_real_t *x,
                               lib_ipm_real_t *g, lib_ipm_real_t (*Jg)[LIB_IPM_MAX_VAR])
{
    if (p->mineq == 0u)
    {
        return;
    }
    p->ineq(p->ctx, x, g, Jg);
}

void LibIpmDefaultConfig(LibIpmConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->tol = LIB_IPM_REAL(1.0e-4);
    cfg->max_iter = 40u;
    cfg->hess_reg = LIB_IPM_REAL(3.0e-5);
    cfg->chol_eps = LIB_IPM_REAL(1.0e-9);
    cfg->sigma = LIB_IPM_REAL(0.1);
}

int8_t LibIpmSolve(LibIpmWorkspace_s *ws,
                   const LibIpmConfig_s *cfg,
                   const LibIpmProblem_s *problem,
                   lib_ipm_real_t *x,
                   LibIpmResult_s *result)
{
    if (result != NULL)
    {
        memset(result, 0, sizeof(*result));
    }
    if ((ws == NULL) || (cfg == NULL) || (problem == NULL) || (x == NULL))
    {
        return LIB_IPM_ERR_ARG;
    }
    if ((problem->grad == NULL) || (problem->hess == NULL) ||
        (problem->n == 0u) || (problem->n > LIB_IPM_MAX_VAR) ||
        (problem->meq > LIB_IPM_MAX_EQ) || (problem->mineq > LIB_IPM_MAX_INEQ) ||
        ((problem->meq > 0u) && (problem->eq == NULL)) ||
        ((problem->mineq > 0u) && (problem->ineq == NULL)))
    {
        return LIB_IPM_ERR_ARG;
    }
    if (!LipmFinite(cfg->tol) || (cfg->tol <= LIB_IPM_REAL(0.0)) ||
        (cfg->max_iter == 0u) ||
        !LipmFinite(cfg->hess_reg) || (cfg->hess_reg < LIB_IPM_REAL(0.0)) ||
        !LipmFinite(cfg->schur_reg) || (cfg->schur_reg < LIB_IPM_REAL(0.0)) ||
        !LipmFinite(cfg->chol_eps) || (cfg->chol_eps <= LIB_IPM_REAL(0.0)) ||
        !LipmFinite(cfg->sigma) || (cfg->sigma <= LIB_IPM_REAL(0.0)) ||
        (cfg->sigma >= LIB_IPM_REAL(1.0)))
    {
        return LIB_IPM_ERR_ARG;
    }

    ws->n = problem->n;
    ws->meq = problem->meq;
    ws->mineq = problem->mineq;
    const int n = (int)ws->n;
    const int meq = (int)ws->meq;
    const int m = (int)ws->mineq;
    const lib_ipm_real_t schur_reg = (cfg->schur_reg > LIB_IPM_REAL(0.0)) ? cfg->schur_reg : cfg->hess_reg;

    for (int i = 0; i < n; i++)
    {
        if (!LipmFinite(x[i]))
        {
            return LIB_IPM_ERR_ARG;
        }
    }

    for (int j = 0; j < meq; j++)
    {
        ws->y[j] = LIB_IPM_REAL(0.0);
    }
    for (int i = 0; i < m; i++)
    {
        ws->lam[i] = LIB_IPM_REAL(1.0);
    }
    LipmEvalInequality(problem, x, ws->g, ws->Jg);
    for (int i = 0; i < m; i++)
    {
        const lib_ipm_real_t neg = -ws->g[i];
        ws->s[i] = ((neg > LIB_IPM_REAL(0.5)) ? neg : LIB_IPM_REAL(0.5)) + LIB_IPM_REAL(0.5);
    }

    uint8_t converged = 0u;
    uint8_t early_stopped = 0u;
    int it = 0;
    for (it = 0; it < (int)cfg->max_iter; it++)
    {
        problem->grad(problem->ctx, x, ws->grad);
        LipmEvalEquality(problem, x, ws->h, ws->J);
        if (it != 0)
        {
            LipmEvalInequality(problem, x, ws->g, ws->Jg);
        }

        for (int i = 0; i < n; i++)
        {
            ws->rdual[i] = ws->grad[i];
        }
        for (int j = 0; j < meq; j++)
        {
            const lib_ipm_real_t yj = ws->y[j];
            for (int i = 0; i < n; i++)
            {
                ws->rdual[i] += ws->J[j][i] * yj;
            }
        }
        for (int i = 0; i < m; i++)
        {
            const lib_ipm_real_t li = ws->lam[i];
            for (int c = 0; c < n; c++)
            {
                ws->rdual[c] += ws->Jg[i][c] * li;
            }
        }

        lib_ipm_real_t mu_sum = LIB_IPM_REAL(0.0);
        for (int i = 0; i < m; i++)
        {
            ws->rineq[i] = ws->g[i] + ws->s[i];
            mu_sum += ws->lam[i] * ws->s[i];
        }
        const lib_ipm_real_t mu = (m > 0) ? (mu_sum / (lib_ipm_real_t)m) : LIB_IPM_REAL(0.0);

        lib_ipm_real_t maxres = LIB_IPM_REAL(0.0);
        lib_ipm_real_t primalres = LIB_IPM_REAL(0.0);
        for (int i = 0; i < n; i++)
        {
            maxres = LipmMax(maxres, LIB_IPM_FABS(ws->rdual[i]));
        }
        for (int j = 0; j < meq; j++)
        {
            const lib_ipm_real_t r = LIB_IPM_FABS(ws->h[j]);
            maxres = LipmMax(maxres, r);
            primalres = LipmMax(primalres, r);
        }
        for (int i = 0; i < m; i++)
        {
            const lib_ipm_real_t r = LIB_IPM_FABS(ws->rineq[i]);
            maxres = LipmMax(maxres, r);
            primalres = LipmMax(primalres, r);
        }
        maxres = LipmMax(maxres, mu);

        if (maxres < cfg->tol)
        {
            converged = 1u;
            break;
        }
        if ((problem->early_stop != NULL) &&
            (problem->early_stop(problem->ctx, x, primalres, cfg->tol) != 0u))
        {
            converged = 1u;
            early_stopped = 1u;
            break;
        }

        if ((problem->should_cancel != NULL) && (problem->should_cancel(problem->ctx) != 0u))
        {
            if (result != NULL)
            {
                result->iterations = (uint16_t)it;
            }
            return LIB_IPM_CANCELLED;
        }
        problem->hess(problem->ctx, x, ws->y, ws->lam, (lib_ipm_real_t (*)[LIB_IPM_MAX_VAR])ws->hess);
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                if (!LipmFinite(ws->hess[i * (int)LIB_IPM_MAX_VAR + j]))
                {
                    if (result != NULL)
                    {
                        result->iterations = (uint16_t)it;
                    }
                    return LIB_IPM_NUMERIC;
                }
            }
        }

        for (int row = 0; row < n; row++)
        {
            ws->h_solve[row][0] = -ws->rdual[row];
        }
        for (int i = 0; i < m; i++)
        {
            const lib_ipm_real_t sinv = LIB_IPM_REAL(1.0) / ws->s[i];
            const lib_ipm_real_t weight = ws->lam[i] * sinv;
            ws->sinv[i] = sinv;
            ws->dvec[i] = weight;
            ws->rcomp[i] = ws->lam[i] * ws->s[i] - cfg->sigma * mu;
            const lib_ipm_real_t tmp = sinv * ws->rcomp[i] - weight * ws->rineq[i];
            for (int r = 0; r < n; r++)
            {
                const lib_ipm_real_t jr = ws->Jg[i][r];
                if (jr == LIB_IPM_REAL(0.0))
                {
                    continue;
                }
                ws->h_solve[r][0] += jr * tmp;
                const lib_ipm_real_t djr = weight * jr;
                for (int c = 0; c <= r; c++)
                {
                    ws->hess[r * (int)LIB_IPM_MAX_VAR + c] += djr * ws->Jg[i][c];
                }
            }
        }
        for (int i = 0; i < n; i++)
        {
            ws->hess[i * (int)LIB_IPM_MAX_VAR + i] += cfg->hess_reg;
        }

        uint8_t h_ok = LipmCholeskyFactor(ws->hess, n, LIB_IPM_MAX_VAR, ws->hchol, cfg->chol_eps);
        if (h_ok == 0u)
        {
            lib_ipm_real_t diag_scale = LIB_IPM_REAL(1.0);
            for (int i = 0; i < n; i++)
            {
                const lib_ipm_real_t d = LIB_IPM_FABS(ws->hess[i * (int)LIB_IPM_MAX_VAR + i]);
                if (d > diag_scale)
                {
                    diag_scale = d;
                }
            }
            const lib_ipm_real_t shifts[5] = {
                LIB_IPM_REAL(1.0e-6), LIB_IPM_REAL(1.0e-5), LIB_IPM_REAL(1.0e-4),
                LIB_IPM_REAL(1.0e-3), LIB_IPM_REAL(1.0e-2)};
            for (int sh = 0; (sh < 5) && (h_ok == 0u); sh++)
            {
                const lib_ipm_real_t delta = shifts[sh] * diag_scale;
                for (int i = 0; i < n; i++)
                {
                    ws->hess[i * (int)LIB_IPM_MAX_VAR + i] += delta;
                }
                h_ok = LipmCholeskyFactor(ws->hess, n, LIB_IPM_MAX_VAR, ws->hchol, cfg->chol_eps);
            }
        }
        if (h_ok == 0u)
        {
            if (result != NULL)
            {
                result->iterations = (uint16_t)it;
            }
            return LIB_IPM_NUMERIC;
        }

        LipmCholeskySolveBlock(ws, n, meq);

        if (meq > 0)
        {
            for (int j = 0; j < meq; j++)
            {
                for (int k = 0; k <= j; k++)
                {
                    lib_ipm_real_t sum = LIB_IPM_REAL(0.0);
                    for (int i = 0; i < n; i++)
                    {
                        sum += ws->J[j][i] * ws->h_solve[i][k + 1];
                    }
                    ws->smat[j * (int)LIB_IPM_MAX_EQ + k] = sum;
                }
                lib_ipm_real_t sum = ws->h[j];
                for (int i = 0; i < n; i++)
                {
                    sum += ws->J[j][i] * ws->h_solve[i][0];
                }
                ws->rhs_y[j] = sum;
                ws->smat[j * (int)LIB_IPM_MAX_EQ + j] += schur_reg;
            }
            uint8_t s_ok = LipmCholeskyFactor(ws->smat, meq, LIB_IPM_MAX_EQ, ws->schol, cfg->chol_eps);
            if (s_ok == 0u)
            {
                lib_ipm_real_t s_scale = LIB_IPM_REAL(1.0);
                for (int j = 0; j < meq; j++)
                {
                    const lib_ipm_real_t d = LIB_IPM_FABS(ws->smat[j * (int)LIB_IPM_MAX_EQ + j]);
                    if (d > s_scale)
                    {
                        s_scale = d;
                    }
                }
                const lib_ipm_real_t shifts[5] = {
                    LIB_IPM_REAL(1.0e-6), LIB_IPM_REAL(1.0e-5), LIB_IPM_REAL(1.0e-4),
                    LIB_IPM_REAL(1.0e-3), LIB_IPM_REAL(1.0e-2)};
                for (int sh = 0; (sh < 5) && (s_ok == 0u); sh++)
                {
                    const lib_ipm_real_t delta = shifts[sh] * s_scale;
                    for (int j = 0; j < meq; j++)
                    {
                        ws->smat[j * (int)LIB_IPM_MAX_EQ + j] += delta;
                    }
                    s_ok = LipmCholeskyFactor(ws->smat, meq, LIB_IPM_MAX_EQ, ws->schol, cfg->chol_eps);
                }
            }
            if (s_ok == 0u)
            {
                if (result != NULL)
                {
                    result->iterations = (uint16_t)it;
                }
                return LIB_IPM_NUMERIC;
            }
            LipmCholeskySolveEq(ws->schol, (uint8_t)meq, ws->rhs_y, ws->dy);
            for (int i = 0; i < n; i++)
            {
                lib_ipm_real_t sum = ws->h_solve[i][0];
                for (int j = 0; j < meq; j++)
                {
                    sum -= ws->h_solve[i][j + 1] * ws->dy[j];
                }
                ws->dx[i] = sum;
            }
        }
        else
        {
            for (int i = 0; i < n; i++)
            {
                ws->dx[i] = ws->h_solve[i][0];
            }
        }

        for (int i = 0; i < m; i++)
        {
            lib_ipm_real_t dot = LIB_IPM_REAL(0.0);
            for (int c = 0; c < n; c++)
            {
                dot += ws->Jg[i][c] * ws->dx[c];
            }
            ws->dlam[i] = -ws->sinv[i] * ws->rcomp[i] +
                          ws->dvec[i] * ws->rineq[i] + ws->dvec[i] * dot;
            ws->ds[i] = -ws->rineq[i] - dot;
        }

        lib_ipm_real_t alpha_p = LIB_IPM_REAL(1.0);
        lib_ipm_real_t alpha_d = LIB_IPM_REAL(1.0);
        for (int i = 0; i < m; i++)
        {
            if (ws->ds[i] < -ws->s[i])
            {
                const lib_ipm_real_t ratio = -ws->s[i] / ws->ds[i];
                alpha_p = LipmMin(alpha_p, ratio);
            }
            if (ws->dlam[i] < -ws->lam[i])
            {
                const lib_ipm_real_t ratio = -ws->lam[i] / ws->dlam[i];
                alpha_d = LipmMin(alpha_d, ratio);
            }
        }
        alpha_p = LipmMin(LIB_IPM_REAL(1.0), LIB_IPM_REAL(0.99) * alpha_p);
        alpha_d = LipmMin(LIB_IPM_REAL(1.0), LIB_IPM_REAL(0.99) * alpha_d);

        for (int i = 0; i < n; i++)
        {
            x[i] += alpha_p * ws->dx[i];
        }
        for (int j = 0; j < meq; j++)
        {
            ws->y[j] += alpha_d * ws->dy[j];
        }
        for (int i = 0; i < m; i++)
        {
            ws->s[i] += alpha_p * ws->ds[i];
            ws->lam[i] += alpha_d * ws->dlam[i];
            if (ws->s[i] < LIB_IPM_REAL(1.0e-12))
            {
                ws->s[i] = LIB_IPM_REAL(1.0e-12);
            }
            if (ws->lam[i] < LIB_IPM_REAL(1.0e-12))
            {
                ws->lam[i] = LIB_IPM_REAL(1.0e-12);
            }
        }
    }

    if (converged == 0u)
    {
        problem->grad(problem->ctx, x, ws->grad);
        LipmEvalEquality(problem, x, ws->h, ws->J);
        LipmEvalInequality(problem, x, ws->g, ws->Jg);
        for (int i = 0; i < n; i++)
        {
            ws->rdual[i] = ws->grad[i];
        }
        for (int j = 0; j < meq; j++)
        {
            const lib_ipm_real_t yj = ws->y[j];
            for (int i = 0; i < n; i++)
            {
                ws->rdual[i] += ws->J[j][i] * yj;
            }
        }
        for (int i = 0; i < m; i++)
        {
            const lib_ipm_real_t li = ws->lam[i];
            for (int c = 0; c < n; c++)
            {
                ws->rdual[c] += ws->Jg[i][c] * li;
            }
        }
        lib_ipm_real_t mu_sum = LIB_IPM_REAL(0.0);
        for (int i = 0; i < m; i++)
        {
            ws->rineq[i] = ws->g[i] + ws->s[i];
            mu_sum += ws->lam[i] * ws->s[i];
        }
        const lib_ipm_real_t mu = (m > 0) ? (mu_sum / (lib_ipm_real_t)m) : LIB_IPM_REAL(0.0);
        lib_ipm_real_t maxres = mu;
        lib_ipm_real_t primalres = LIB_IPM_REAL(0.0);
        for (int i = 0; i < n; i++)
        {
            maxres = LipmMax(maxres, LIB_IPM_FABS(ws->rdual[i]));
        }
        for (int j = 0; j < meq; j++)
        {
            const lib_ipm_real_t r = LIB_IPM_FABS(ws->h[j]);
            maxres = LipmMax(maxres, r);
            primalres = LipmMax(primalres, r);
        }
        for (int i = 0; i < m; i++)
        {
            const lib_ipm_real_t r = LIB_IPM_FABS(ws->rineq[i]);
            maxres = LipmMax(maxres, r);
            primalres = LipmMax(primalres, r);
        }
        if (maxres < cfg->tol)
        {
            converged = 1u;
        }
        else if ((problem->early_stop != NULL) &&
                 (problem->early_stop(problem->ctx, x, primalres, cfg->tol) != 0u))
        {
            converged = 1u;
            early_stopped = 1u;
        }
    }

    if (result != NULL)
    {
        result->iterations = (uint16_t)it;
        result->converged = converged;
        result->early_stopped = early_stopped;
    }
    return (converged != 0u) ? LIB_IPM_OK : LIB_IPM_MAX_ITER;
}
