#include "lib_active_set.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define AS_RANK_TOL (32.0f * FLT_EPSILON)

static float AsDot(const float *left, const float *right, uint16_t count)
{
    float sum = 0.0f;
    for (uint16_t col = 0; col < count; ++col)
    {
        sum += left[col] * right[col];
    }
    return sum;
}

static float AsEval(const LibActiveSetAffine_s *row, const float *point, uint16_t count)
{
    return AsDot(row->coeff, point, count) + row->offset;
}

static uint8_t AsValidRows(const LibActiveSetAffine_s *rows, uint16_t count, uint16_t size)
{
    if ((count != 0u) && (rows == NULL))
    {
        return 0u;
    }
    for (uint16_t row = 0; row < count; ++row)
    {
        if (!isfinite(rows[row].offset))
        {
            return 0u;
        }
        for (uint16_t col = 0; col < size; ++col)
        {
            if (!isfinite(rows[row].coeff[col]))
            {
                return 0u;
            }
        }
    }
    return 1u;
}

static uint8_t AsValidProblem(const LibActiveSetProblem_s *problem)
{
    if ((problem == NULL) || (problem->n == 0u) || (problem->n > LIB_ACTIVE_SET_MAX_VAR) ||
        ((problem->ncones != 0u) && (problem->cones == NULL)) ||
        !AsValidRows(problem->eq, problem->meq, problem->n) ||
        !AsValidRows(problem->ineq, problem->mineq, problem->n))
    {
        return 0u;
    }
    for (uint16_t col = 0; col < problem->n; ++col)
    {
        if (!isfinite(problem->linear[col]) || !isfinite(problem->diagonal[col]) ||
            (problem->diagonal[col] < 0.0f))
        {
            return 0u;
        }
    }
    for (uint16_t idx = 0; idx < problem->ncones; ++idx)
    {
        const LibActiveSetCone_s *cone = &problem->cones[idx];
        if ((cone->dim == 0u) || (cone->dim > LIB_ACTIVE_SET_MAX_DIM) ||
            !AsValidRows(cone->rows, cone->dim, problem->n) || !AsValidRows(&cone->axis, 1u, problem->n))
        {
            return 0u;
        }
    }
    return 1u;
}

static LibActiveSetStatus_e AsScaleRow(const LibActiveSetWorkspace_s *ws, LibActiveSetAffine_s *row)
{
    for (uint16_t col = 0; col < ws->n; ++col)
    {
        row->coeff[col] *= ws->scale[col];
    }
    const float norm = sqrtf(AsDot(row->coeff, row->coeff, ws->n));
    if (!isfinite(norm) || !isfinite(row->offset))
    {
        return LIB_ACTIVE_SET_NUMERIC;
    }
    if (norm == 0.0f)
    {
        return LIB_ACTIVE_SET_CONFLICT;
    }
    const float inverse = 1.0f / norm;
    for (uint16_t col = 0; col < ws->n; ++col)
    {
        row->coeff[col] *= inverse;
    }
    row->offset *= inverse;
    return isfinite(row->offset) ? LIB_ACTIVE_SET_OK : LIB_ACTIVE_SET_NUMERIC;
}

static float AsDecompose(LibActiveSetWorkspace_s *ws, const LibActiveSetAffine_s *row)
{
    memcpy(ws->direction, row->coeff, ws->n * sizeof(float));
    memset(ws->projection, 0, ws->rank * sizeof(float));
    for (uint16_t pass = 0; pass < 2u; ++pass)
    {
        for (uint16_t idx = 0; idx < ws->rank; ++idx)
        {
            const float coeff = AsDot(ws->basis[idx], ws->direction, ws->n);
            ws->projection[idx] += coeff;
            for (uint16_t col = 0; col < ws->n; ++col)
            {
                ws->direction[col] -= coeff * ws->basis[idx][col];
            }
        }
    }
    return AsDot(ws->direction, ws->direction, ws->n);
}

static LibActiveSetStatus_e AsAppend(LibActiveSetWorkspace_s *ws, const LibActiveSetAffine_s *row, float norm_sq)
{
    const uint16_t idx = ws->rank;
    if ((idx >= ws->n) || !(norm_sq > AS_RANK_TOL * AS_RANK_TOL))
    {
        return LIB_ACTIVE_SET_NUMERIC;
    }
    const float norm = sqrtf(norm_sq);
    const float rhs = (-row->offset - AsDot(ws->projection, ws->rhs, idx)) / norm;
    if (!isfinite(rhs) || !isfinite(norm))
    {
        return LIB_ACTIVE_SET_NUMERIC;
    }
    ws->active[idx] = *row;
    ws->rhs[idx] = rhs;
    memcpy(ws->lower[idx], ws->projection, idx * sizeof(float));
    ws->lower[idx][idx] = norm;
    const float inverse = 1.0f / norm;
    for (uint16_t col = 0; col < ws->n; ++col)
    {
        ws->basis[idx][col] = ws->direction[col] * inverse;
    }
    ++ws->rank;
    return LIB_ACTIVE_SET_OK;
}

static LibActiveSetStatus_e AsDrop(LibActiveSetWorkspace_s *ws, uint16_t index)
{
    const uint16_t old_rank = ws->rank;
    ws->rank = index;
    for (uint16_t src = (uint16_t)(index + 1u); src < old_rank; ++src)
    {
        const float norm_sq = AsDecompose(ws, &ws->active[src]);
        if (AsAppend(ws, &ws->active[src], norm_sq) != LIB_ACTIVE_SET_OK)
        {
            return LIB_ACTIVE_SET_NUMERIC;
        }
    }
    return LIB_ACTIVE_SET_OK;
}

static LibActiveSetStatus_e AsBackSolve(const LibActiveSetWorkspace_s *ws, float *values)
{
    for (int row = (int)ws->rank - 1; row >= 0; --row)
    {
        float value = values[row];
        for (int col = row + 1; col < (int)ws->rank; ++col)
        {
            value -= ws->lower[col][row] * values[col];
        }
        values[row] = value / ws->lower[row][row];
        if (!isfinite(values[row]))
        {
            return LIB_ACTIVE_SET_NUMERIC;
        }
    }
    return LIB_ACTIVE_SET_OK;
}

static LibActiveSetStatus_e AsProject(LibActiveSetWorkspace_s *ws, float shift)
{
    memcpy(ws->point, ws->center, ws->n * sizeof(float));
    if (shift != 0.0f)
    {
        for (uint16_t col = 0; col < ws->n; ++col)
        {
            ws->point[col] -= shift * ws->pending.coeff[col];
        }
    }
    memset(ws->multiplier, 0, ws->rank * sizeof(float));
    for (uint16_t pass = 0; pass < 2u; ++pass)
    {
        for (uint16_t row = 0; row < ws->rank; ++row)
        {
            const float distance = AsDot(ws->basis[row], ws->point, ws->n) - ws->rhs[row];
            ws->multiplier[row] += distance;
            for (uint16_t col = 0; col < ws->n; ++col)
            {
                ws->point[col] -= distance * ws->basis[row][col];
            }
        }
    }
    for (uint16_t col = 0; col < ws->n; ++col)
    {
        ws->candidate[col] = ws->point[col] * ws->scale[col];
        if (!isfinite(ws->candidate[col]))
        {
            return LIB_ACTIVE_SET_NUMERIC;
        }
    }
    return AsBackSolve(ws, ws->multiplier);
}

static LibActiveSetStatus_e AsSeparate(LibActiveSetWorkspace_s *ws, const LibActiveSetProblem_s *problem,
                                        float *violation)
{
    *violation = 0.0f;
    for (uint16_t idx = 0; idx < problem->mineq; ++idx)
    {
        const float gap = AsEval(&problem->ineq[idx], ws->candidate, ws->n);
        if (!isfinite(gap))
        {
            return LIB_ACTIVE_SET_NUMERIC;
        }
        if (gap > *violation)
        {
            *violation = gap;
            ws->pending = problem->ineq[idx];
        }
    }
    for (uint16_t idx = 0; idx < problem->ncones; ++idx)
    {
        const LibActiveSetCone_s *cone = &problem->cones[idx];
        for (uint16_t row = 0; row < cone->dim; ++row)
        {
            ws->cone_value[row] = AsEval(&cone->rows[row], ws->candidate, ws->n);
        }
        const float norm = sqrtf(AsDot(ws->cone_value, ws->cone_value, cone->dim));
        const float gap = norm - AsEval(&cone->axis, ws->candidate, ws->n);
        if (!isfinite(gap))
        {
            return LIB_ACTIVE_SET_NUMERIC;
        }
        if (gap <= *violation)
        {
            continue;
        }
        *violation = gap;
        ws->pending.offset = -cone->axis.offset;
        for (uint16_t col = 0; col < ws->n; ++col)
        {
            ws->pending.coeff[col] = -cone->axis.coeff[col];
        }
        if (norm > 0.0f)
        {
            for (uint16_t row = 0; row < cone->dim; ++row)
            {
                const float weight = ws->cone_value[row] / norm;
                ws->pending.offset += weight * cone->rows[row].offset;
                for (uint16_t col = 0; col < ws->n; ++col)
                {
                    ws->pending.coeff[col] += weight * cone->rows[row].coeff[col];
                }
            }
        }
    }
    return LIB_ACTIVE_SET_OK;
}

static LibActiveSetStatus_e AsPivot(LibActiveSetWorkspace_s *ws, float *shift, LibActiveSetResult_s *result)
{
    const float norm_sq = AsDecompose(ws, &ws->pending);
    const uint8_t independent = (ws->rank < ws->n) && (norm_sq > AS_RANK_TOL * AS_RANK_TOL);
    const float gap = AsEval(&ws->pending, ws->point, ws->n);
    if (!isfinite(gap) || !isfinite(norm_sq))
    {
        return LIB_ACTIVE_SET_NUMERIC;
    }
    float step = independent ? gap / norm_sq : FLT_MAX;
    memcpy(ws->dual_step, ws->projection, ws->rank * sizeof(float));
    if (AsBackSolve(ws, ws->dual_step) != LIB_ACTIVE_SET_OK)
    {
        return LIB_ACTIVE_SET_NUMERIC;
    }
    uint16_t blocker = ws->rank;
    for (uint16_t idx = ws->fixed; idx < ws->rank; ++idx)
    {
        if (ws->dual_step[idx] > AS_RANK_TOL)
        {
            const float limit = fmaxf(0.0f, ws->multiplier[idx]) / ws->dual_step[idx];
            if (limit < step)
            {
                step = limit;
                blocker = idx;
            }
        }
    }
    if (blocker < ws->rank)
    {
        *shift += step;
        ++result->drops;
        return AsDrop(ws, blocker);
    }
    if (!independent)
    {
        return LIB_ACTIVE_SET_CONFLICT;
    }
    *shift = 0.0f;
    ++result->cuts;
    return AsAppend(ws, &ws->pending, norm_sq);
}

static LibActiveSetStatus_e AsCheckOptimality(LibActiveSetWorkspace_s *ws,
                                              const LibActiveSetProblem_s *problem,
                                              float tol,
                                              LibActiveSetResult_s *result)
{
    result->stationarity = 0.0f;
    result->objective = 0.0f;
    for (uint16_t row = ws->fixed; row < ws->rank; ++row)
    {
        const float slack = AsEval(&ws->active[row], ws->point, ws->n);
        if (!isfinite(slack) || (fabsf(slack * ws->multiplier[row]) > tol))
        {
            return LIB_ACTIVE_SET_NUMERIC;
        }
    }
    uint8_t moved = 0u;
    for (uint16_t col = 0; col < ws->n; ++col)
    {
        const float value = ws->candidate[col];
        const float gradient = problem->diagonal[col] * value + problem->linear[col];
        result->objective += (0.5f * problem->diagonal[col] * value + problem->linear[col]) * value;
        float dual = 0.0f;
        for (uint16_t row = 0; row < ws->rank; ++row)
        {
            const float weight = (row < ws->fixed) ? ws->multiplier[row] : fmaxf(0.0f, ws->multiplier[row]);
            dual += weight * ws->active[row].coeff[col];
        }
        const float residual = fabsf(gradient + dual / ws->scale[col]);
        if (!isfinite(residual) || !isfinite(result->objective))
        {
            return LIB_ACTIVE_SET_NUMERIC;
        }
        result->stationarity = fmaxf(result->stationarity, residual);
        if (problem->diagonal[col] == 0.0f)
        {
            const float center = ws->point[col] - ws->scale[col] * problem->linear[col];
            if (center != ws->center[col])
            {
                ws->center[col] = center;
                moved = 1u;
            }
        }
    }
    if (!moved && (result->stationarity > tol))
    {
        return LIB_ACTIVE_SET_NUMERIC;
    }
    return LIB_ACTIVE_SET_OK;
}

void LibActiveSetDefaultConfig(LibActiveSetConfig_s *cfg)
{
    if (cfg != NULL)
    {
        *cfg = (LibActiveSetConfig_s){.tol = 1.0e-4f, .proximal = 0.1f, .max_iter = 64u};
    }
}

LibActiveSetStatus_e LibActiveSetSolve(LibActiveSetWorkspace_s *ws,
                                       const LibActiveSetConfig_s *cfg,
                                       const LibActiveSetProblem_s *problem,
                                       float *solution,
                                       LibActiveSetResult_s *result)
{
    LibActiveSetResult_s local;
    if (result == NULL)
    {
        result = &local;
    }
    *result = (LibActiveSetResult_s){0};
    if ((ws == NULL) || (cfg == NULL) || (solution == NULL) || !AsValidProblem(problem) ||
        (cfg->max_iter == 0u) || !isfinite(cfg->tol) || (cfg->tol <= 0.0f) ||
        !isfinite(cfg->proximal) || (cfg->proximal <= 0.0f))
    {
        return LIB_ACTIVE_SET_ERR_ARG;
    }
    ws->n = problem->n;
    ws->rank = 0u;
    ws->fixed = 0u;
    for (uint16_t col = 0; col < ws->n; ++col)
    {
        const float diag = problem->diagonal[col];
        ws->scale[col] = 1.0f / sqrtf((diag > 0.0f) ? diag : cfg->proximal);
        ws->center[col] = -problem->linear[col] * ws->scale[col];
    }
    for (uint16_t idx = 0; idx < problem->meq; ++idx)
    {
        ws->pending = problem->eq[idx];
        const LibActiveSetStatus_e status = AsScaleRow(ws, &ws->pending);
        if (status == LIB_ACTIVE_SET_NUMERIC)
        {
            return status;
        }
        if (status == LIB_ACTIVE_SET_CONFLICT)
        {
            if (fabsf(ws->pending.offset) > cfg->tol)
            {
                return status;
            }
            continue;
        }
        const float norm_sq = AsDecompose(ws, &ws->pending);
        if ((ws->rank < ws->n) && (norm_sq > AS_RANK_TOL * AS_RANK_TOL))
        {
            if (AsAppend(ws, &ws->pending, norm_sq) != LIB_ACTIVE_SET_OK)
            {
                return LIB_ACTIVE_SET_NUMERIC;
            }
        }
    }
    ws->fixed = ws->rank;
    float shift = 0.0f;
    uint8_t pending = 0u;
    while (result->iterations < cfg->max_iter)
    {
        if ((cfg->should_cancel != NULL) && cfg->should_cancel(cfg->ctx))
        {
            return LIB_ACTIVE_SET_CANCELLED;
        }
        ++result->iterations;
        result->active = (uint16_t)(ws->rank - ws->fixed);
        if (AsProject(ws, shift) != LIB_ACTIVE_SET_OK)
        {
            return LIB_ACTIVE_SET_NUMERIC;
        }
        if (!pending)
        {
            uint16_t drop = ws->rank;
            float minimum = -cfg->tol;
            for (uint16_t idx = ws->fixed; idx < ws->rank; ++idx)
            {
                if (ws->multiplier[idx] < minimum)
                {
                    minimum = ws->multiplier[idx];
                    drop = idx;
                }
            }
            if (drop < ws->rank)
            {
                ++result->drops;
                if (AsDrop(ws, drop) != LIB_ACTIVE_SET_OK)
                {
                    return LIB_ACTIVE_SET_NUMERIC;
                }
                continue;
            }
            float eq_error = 0.0f;
            for (uint16_t idx = 0; idx < problem->meq; ++idx)
            {
                const float residual = fabsf(AsEval(&problem->eq[idx], ws->candidate, ws->n));
                if (!isfinite(residual))
                {
                    return LIB_ACTIVE_SET_NUMERIC;
                }
                eq_error = fmaxf(eq_error, residual);
            }
            if (eq_error > cfg->tol)
            {
                result->max_violation = eq_error;
                return LIB_ACTIVE_SET_CONFLICT;
            }
            float violation;
            if (AsSeparate(ws, problem, &violation) != LIB_ACTIVE_SET_OK)
            {
                return LIB_ACTIVE_SET_NUMERIC;
            }
            result->max_violation = fmaxf(eq_error, violation);
            if (violation <= cfg->tol)
            {
                if (AsCheckOptimality(ws, problem, cfg->tol, result) != LIB_ACTIVE_SET_OK)
                {
                    return LIB_ACTIVE_SET_NUMERIC;
                }
                if (result->stationarity <= cfg->tol)
                {
                    memcpy(solution, ws->candidate, ws->n * sizeof(float));
                    return LIB_ACTIVE_SET_OK;
                }
                continue;
            }
            const LibActiveSetStatus_e status = AsScaleRow(ws, &ws->pending);
            if (status != LIB_ACTIVE_SET_OK)
            {
                return status;
            }
        }
        const uint16_t previous_rank = ws->rank;
        const LibActiveSetStatus_e status = AsPivot(ws, &shift, result);
        if (status != LIB_ACTIVE_SET_OK)
        {
            return status;
        }
        pending = (uint8_t)(ws->rank < previous_rank);
    }
    return LIB_ACTIVE_SET_MAX_ITER;
}
