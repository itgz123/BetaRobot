#include "lib_addm.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ADDM_PROXIMAL 1.0e-4f

void LibAddmDefaultConfig(LibAddmConfig_s *config)
{
    if (config != NULL)
    {
        *config = (LibAddmConfig_s){.tol = 1.0e-4f, .rho = 1.0f, .relaxation = 1.6f, .max_iter = 256u};
    }
}

static float AddmEval(const LibAddmRow_s *row, const float *point)
{
    float value = row->affine->offset;
    for (unsigned idx = 0; idx < row->count; ++idx)
    {
        const unsigned col = row->columns[idx];
        value += row->affine->coeff[col] * point[col];
    }
    return value;
}

static void AddmAccumulate(const LibAddmRow_s *row, float value, float *dest)
{
    const float multiplier = row->weight * value;
    for (unsigned idx = 0; idx < row->count; ++idx)
    {
        const unsigned col = row->columns[idx];
        dest[col] += multiplier * row->affine->coeff[col];
    }
}

static LibAddmStatus_e AddmBlock(LibAddmWorkspace_s *ws, unsigned size, float rho,
                                 const LibSocpAffine_s *first, const LibSocpAffine_s *rest, unsigned dim)
{
    const unsigned start = ws->rows;
    if (start + dim + 1u > LIB_ADDM_MAX_ROWS)
    {
        return LIB_ADDM_ERR_ARG;
    }
    float scale = 1.0f;
    for (unsigned idx = 0; idx <= dim; ++idx)
    {
        const LibSocpAffine_s *affine = (idx == 0u) ? first : &rest[idx - 1u];
        LibAddmRow_s *row = &ws->map[ws->rows++];
        row->affine = affine;
        row->count = 0u;
        if (!isfinite(affine->offset)) return LIB_ADDM_ERR_ARG;
        float norm_sq = 0.0f;
        for (unsigned col = 0; col < size; ++col)
        {
            const float coeff = affine->coeff[col];
            if (!isfinite(coeff)) return LIB_ADDM_ERR_ARG;
            if (coeff != 0.0f)
            {
                row->columns[row->count++] = (uint8_t)col;
                norm_sq += coeff * coeff;
            }
        }
        if (!isfinite(norm_sq)) return LIB_ADDM_NUMERIC;
        scale = fmaxf(scale, norm_sq);
    }
    const float weight = rho / scale;
    if (!isfinite(weight) || weight <= 0.0f) return LIB_ADDM_NUMERIC;
    for (unsigned idx = start; idx < ws->rows; ++idx)
    {
        LibAddmRow_s *row = &ws->map[idx];
        row->weight = weight;
        ws->projected[idx] = AddmEval(row, ws->point);
        ws->dual[idx] = 0.0f;
        for (unsigned outer = 0; outer < row->count; ++outer)
        {
            const unsigned dest = row->columns[outer];
            const float scaled = weight * row->affine->coeff[dest];
            for (unsigned inner = 0; inner <= outer; ++inner)
            {
                const unsigned col = row->columns[inner];
                ws->factor[dest][col] += scaled * row->affine->coeff[col];
            }
        }
    }
    return LIB_ADDM_OK;
}

static LibAddmStatus_e AddmPrepare(LibAddmWorkspace_s *ws, const LibSocpProblem_s *problem,
                                   const float *initial, float rho)
{
    const unsigned size = problem->n;
    ws->rows = 0u;
    for (unsigned col = 0; col < size; ++col)
    {
        ws->point[col] = (initial != NULL) ? initial[col] : 0.0f;
        if (!isfinite(ws->point[col]) || !isfinite(problem->linear[col]) ||
            !isfinite(problem->diagonal[col]) || problem->diagonal[col] < 0.0f)
        {
            return LIB_ADDM_ERR_ARG;
        }
        memset(ws->factor[col], 0, col * sizeof(float));
        ws->factor[col][col] = problem->diagonal[col] + ADDM_PROXIMAL;
    }
    for (unsigned idx = 0; idx < problem->meq + problem->mineq; ++idx)
    {
        const int equality = idx < problem->meq;
        const LibSocpAffine_s *row = equality ? &problem->eq[idx] : &problem->ineq[idx - problem->meq];
        const LibAddmStatus_e status = AddmBlock(ws, size, equality ? 4.0f * rho : rho, row, NULL, 0u);
        if (status != LIB_ADDM_OK) return status;
    }
    for (unsigned idx = 0; idx < problem->ncones; ++idx)
    {
        const LibSocpCone_s *cone = &problem->cones[idx];
        if (cone->dim == 0u || cone->dim > LIB_SOCP_MAX_DIM || cone->rows == NULL) return LIB_ADDM_ERR_ARG;
        const LibAddmStatus_e status = AddmBlock(ws, size, rho, &cone->axis, cone->rows, cone->dim);
        if (status != LIB_ADDM_OK) return status;
    }
    for (unsigned row = 0; row < size; ++row)
    {
        for (unsigned col = 0; col <= row; ++col)
        {
            float entry = ws->factor[row][col];
            for (unsigned prev = 0; prev < col; ++prev)
            {
                entry -= ws->factor[row][prev] * ws->factor[col][prev];
            }
            if (!isfinite(entry) || (row == col && entry <= 0.0f)) return LIB_ADDM_NUMERIC;
            ws->factor[row][col] = (row == col) ? 1.0f / sqrtf(entry) : entry * ws->factor[col][col];
        }
    }
    return LIB_ADDM_OK;
}

static void AddmPrimalStep(LibAddmWorkspace_s *ws, const LibSocpProblem_s *problem)
{
    const unsigned size = problem->n;
    for (unsigned col = 0; col < size; ++col)
    {
        ws->point[col] = ADDM_PROXIMAL * ws->point[col] - problem->linear[col];
    }
    for (unsigned idx = 0; idx < ws->rows; ++idx)
    {
        const LibAddmRow_s *row = &ws->map[idx];
        AddmAccumulate(row, ws->projected[idx] - ws->dual[idx] - row->affine->offset, ws->point);
    }
    for (unsigned row = 0; row < size; ++row)
    {
        float value = ws->point[row];
        for (unsigned col = 0; col < row; ++col)
        {
            value -= ws->factor[row][col] * ws->point[col];
        }
        ws->point[row] = value * ws->factor[row][row];
    }
    for (unsigned row = size; row-- > 0u;)
    {
        const float value = ws->point[row] * ws->factor[row][row];
        ws->point[row] = value;
        for (unsigned col = 0; col < row; ++col)
        {
            ws->point[col] -= ws->factor[row][col] * value;
        }
    }
}

static LibAddmStatus_e AddmProject(LibAddmWorkspace_s *ws, const LibSocpProblem_s *problem, float relaxation)
{
    for (unsigned idx = 0; idx < ws->rows; ++idx)
    {
        const float value = AddmEval(&ws->map[idx], ws->point);
        ws->value[idx] = value;
        ws->trial[idx] = ws->dual[idx] + relaxation * value + (1.0f - relaxation) * ws->projected[idx];
        if (!isfinite(ws->trial[idx])) return LIB_ADDM_NUMERIC;
    }
    unsigned start = 0u;
    for (; start < problem->meq; ++start) ws->projected[start] = 0.0f;
    for (; start < problem->meq + problem->mineq; ++start)
    {
        ws->projected[start] = fminf(ws->trial[start], 0.0f);
    }
    for (unsigned idx = 0; idx < problem->ncones; ++idx)
    {
        const unsigned end = start + 1u + problem->cones[idx].dim;
        const float axis = ws->trial[start];
        float norm_sq = 0.0f;
        for (unsigned row = start + 1u; row < end; ++row) norm_sq += ws->trial[row] * ws->trial[row];
        if (!isfinite(norm_sq)) return LIB_ADDM_NUMERIC;
        const float norm = sqrtf(norm_sq);
        float scale;
        if (ws->map[start].count == 0u && problem->cones[idx].axis.offset >= 0.0f)
        {
            const float radius = problem->cones[idx].axis.offset;
            ws->projected[start] = radius;
            scale = (norm <= radius) ? 1.0f : radius / norm;
        }
        else if (norm <= axis)
        {
            ws->projected[start] = axis;
            scale = 1.0f;
        }
        else if (norm <= -axis)
        {
            ws->projected[start] = 0.0f;
            scale = 0.0f;
        }
        else
        {
            ws->projected[start] = 0.5f * (norm + axis);
            scale = ws->projected[start] / norm;
        }
        for (unsigned row = start + 1u; row < end; ++row) ws->projected[row] = scale * ws->trial[row];
        start = end;
    }
    for (unsigned idx = 0; idx < ws->rows; ++idx) ws->dual[idx] = ws->trial[idx] - ws->projected[idx];
    return LIB_ADDM_OK;
}

static LibAddmStatus_e AddmCheck(LibAddmWorkspace_s *ws, const LibSocpProblem_s *problem,
                                 float tol, LibAddmResult_s *result)
{
    for (unsigned col = 0; col < problem->n; ++col)
    {
        if (!isfinite(ws->point[col])) return LIB_ADDM_NUMERIC;
        ws->gradient[col] = problem->diagonal[col] * ws->point[col] + problem->linear[col];
    }
    float primal = 0.0f;
    float stationarity = 0.0f;
    for (unsigned idx = 0; idx < ws->rows; ++idx)
    {
        primal = fmaxf(primal, fabsf(ws->value[idx] - ws->projected[idx]));
        AddmAccumulate(&ws->map[idx], ws->dual[idx], ws->gradient);
    }
    for (unsigned col = 0; col < problem->n; ++col)
    {
        if (!isfinite(ws->gradient[col])) return LIB_ADDM_NUMERIC;
        stationarity = fmaxf(stationarity, fabsf(ws->gradient[col]));
    }
    float violation = 0.0f;
    unsigned start = 0u;
    for (; start < problem->meq; ++start) violation = fmaxf(violation, fabsf(ws->value[start]));
    for (; start < problem->meq + problem->mineq; ++start) violation = fmaxf(violation, ws->value[start]);
    for (unsigned idx = 0; idx < problem->ncones; ++idx)
    {
        const unsigned end = start + 1u + problem->cones[idx].dim;
        float norm_sq = 0.0f;
        for (unsigned row = start + 1u; row < end; ++row) norm_sq += ws->value[row] * ws->value[row];
        violation = fmaxf(violation, sqrtf(norm_sq) - ws->value[start]);
        start = end;
    }
    result->primal_residual = primal;
    result->stationarity = stationarity;
    result->max_violation = violation;
    return (primal <= tol && stationarity <= tol && violation <= tol) ? LIB_ADDM_OK : LIB_ADDM_MAX_ITER;
}

LibAddmStatus_e LibAddmSolve(LibAddmWorkspace_s *ws, const LibAddmConfig_s *config,
                             const LibSocpProblem_s *problem, const float *initial,
                             float *solution, LibAddmResult_s *result)
{
    LibAddmResult_s local;
    if (result == NULL) result = &local;
    *result = (LibAddmResult_s){0};
    if (ws == NULL || config == NULL || problem == NULL || solution == NULL ||
        problem->n == 0u || problem->n > LIB_SOCP_MAX_VAR ||
        (unsigned)problem->meq + problem->mineq + 2u * problem->ncones > LIB_ADDM_MAX_ROWS ||
        (problem->meq && problem->eq == NULL) || (problem->mineq && problem->ineq == NULL) ||
        (problem->ncones && problem->cones == NULL) || config->max_iter == 0u ||
        !isfinite(config->tol) || config->tol <= 0.0f || !isfinite(config->rho) || config->rho <= 0.0f ||
        !isfinite(config->relaxation) || config->relaxation <= 0.0f || config->relaxation >= 2.0f)
    {
        return LIB_ADDM_ERR_ARG;
    }
    LibAddmStatus_e status = AddmPrepare(ws, problem, initial, config->rho);
    if (status != LIB_ADDM_OK) return status;
    while (result->iterations < config->max_iter)
    {
        if (config->should_cancel != NULL && config->should_cancel(config->ctx)) return LIB_ADDM_CANCELLED;
        ++result->iterations;
        AddmPrimalStep(ws, problem);
        status = AddmProject(ws, problem, config->relaxation);
        if (status != LIB_ADDM_OK) return status;
        if (result->iterations % 4u == 0u || result->iterations == config->max_iter)
        {
            status = AddmCheck(ws, problem, config->tol, result);
            if (status == LIB_ADDM_OK)
            {
                memcpy(solution, ws->point, problem->n * sizeof(float));
                return LIB_ADDM_OK;
            }
            if (status != LIB_ADDM_MAX_ITER) return status;
        }
    }
    return LIB_ADDM_MAX_ITER;
}
