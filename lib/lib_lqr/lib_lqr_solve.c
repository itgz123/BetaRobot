#ifndef LIB_LQR_STANDALONE
#include "app_cfg.h"
#endif

#include "lib_lqr.h"

#ifdef LIB_LQR_USED

#include "lib_lqr_internal.h"
#include <float.h>
#include <string.h>

static void Multiply(double *result, const double *left, const double *right, size_t rows, size_t inner, size_t cols)
{
    for (size_t row = 0; row < rows; ++row)
        for (size_t col = 0; col < cols; ++col)
        {
            double sum = 0.0;
            for (size_t index = 0; index < inner; ++index)
                sum += left[row * inner + index] * right[index * cols + col];
            result[row * cols + col] = sum;
        }
}

static int Cholesky(double *matrix, size_t dim, int allow_semidefinite)
{
    for (size_t row = 0; row < dim; ++row)
        for (size_t col = 0; col <= row; ++col)
        {
            double value = matrix[row * dim + col];
            const double tolerance = allow_semidefinite ? fabs(value) * (double)dim * DBL_EPSILON : 0.0;
            for (size_t index = 0; index < col; ++index)
                value -= matrix[row * dim + index] * matrix[col * dim + index];
            if (!isfinite(value))
                return 0;
            if (row == col)
            {
                if (value < -tolerance || (!allow_semidefinite && value <= 0.0))
                    return 0;
                matrix[row * dim + col] = value > tolerance ? sqrt(value) : 0.0;
            }
            else if (matrix[col * dim + col] > 0.0)
                matrix[row * dim + col] = value / matrix[col * dim + col];
            else if (fabs(value) > tolerance)
                return 0;
            else
                matrix[row * dim + col] = 0.0;
        }
    return 1;
}

static int ValidWeight(const float *weight, double *scratch, size_t dim, int allow_semidefinite)
{
    for (size_t row = 0; row < dim; ++row)
        for (size_t col = 0; col <= row; ++col)
        {
            const float value = weight[row * dim + col];
            if (!isfinite(value) || value != weight[col * dim + row])
                return 0;
            scratch[row * dim + col] = value;
        }
    return Cholesky(scratch, dim, allow_semidefinite);
}

static void SolveFactored(const double *lower, const double *rhs, double *solution, size_t rows, size_t cols)
{
    for (size_t col = 0; col < cols; ++col)
    {
        for (size_t row = 0; row < rows; ++row)
        {
            double value = rhs[row * cols + col];
            for (size_t index = 0; index < row; ++index)
                value -= lower[row * rows + index] * solution[index * cols + col];
            solution[row * cols + col] = value / lower[row * rows + row];
        }
        for (size_t row = rows; row-- > 0;)
        {
            double value = solution[row * cols + col];
            for (size_t index = row + 1; index < rows; ++index)
                value -= lower[index * rows + row] * solution[index * cols + col];
            solution[row * cols + col] = value / lower[row * rows + row];
        }
    }
}

static void BuildModel(const LibLqrConfig_s *cfg, const LibLqrDesign_s *design, double *transition, double *input)
{
    const size_t states = cfg->state_dim, inputs = cfg->input_dim, dim = states + cfg->integral_dim;
    memset(transition, 0, dim * dim * sizeof(double));
    memset(input, 0, dim * inputs * sizeof(double));
    for (size_t row = 0; row < states; ++row)
        for (size_t col = 0; col < states; ++col)
            transition[row * dim + col] = design->state_matrix[row * states + col];
    for (size_t index = 0; index < states * inputs; ++index)
        input[index] = design->input_matrix[index];
    for (size_t row = states; row < dim; ++row)
    {
        for (size_t col = 0; col < states; ++col)
            transition[row * dim + col] = (double)cfg->dt * cfg->integral_map[(row - states) * states + col];
        transition[row * dim + row] = 1.0;
    }
}

/** @brief 用实际交付的 float K 检查闭环：若某次幂的无穷范数 < 1，则谱半径 < 1。 */
static int StableClosedLoop(double *transition, const double *input, double *candidate, double *scratch, size_t dim, size_t inputs)
{
    for (size_t index = 0; index < inputs * dim; ++index)
    {
        if (!isfinite(candidate[index]) || fabs(candidate[index]) > FLT_MAX)
            return 0;
        candidate[index] = (float)candidate[index];
    }
    Multiply(scratch, input, candidate, dim, inputs, dim);
    for (size_t index = 0; index < dim * dim; ++index)
        transition[index] -= scratch[index];
    for (unsigned power = 0; power < 32; ++power)
    {
        double norm = 0.0;
        for (size_t row = 0; row < dim; ++row)
        {
            double sum = 0.0;
            for (size_t col = 0; col < dim; ++col)
                sum += fabs(transition[row * dim + col]);
            if (!isfinite(sum))
                return 0;
            norm = fmax(norm, sum);
        }
        if (norm < 1.0)
            return 1;
        Multiply(scratch, transition, transition, dim, dim, dim);
        double *swap = scratch;
        scratch = transition;
        transition = swap;
    }
    return 0;
}

/**
 * @warning DARE 定点迭代不是实时控制步骤。小采样周期、慢模态和积分增广都可能使收敛变慢；
 * max_iterations 只限制轮数，不保证在一拍内算完。应离线算好 K，实时路径只调用 LibLqrCalculate。
 */
LibLqrStatus_e LibLqrSolveGain(const LibLqrConfig_s *cfg, const LibLqrDesign_s *design, double *workspace, size_t workspace_count, float *gain,
                               uint32_t *iterations)
{
    if (iterations != NULL)
        *iterations = 0;
    if (!LqrValidConfig(cfg) || design == NULL || workspace == NULL || gain == NULL || design->state_matrix == NULL || design->input_matrix == NULL ||
        design->state_weight == NULL || design->input_weight == NULL || design->max_iterations == 0 || !isfinite(design->tolerance) ||
        design->tolerance <= 0.0 || design->tolerance >= 1.0)
        return LIB_LQR_ERR_ARG;
    const size_t states = cfg->state_dim, inputs = cfg->input_dim, dim = states + cfg->integral_dim;
    if (workspace_count < LIB_LQR_SOLVER_SIZE(dim, inputs))
        return LIB_LQR_ERR_SIZE;
    if (!LqrFiniteArray(design->state_matrix, states * states) || !LqrFiniteArray(design->input_matrix, states * inputs))
        return LIB_LQR_ERR_NUMERIC;

    double *transition = workspace;
    double *input = transition + dim * dim;
    double *cost = input + dim * inputs;
    double *cost_transition = cost + dim * dim;
    double *cost_input = cost_transition + dim * dim;
    double *candidate = cost_input + dim * inputs;
    double *factor = candidate + inputs * dim;
    if (!ValidWeight(design->state_weight, cost, dim, 1) || !ValidWeight(design->input_weight, factor, inputs, 0))
        return LIB_LQR_ERR_WEIGHT;

    BuildModel(cfg, design, transition, input);
    for (size_t index = 0; index < dim * dim; ++index)
        cost[index] = design->state_weight[index];

    for (uint32_t step = 0; step < design->max_iterations; ++step)
    {
        if (iterations != NULL)
            *iterations = step + 1;
        Multiply(cost_transition, cost, transition, dim, dim, dim);
        Multiply(cost_input, cost, input, dim, dim, inputs);
        for (size_t row = 0; row < inputs; ++row)
            for (size_t col = 0; col <= row; ++col)
            {
                double value = design->input_weight[row * inputs + col];
                for (size_t index = 0; index < dim; ++index)
                    value += input[index * inputs + row] * cost_input[index * inputs + col];
                factor[row * inputs + col] = value;
            }
        if (!Cholesky(factor, inputs, 0))
            return LIB_LQR_ERR_NUMERIC;

        double *rhs = cost_input;
        for (size_t row = 0; row < inputs; ++row)
            for (size_t col = 0; col < dim; ++col)
            {
                double value = 0.0;
                for (size_t index = 0; index < dim; ++index)
                    value += input[index * inputs + row] * cost_transition[index * dim + col];
                rhs[row * dim + col] = value;
            }
        SolveFactored(factor, rhs, candidate, inputs, dim);

        int converged = 1;
        for (size_t row = 0; row < dim; ++row)
            for (size_t col = 0; col <= row; ++col)
            {
                double value = design->state_weight[row * dim + col];
                for (size_t index = 0; index < dim; ++index)
                    value += transition[index * dim + row] * cost_transition[index * dim + col];
                for (size_t index = 0; index < inputs; ++index)
                    value -= rhs[index * dim + row] * candidate[index * dim + col];
                if (!isfinite(value))
                    return LIB_LQR_ERR_NUMERIC;
                const double scale = fmax(fabs(cost[row * dim + row]), fabs(cost[col * dim + col]));
                if (fabs(value - cost[row * dim + col]) > design->tolerance * scale)
                    converged = 0;
                cost[row * dim + col] = cost[col * dim + row] = value;
            }
        if (converged)
        {
            if (!StableClosedLoop(transition, input, candidate, cost_transition, dim, inputs))
                return LIB_LQR_ERR_UNSTABLE;
            for (size_t index = 0; index < inputs * dim; ++index)
                gain[index] = (float)candidate[index];
            return LIB_LQR_OK;
        }
    }
    return LIB_LQR_ERR_CONVERGENCE;
}

#endif
