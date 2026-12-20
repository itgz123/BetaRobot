#ifndef LIB_LQR_STANDALONE
#include "app_cfg.h"
#endif

#include "lib_lqr.h"

#ifdef LIB_LQR_USED

#include "lib_lqr_internal.h"
#include <string.h>

static int ValidLimits(const float *limits, size_t count)
{
    if (limits == NULL)
        return 1;
    for (size_t index = 0; index < count; ++index)
        if (!isfinite(limits[index]) || limits[index] < 0.0f)
            return 0;
    return 1;
}

static float Limit(float value, const float *limits, size_t index)
{
    if (limits == NULL)
        return value;
    const float bound = limits[index];
    return value > bound ? bound : (value < -bound ? -bound : value);
}

LibLqrStatus_e LibLqrInit(LibLqrInstance_s *inst, const LibLqrConfig_s *cfg, const float *gain, float *storage, size_t storage_count)
{
    if (inst == NULL || !LqrValidConfig(cfg) || gain == NULL || storage == NULL || !ValidLimits(cfg->integral_limit, cfg->integral_dim) ||
        !ValidLimits(cfg->output_limit, cfg->input_dim))
        return LIB_LQR_ERR_ARG;
    if (storage_count < LIB_LQR_RUNTIME_SIZE(cfg->input_dim, cfg->integral_dim))
        return LIB_LQR_ERR_SIZE;
    if (!LqrFiniteArray(gain, (size_t)cfg->input_dim * (cfg->state_dim + cfg->integral_dim)))
        return LIB_LQR_ERR_NUMERIC;
    *inst = (LibLqrInstance_s){.cfg = *cfg, .gain = gain, .storage = storage};
    LibLqrReset(inst);
    return LIB_LQR_OK;
}

void LibLqrReset(LibLqrInstance_s *inst)
{
    if (inst != NULL && inst->storage != NULL)
        memset(inst->storage, 0, LIB_LQR_RUNTIME_SIZE(inst->cfg.input_dim, inst->cfg.integral_dim) * sizeof(float));
}

static float ErrorDot(const float *row, const float *state, const float *ref, size_t count)
{
    float sum = 0.0f;
    for (size_t col = 0; col < count; ++col)
        sum += row[col] * (state[col] - (ref != NULL ? ref[col] : 0.0f));
    return sum;
}

LibLqrStatus_e LibLqrCalculate(LibLqrInstance_s *inst, const float *state, const float *ref, const float *ff, float *output)
{
    if (inst == NULL || inst->storage == NULL || inst->gain == NULL || state == NULL || output == NULL)
        return LIB_LQR_ERR_ARG;
    const LibLqrConfig_s *cfg = &inst->cfg;
    const size_t states = cfg->state_dim, integrals = cfg->integral_dim;
    float *integral = inst->storage;
    float *next = integral + integrals;
    float *command = next + integrals;
    for (size_t row = 0; row < cfg->input_dim; ++row)
    {
        const float *gain = inst->gain + row * (states + integrals);
        float value = (ff != NULL ? ff[row] : 0.0f) - ErrorDot(gain, state, ref, states);
        for (size_t col = 0; col < integrals; ++col)
            value -= gain[states + col] * integral[col];
        if (!isfinite(value))
            return LIB_LQR_ERR_NUMERIC;
        command[row] = Limit(value, cfg->output_limit, row);
    }
    for (size_t row = 0; row < integrals; ++row)
    {
        const float value = integral[row] + cfg->dt * ErrorDot(cfg->integral_map + row * states, state, ref, states);
        if (!isfinite(value))
            return LIB_LQR_ERR_NUMERIC;
        next[row] = Limit(value, cfg->integral_limit, row);
    }
    memcpy(integral, next, integrals * sizeof(float));
    memcpy(output, command, cfg->input_dim * sizeof(float));
    return LIB_LQR_OK;
}

#endif
