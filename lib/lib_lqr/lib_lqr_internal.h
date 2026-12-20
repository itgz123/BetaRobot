#ifndef LIB_LQR_INTERNAL_H
#define LIB_LQR_INTERNAL_H

#include "lib_lqr.h"
#include <math.h>

static inline int LqrFiniteArray(const float *values, size_t count)
{
    for (size_t index = 0; index < count; ++index)
        if (!isfinite(values[index]))
            return 0;
    return 1;
}

static inline int LqrValidConfig(const LibLqrConfig_s *cfg)
{
    return cfg != NULL && cfg->state_dim != 0 && cfg->input_dim != 0 &&
           (cfg->integral_dim == 0 ||
            (cfg->integral_map != NULL && isfinite(cfg->dt) && cfg->dt > 0.0f && LqrFiniteArray(cfg->integral_map, cfg->integral_dim * cfg->state_dim)));
}

#endif
