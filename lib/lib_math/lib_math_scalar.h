#ifndef LIB_MATH_SCALAR_H
#define LIB_MATH_SCALAR_H

#include "lib_math_const.h"
#include <math.h>
#include <stdbool.h>

static inline bool Lib_Math_IsFinite(float value)
{
    return isfinite(value) != 0;
}

static inline float Lib_Math_CopySign(float magnitude, float sign)
{
    return copysignf(magnitude, sign);
}

#endif
