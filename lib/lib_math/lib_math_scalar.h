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

/** @brief 单精度双曲正切，输入为无量纲数，输出范围 [-1, 1]。 */
static inline float Lib_Math_Tanh(float value)
{
    return tanhf(value);
}

/** @brief 单精度幂函数，返回 base 的 exponent 次方。 */
static inline float Lib_Math_Pow(float base, float exponent)
{
    return powf(base, exponent);
}

#endif
