#include "lib_constraint.h"
#include "lib_math_scalar.h"
#include <stddef.h>

#ifndef LIB_CONSTRAINT_STANDALONE
#include "app_cfg.h"
#endif
#ifdef LIB_CONSTRAINT_USED

bool LibConstraintBegin(LibConstraintRange_s *range, float minimum, float maximum)
{
    if (range == NULL)
    {
        return false;
    }
    *range = (LibConstraintRange_s){.min = minimum, .max = maximum, .valid = Lib_Math_IsFinite(minimum) && Lib_Math_IsFinite(maximum) && minimum <= maximum};
    return range->valid;
}

bool LibConstraintIntersect(LibConstraintRange_s *range, float minimum, float maximum, uint32_t source)
{
    if (range == NULL || !range->valid)
    {
        return false;
    }
    if (!Lib_Math_IsFinite(minimum) || !Lib_Math_IsFinite(maximum) || minimum > maximum)
    {
        range->valid = false;
        return false;
    }
    if (minimum > range->min)
    {
        range->min = minimum;
        range->min_source = source;
    }
    if (maximum < range->max)
    {
        range->max = maximum;
        range->max_source = source;
    }
    range->valid = range->min <= range->max;
    return range->valid;
}

bool LibConstraintClamp(const LibConstraintRange_s *range, float input, float *output)
{
    if (output == NULL)
    {
        return false;
    }
    if (range == NULL || !range->valid || !Lib_Math_IsFinite(input))
    {
        *output = 0.0f;
        return false;
    }
    *output = Lib_Math_Clamp(input, range->min, range->max);
    return true;
}

#endif
