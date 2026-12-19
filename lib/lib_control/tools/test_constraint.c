#include "lib_constraint.h"
#include <assert.h>
#include "lib_math_scalar.h"

int main(void)
{
    LibConstraintRange_s range;
    float output;
    assert(LibConstraintBegin(&range, -5, 5));
    assert(LibConstraintIntersect(&range, -3, 5, 1));
    assert(LibConstraintIntersect(&range, -4, 3, 2));
    assert(range.min_source == 1 && range.max_source == 2);
    assert(LibConstraintClamp(&range, 4, &output) && output == 3);
    assert(LibConstraintIntersect(&range, 3, 4, 3));
    assert(!LibConstraintIntersect(&range, 4, 5, 4));
    assert(!LibConstraintIntersect(&range, 0, 5, 5));
    assert(!LibConstraintClamp(&range, 2, &output) && output == 0);
    assert(!LibConstraintBegin(&range, 1, NAN));
}
