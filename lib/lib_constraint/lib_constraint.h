#ifndef LIB_CONSTRAINT_H
#define LIB_CONSTRAINT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    float min;
    float max;
    uint32_t min_source;
    uint32_t max_source;
    bool valid;
} LibConstraintRange_s;

#ifdef __cplusplus
extern "C"
{
#endif

    bool LibConstraintBegin(LibConstraintRange_s *range, float minimum, float maximum);
    bool LibConstraintIntersect(LibConstraintRange_s *range, float minimum, float maximum, uint32_t source);
    bool LibConstraintClamp(const LibConstraintRange_s *range, float input, float *output);

#ifdef __cplusplus
}
#endif
#endif
