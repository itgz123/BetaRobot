#ifndef LIB_SOCP_H
#define LIB_SOCP_H

#include <stdint.h>

#define LIB_SOCP_MAX_VAR 16u
#define LIB_SOCP_MAX_DIM 16u

typedef struct
{
    float coeff[LIB_SOCP_MAX_VAR];
    float offset;
} LibSocpAffine_s;

typedef struct
{
    uint16_t dim;
    const LibSocpAffine_s *rows;
    LibSocpAffine_s axis;
} LibSocpCone_s;

typedef struct
{
    uint16_t n;
    uint16_t meq;
    uint16_t mineq;
    uint16_t ncones;
    float diagonal[LIB_SOCP_MAX_VAR];
    float linear[LIB_SOCP_MAX_VAR];
    const LibSocpAffine_s *eq;
    const LibSocpAffine_s *ineq;
    const LibSocpCone_s *cones;
} LibSocpProblem_s;

#endif
