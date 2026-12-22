#ifndef LIB_ACTIVE_SET_H
#define LIB_ACTIVE_SET_H

#include "../lib_socp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LIB_ACTIVE_SET_MAX_VAR LIB_SOCP_MAX_VAR
#define LIB_ACTIVE_SET_MAX_DIM LIB_SOCP_MAX_DIM

typedef enum
{
    LIB_ACTIVE_SET_OK = 0,
    LIB_ACTIVE_SET_ERR_ARG = -1,
    LIB_ACTIVE_SET_MAX_ITER = -2,
    LIB_ACTIVE_SET_NUMERIC = -3,
    LIB_ACTIVE_SET_CANCELLED = -4,
    LIB_ACTIVE_SET_CONFLICT = -5
} LibActiveSetStatus_e;

typedef LibSocpAffine_s LibActiveSetAffine_s;
typedef LibSocpCone_s LibActiveSetCone_s;
typedef LibSocpProblem_s LibActiveSetProblem_s;

typedef struct
{
    float tol;
    float proximal;
    uint16_t max_iter;
    uint8_t (*should_cancel)(void *ctx);
    void *ctx;
} LibActiveSetConfig_s;

typedef struct
{
    uint16_t iterations;
    uint16_t cuts;
    uint16_t drops;
    uint16_t active;
    float objective;
    float max_violation;
    float stationarity;
} LibActiveSetResult_s;

typedef struct
{
    uint16_t n;
    uint16_t rank;
    uint16_t fixed;
    LibActiveSetAffine_s active[LIB_ACTIVE_SET_MAX_VAR];
    LibActiveSetAffine_s pending;
    float basis[LIB_ACTIVE_SET_MAX_VAR][LIB_ACTIVE_SET_MAX_VAR];
    float lower[LIB_ACTIVE_SET_MAX_VAR][LIB_ACTIVE_SET_MAX_VAR];
    float rhs[LIB_ACTIVE_SET_MAX_VAR];
    float scale[LIB_ACTIVE_SET_MAX_VAR];
    float center[LIB_ACTIVE_SET_MAX_VAR];
    float point[LIB_ACTIVE_SET_MAX_VAR];
    float candidate[LIB_ACTIVE_SET_MAX_VAR];
    float multiplier[LIB_ACTIVE_SET_MAX_VAR];
    float direction[LIB_ACTIVE_SET_MAX_VAR];
    float projection[LIB_ACTIVE_SET_MAX_VAR];
    float dual_step[LIB_ACTIVE_SET_MAX_VAR];
    float cone_value[LIB_ACTIVE_SET_MAX_DIM];
} LibActiveSetWorkspace_s;

void LibActiveSetDefaultConfig(LibActiveSetConfig_s *cfg);
LibActiveSetStatus_e LibActiveSetSolve(LibActiveSetWorkspace_s *ws,
                                       const LibActiveSetConfig_s *cfg,
                                       const LibActiveSetProblem_s *problem,
                                       float *solution,
                                       LibActiveSetResult_s *result);

#ifdef __cplusplus
}
#endif
#endif
