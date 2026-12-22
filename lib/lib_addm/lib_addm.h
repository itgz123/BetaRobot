#ifndef LIB_ADDM_H
#define LIB_ADDM_H

#include "../lib_socp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LIB_ADDM_MAX_ROWS 48u

typedef enum
{
    LIB_ADDM_OK = 0,
    LIB_ADDM_ERR_ARG = -1,
    LIB_ADDM_MAX_ITER = -2,
    LIB_ADDM_NUMERIC = -3,
    LIB_ADDM_CANCELLED = -4
} LibAddmStatus_e;

typedef struct
{
    float tol;
    float rho;
    float relaxation;
    uint16_t max_iter;
    uint8_t (*should_cancel)(void *ctx);
    void *ctx;
} LibAddmConfig_s;

typedef struct
{
    uint16_t iterations;
    float primal_residual;
    float stationarity;
    float max_violation;
} LibAddmResult_s;

typedef struct
{
    const LibSocpAffine_s *affine;
    float weight;
    uint8_t count;
    uint8_t columns[LIB_SOCP_MAX_VAR];
} LibAddmRow_s;

typedef struct
{
    uint16_t rows;
    LibAddmRow_s map[LIB_ADDM_MAX_ROWS];
    float factor[LIB_SOCP_MAX_VAR][LIB_SOCP_MAX_VAR];
    float point[LIB_SOCP_MAX_VAR];
    float gradient[LIB_SOCP_MAX_VAR];
    float value[LIB_ADDM_MAX_ROWS];
    float projected[LIB_ADDM_MAX_ROWS];
    float dual[LIB_ADDM_MAX_ROWS];
    float trial[LIB_ADDM_MAX_ROWS];
} LibAddmWorkspace_s;

void LibAddmDefaultConfig(LibAddmConfig_s *config);
LibAddmStatus_e LibAddmSolve(LibAddmWorkspace_s *ws, const LibAddmConfig_s *config,
                             const LibSocpProblem_s *problem, const float *initial,
                             float *solution, LibAddmResult_s *result);

#ifdef __cplusplus
}
#endif
#endif
