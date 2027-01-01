/**
 * @file lib_ipm.h
 * @brief 通用原对偶内点法（IPM）求解器
 *
 * 求解通用光滑凸问题：
 *     min  f(x)
 *     s.t. h(x) = 0          (meq 条)
 *          g(x) <= 0         (mineq 条)
 *
 * 说明：
 *   - 求解器只负责原对偶 IPM 的 KKT/步长/残差/收敛；目标函数、等式与不等式
 *     及其一/二阶导数由调用方通过回调提供。
 *   - h(x) 的雅可比必须行满秩（调用方负责线性等式的降秩/一致性检查，或保证
 *     非线性等式的独立性）；求解器不替调用方做等式降秩。
 *   - 目标/约束二阶导通过 eval_hessian 提供：
 *       H_L = Hess f(x) + Σ y_i Hess h_i(x) + Σ λ_j Hess g_j(x)
 *     求解器在此基础上加 Jgᵀ diag(λ/s) Jg 和 hess_reg；回调里不要再加这一项。
 *   - 无 heap、无全局状态；工作区由调用方静态/栈上分配后传入。
 *   - 标量类型见 lib_ipm_config.h 的 LIB_IPM_USE_DOUBLE。
 */
#ifndef __LIB_IPM_H
#define __LIB_IPM_H

#include "lib_ipm_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    LIB_IPM_OK = 0,          /* 收敛或早停成功 */
    LIB_IPM_ERR_ARG = -1,    /* 参数/回调/维数非法 */
    LIB_IPM_MAX_ITER = -2,   /* 达到最大迭代仍未收敛 */
    LIB_IPM_NUMERIC = -3,    /* Cholesky/数值失败 */
    LIB_IPM_CANCELLED = -4,
} LibIpmStatus_e;

/* 目标梯度 grad = ∇f(x)，长度 n */
typedef void (*LibIpmGradFn)(void *ctx,
                             const lib_ipm_real_t *x,
                             lib_ipm_real_t *grad);

/* 拉格朗日 Hessian：H = Hess f + Σ y_i Hess h_i + Σ λ_j Hess g_j
 * 不包含 Jgᵀ diag(λ/s) Jg，也不包含 hess_reg。
 * H 为 n×n，行步长为 LIB_IPM_MAX_VAR（即写 hess[i][j]）。 */
typedef void (*LibIpmHessFn)(void *ctx,
                             const lib_ipm_real_t *x,
                             const lib_ipm_real_t *y,
                             const lib_ipm_real_t *lambda,
                             lib_ipm_real_t (*hess)[LIB_IPM_MAX_VAR]);

/* 等式 h(x) 及雅可比 J = ∂h/∂x；h 长度 meq，J 为 meq×n，J 的行步长为
 * LIB_IPM_MAX_VAR（即写 J[j][i]）。meq>0 时必填；meq==0 时可为 NULL。 */
typedef void (*LibIpmEqFn)(void *ctx,
                           const lib_ipm_real_t *x,
                           lib_ipm_real_t *h,
                           lib_ipm_real_t (*J)[LIB_IPM_MAX_VAR]);

/* 不等式 g(x) 及雅可比 Jg = ∂g/∂x；g 长度 mineq，Jg 为 mineq×n，行步长为
 * LIB_IPM_MAX_VAR（即写 Jg[j][i]）。mineq>0 时必填；mineq==0 时可为 NULL。 */
typedef void (*LibIpmIneqFn)(void *ctx,
                             const lib_ipm_real_t *x,
                             lib_ipm_real_t *g,
                             lib_ipm_real_t (*Jg)[LIB_IPM_MAX_VAR]);

/* 可选早停回调：在每轮计算完原始残差后调用；返回 1 则停止并视为成功。
 * 典型用途：某目标已到理论边界（例如 k==1）且原始问题可行，不再等对偶收敛。 */
typedef uint8_t (*LibIpmEarlyStopFn)(void *ctx,
                                     const lib_ipm_real_t *x,
                                     lib_ipm_real_t primal_res,
                                     lib_ipm_real_t tol);

typedef struct
{
    uint16_t n;      /* 变量数 */
    uint16_t meq;    /* 等式数 */
    uint16_t mineq;  /* 不等式数 */
    void *ctx;       /* 原样传给回调 */

    LibIpmGradFn grad;       /* 必填 */
    LibIpmHessFn hess;       /* 必填 */
    LibIpmEqFn eq;           /* meq>0 必填 */
    LibIpmIneqFn ineq;       /* mineq>0 必填 */
    LibIpmEarlyStopFn early_stop; /* 可选，可为 NULL */
    uint8_t (*should_cancel)(void *ctx);
} LibIpmProblem_s;

typedef struct
{
    lib_ipm_real_t tol;        /* 收敛残差阈值 */
    uint16_t max_iter;         /* 最大迭代次数 */
    lib_ipm_real_t hess_reg;
    lib_ipm_real_t chol_eps;   /* Cholesky 正定判据 */
    lib_ipm_real_t sigma;      /* 中心路径参数，0<sigma<1 */
    lib_ipm_real_t schur_reg;
} LibIpmConfig_s;

typedef struct
{
    uint16_t iterations;       /* 实际迭代次数 */
    uint8_t converged;         /* 1=收敛或早停成功 */
    uint8_t early_stopped;     /* 1=早停回调触发 */
} LibIpmResult_s;

typedef struct
{
    uint16_t n;
    uint16_t meq;
    uint16_t mineq;

    lib_ipm_real_t y[LIB_IPM_MAX_EQ];
    lib_ipm_real_t lam[LIB_IPM_MAX_INEQ];
    lib_ipm_real_t s[LIB_IPM_MAX_INEQ];
    lib_ipm_real_t h[LIB_IPM_MAX_EQ];
    lib_ipm_real_t J[LIB_IPM_MAX_EQ][LIB_IPM_MAX_VAR];
    lib_ipm_real_t g[LIB_IPM_MAX_INEQ];
    lib_ipm_real_t Jg[LIB_IPM_MAX_INEQ][LIB_IPM_MAX_VAR];
    lib_ipm_real_t grad[LIB_IPM_MAX_VAR];
    lib_ipm_real_t hess[LIB_IPM_MAX_VAR * LIB_IPM_MAX_VAR];

    lib_ipm_real_t rdual[LIB_IPM_MAX_VAR];
    lib_ipm_real_t rineq[LIB_IPM_MAX_INEQ];
    lib_ipm_real_t rcomp[LIB_IPM_MAX_INEQ];
    lib_ipm_real_t dvec[LIB_IPM_MAX_INEQ];
    lib_ipm_real_t sinv[LIB_IPM_MAX_INEQ];
    lib_ipm_real_t dlam[LIB_IPM_MAX_INEQ];
    lib_ipm_real_t ds[LIB_IPM_MAX_INEQ];

    lib_ipm_real_t hchol[LIB_IPM_MAX_VAR * LIB_IPM_MAX_VAR];
    lib_ipm_real_t smat[LIB_IPM_MAX_EQ * LIB_IPM_MAX_EQ];
    lib_ipm_real_t schol[LIB_IPM_MAX_EQ * LIB_IPM_MAX_EQ];
    lib_ipm_real_t h_solve[LIB_IPM_MAX_VAR][1u + LIB_IPM_MAX_EQ];
    lib_ipm_real_t rhs_y[LIB_IPM_MAX_EQ];
    lib_ipm_real_t dy[LIB_IPM_MAX_EQ];
    lib_ipm_real_t dx[LIB_IPM_MAX_VAR];
} LibIpmWorkspace_s;

typedef struct
{
    uint8_t (*solve)(void *ctx, LibIpmWorkspace_s *ws, const LibIpmConfig_s *cfg);
    void (*recover)(void *ctx, LibIpmWorkspace_s *ws);
    void (*evaluate)(void *ctx, const lib_ipm_real_t *point, LibIpmWorkspace_s *ws, uint8_t first);
} LibIpmBlockSolver_s;

int8_t LibIpmSolveWithBlock(LibIpmWorkspace_s *ws, const LibIpmConfig_s *cfg,
                            const LibIpmProblem_s *problem, lib_ipm_real_t *x,
                            LibIpmResult_s *result, const LibIpmBlockSolver_s *block);

/** @brief 仅填数值参数，不求值或改变问题。固定仿射关系可先用 tools/reduce_qcqp.py 消元。 */
void LibIpmDefaultConfig(LibIpmConfig_s *cfg);

/**
 * @brief 求解一次
 * @param ws      调用方提供的工作区（不需要预先清零；函数会初始化内部状态）
 * @param cfg     求解器参数
 * @param problem 问题与回调
 * @param x       输入初值、输出解（长度 problem->n）
 * @param result  迭代/收敛结果，可为 NULL
 * @retval LIB_IPM_OK 成功；其他见 LibIpmStatus_e
 */
int8_t LibIpmSolve(LibIpmWorkspace_s *ws,
                   const LibIpmConfig_s *cfg,
                   const LibIpmProblem_s *problem,
                   lib_ipm_real_t *x,
                   LibIpmResult_s *result);

#ifdef __cplusplus
}
#endif

#endif /* __LIB_IPM_H */
