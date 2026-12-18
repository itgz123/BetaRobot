/**
 * @file lib_ipm_config.h
 * @brief lib_ipm 的标量类型 / 最大维数编译配置
 *
 * 切换 float/double：
 *   在编译选项中定义 -DLIB_IPM_USE_DOUBLE=1，或直接改下面的默认值。
 *   所有包含 lib_ipm.h / 使用 lib_ipm_real_t 的翻译单元必须使用同一个值。
 *
 * 最大维数：
 *   LIB_IPM_MAX_VAR / LIB_IPM_MAX_EQ / LIB_IPM_MAX_INEQ 决定静态工作区上限；
 *   调用方按问题规模用更小的值覆盖可省内存，超出上限时 LibIpmSolve 返回参数错误。
 */
#ifndef __LIB_IPM_CONFIG_H
#define __LIB_IPM_CONFIG_H

#include <math.h>
#include <stdint.h>

#ifndef LIB_IPM_USE_DOUBLE
#define LIB_IPM_USE_DOUBLE 0
#endif

#ifndef LIB_IPM_MAX_VAR
#define LIB_IPM_MAX_VAR 16u
#endif
#ifndef LIB_IPM_MAX_EQ
#define LIB_IPM_MAX_EQ 16u
#endif
#ifndef LIB_IPM_MAX_INEQ
#define LIB_IPM_MAX_INEQ 32u
#endif

#if (LIB_IPM_USE_DOUBLE != 0)
typedef double lib_ipm_real_t;
#define LIB_IPM_SQRT sqrt
#define LIB_IPM_FABS fabs
#define LIB_IPM_ISFINITE isfinite
#define LIB_IPM_REAL(x) (x)
#else
typedef float lib_ipm_real_t;
#define LIB_IPM_SQRT sqrtf
#define LIB_IPM_FABS fabsf
#define LIB_IPM_ISFINITE isfinite
#define LIB_IPM_REAL(x) (x##f)
#endif

#endif /* __LIB_IPM_CONFIG_H */
