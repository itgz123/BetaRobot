/**
 * @file lib_chassis_torque_alloc.c
 * @brief 多轮底盘转矩矢量分配：联合目标或三级字典序 SOCP 原对偶内点求解
 */

#include "lib_chassis_torque_alloc.h"
#include "lib_ipm.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/*============================================
 *              规模与常数
 *============================================*/
static_assert(LTA_VAR_NUM <= LIB_IPM_MAX_VAR && LTA_VAR_NUM <= LIB_IPM_MAX_EQ && LTA_MAX_INEQ <= LIB_IPM_MAX_INEQ,
              "Increase LIB_IPM_MAX_VAR / LIB_IPM_MAX_EQ / LIB_IPM_MAX_INEQ in the application build");

#define LTA_ZERO_REL 1.0e-4f
#define LTA_POWER_EPS_W 1.0e-6f
#define LTA_EQ_PIVOT_TOL 1.0e-5f
#define LTA_EQ_CONSIST_TOL 1.0e-4f

#define LTA_STAGE_OK 0
#define LTA_STAGE_MAX_ITER (-1)
#define LTA_STAGE_NUMERIC (-2)

/* 约束类型 */
typedef enum
{
    LTA_INEQ_LINEAR = 0,
    LTA_INEQ_FRICTION = 1,
    LTA_INEQ_POWER = 2,
} LtaIneqType_e;

/* 等式行类型：只有 k 行有非零右端项，其余行 b=0。 */
typedef enum
{
    LTA_EQ_KIND_FORCE = 0,
    LTA_EQ_KIND_KXY = 1,
    LTA_EQ_KIND_KZ = 2,
    LTA_EQ_KIND_FIXED = 3,
} LtaEqKind_e;

typedef LibChassisTorqueAllocInstance_s LtaWorkspace_s;

/*============================================
 *              小工具
 *============================================*/
static uint8_t LtaFinite(float v)
{
    return (uint8_t)(isfinite(v) != 0);
}

static float LtaClamp(float v, float lo, float hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

static float LtaAbs(float v)
{
    return fabsf(v);
}

static float LtaMax(float a, float b)
{
    return (a > b) ? a : b;
}

static float LtaEffectiveMargin(const LibChassisTorqueAllocConfig_s *cfg, float k_raw)
{
    float margin = cfg->k_fix_rel_margin * k_raw;
    if (margin > cfg->k_fix_margin)
    {
        margin = cfg->k_fix_margin;
    }
    if (margin < 0.0)
    {
        margin = 0.0;
    }
    if (margin > k_raw)
    {
        margin = k_raw;
    }
    return margin;
}

/*============================================
 *              约束/等式描述
 *============================================*/
static void LtaAddLinear(LtaWorkspace_s *ws, uint8_t var, float coef, float constant)
{
    const uint8_t c = ws->ineq_num;
    if (c >= (uint8_t)LTA_MAX_INEQ)
    {
        return;
    }
    ws->ineq_type[c] = (uint8_t)LTA_INEQ_LINEAR;
    ws->ineq_wheel[c] = 0u;
    ws->ineq_var[c] = var;
    ws->ineq_a[c] = coef;
    ws->ineq_b[c] = constant;
    ws->ineq_num = (uint8_t)(c + 1u);
}

static void LtaAddFriction(LtaWorkspace_s *ws, uint8_t wheel, float a)
{
    const uint8_t c = ws->ineq_num;
    if (c >= (uint8_t)LTA_MAX_INEQ)
    {
        return;
    }
    ws->ineq_type[c] = (uint8_t)LTA_INEQ_FRICTION;
    ws->ineq_wheel[c] = wheel;
    ws->ineq_var[c] = 0u;
    ws->ineq_a[c] = a;
    ws->ineq_b[c] = 0.0f;
    ws->ineq_num = (uint8_t)(c + 1u);
}

static void LtaAddPower(LtaWorkspace_s *ws)
{
    const uint8_t c = ws->ineq_num;
    if (c >= (uint8_t)LTA_MAX_INEQ)
    {
        return;
    }
    ws->ineq_type[c] = (uint8_t)LTA_INEQ_POWER;
    ws->ineq_wheel[c] = 0u;
    ws->ineq_var[c] = 0u;
    ws->ineq_a[c] = 0.0f;
    ws->ineq_b[c] = 0.0f;
    ws->ineq_num = (uint8_t)(c + 1u);
}

/*============================================
 *              本拍模型准备
 *============================================*/
static void LtaPreparePower(LtaWorkspace_s *ws, const LibChassisTorqueAllocInput_s *in, float max_scale)
{
    uint8_t valid = 1u;
    float idle = 0.0;
    float ff_quadratic = 0.0f;
    float ff_linear = 0.0f;
    float p[LTA_WHEEL_NUM] = {0};

    if (LtaFinite(in->power_limit_w) == 0u)
    {
        valid = 0u;
    }
    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        if ((LtaFinite(in->omega_radps[i]) == 0u) ||
            (LtaFinite(in->k1_w[i]) == 0u) ||
            (LtaFinite(in->k2_w_per_radps2[i]) == 0u) ||
            (LtaFinite(in->k3_w_per_nm2[i]) == 0u) ||
            (LtaFinite(in->k4_w_per_radps[i]) == 0u) ||
            (LtaFinite(in->k_mech_w_per_n[i]) == 0u))
        {
            valid = 0u;
        }
        if (in->k3_w_per_nm2[i] < 0.0f)
        {
            valid = 0u;
        }
    }

    if (valid != 0u)
    {
        for (int i = 0; i < ws->cfg.wheel_count; i++)
        {
            const float w = in->omega_radps[i];
            idle += in->k1_w[i] +
                    in->k2_w_per_radps2[i] * w * w +
                    in->k4_w_per_radps[i] * w;
            const float r = ws->cfg.radius_m[i];
            p[i] = in->k3_w_per_nm2[i] * r * r;
            const float b = ws->bias_n[i];
            ff_quadratic += p[i] * b * b;
            ff_linear += in->k_mech_w_per_n[i] * b;
        }
    }

    ws->power_model_valid = valid;
    ws->power_budget_w = (valid != 0u) ? (in->power_limit_w - idle) : 0.0f;
    /* 令 Fr=0 时保留可行内点。只缩放前馈，整车总预算不变。 */
    float scale = max_scale;
    if (valid && in->power_enable && ws->cfg.feedforward_power_fraction > 0.0f)
    {
        const float cap = ws->cfg.feedforward_power_fraction * ws->power_budget_w;
        if (ws->power_budget_w <= LTA_POWER_EPS_W)
        {
            scale = 0.0f;
        }
        else if (scale * (scale * ff_quadratic + ff_linear) > cap)
        {
            /* A·s²+B·s=cap 的正根，B<0 时避免消减误差。 */
            const float root = sqrtf(ff_linear * ff_linear + 4.0f * ff_quadratic * cap);
            scale = ff_linear >= 0.0f ? 2.0f * cap / (root + ff_linear) :
                                        (root - ff_linear) / (2.0f * ff_quadratic);
        }
    }
    ws->feedforward_scale = scale;
    ws->power_rhs_w = ws->power_budget_w - scale * (ff_linear + scale * ff_quadratic);
    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        /* p(Fr+b)² + m(Fr+b) = pFr² + (m+2pb)Fr + (m+pb)b */
        ws->bias_n[i] *= scale;
        const float a = ws->radial_scale[i];
        ws->power_p[i] = p[i] * a * a;
        ws->power_q[i] = valid ? (in->k_mech_w_per_n[i] + 2.0f * p[i] * ws->bias_n[i]) * a : 0.0f;
    }
    ws->power_budget_negative = (uint8_t)((valid != 0u) && (ws->power_budget_w < 0.0));

    ws->power_c = 0.0;
    ws->power_d = 0.0;
    ws->power_active = 0u;
    if ((valid == 0u) || (in->power_enable == 0u))
    {
        return;
    }

    uint8_t any_force_effect = 0u;
    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        if ((ws->power_p[i] > 0.0) || (ws->power_q[i] != 0.0))
        {
            any_force_effect = 1u;
        }
    }
    if (any_force_effect == 0u)
    {
        return;
    }

    ws->power_active = 1u;
    if (ws->power_budget_w <= LTA_POWER_EPS_W)
    {
        /* 预算被静态/轮速项吃光：保守地只允许不耗功率的力，即径向力=0。 */
        for (int i = 0; i < ws->cfg.wheel_count; i++)
        {
            if ((ws->power_p[i] > 0.0) || (ws->power_q[i] != 0.0))
            {
                ws->radial_fixed[i] = 1u;
            }
        }
        return;
    }

    ws->power_c = (ws->f0_n * ws->f0_n) / ws->power_budget_w;
    ws->power_d = ws->f0_n / ws->power_budget_w;
    ws->power_rhs_normalized = ws->power_rhs_w / ws->power_budget_w;
}

static void LtaPrepareModel(LtaWorkspace_s *ws, const LibChassisTorqueAllocInput_s *in)
{
    float mean_fn = 0.0f;
    float fmax_max = 0.0f;

    /* 本拍只做一次 sin/cos；几何 fmax/r_ref 已在 Init 预计算。 */
    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        const float n_f = in->normal_force_n[i];
        const float n = ((LtaFinite(n_f) != 0u) && (n_f > 0.0f)) ? n_f : 0.0f;
        mean_fn += n;
        fmax_max = LtaMax(fmax_max, ws->fmax_n[i]);
        ws->fric_radius_n[i] = ws->cfg.mu * n * (1.0f - in->friction_reduction[i]);
        ws->bias_n[i] = in->feedforward_nm[i] / ws->cfg.radius_m[i];
        if (ws->cfg.wheel_kind[i] == LTA_WHEEL_RUDDER)
        {
            ws->sin_theta[i] = sinf(in->steer_angle_rad[i]);
            ws->cos_theta[i] = cosf(in->steer_angle_rad[i]);
            ws->axis_x[i] = ws->cos_theta[i];
            ws->axis_y[i] = ws->sin_theta[i];
        }
    }
    mean_fn *= ws->inv_wheel_count;

    ws->f0_n = 1.0f;
    ws->f0_n = LtaMax(ws->f0_n, ws->cfg.mu * mean_fn);
    ws->f0_n = LtaMax(ws->f0_n, ws->inv_wheel_count * fmax_max);
    ws->f0_n = LtaMax(ws->f0_n, ws->inv_wheel_count * hypotf(in->wrench_fx_n, in->wrench_fy_n));
    ws->f0_n = LtaMax(ws->f0_n, ws->inv_wheel_count * LtaAbs(in->wrench_mz_nm) / ws->r_ref);

    const float zero_eps = LTA_ZERO_REL * ws->f0_n;
    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        ws->radial_fixed[i] = 0u;
        ws->lateral_fixed[i] = (uint8_t)(ws->cfg.wheel_kind[i] == LTA_WHEEL_OMNI);
        if (ws->fric_radius_n[i] <= zero_eps)
        {
            ws->radial_fixed[i] = 1u;
            ws->lateral_fixed[i] = 1u;
        }
        else if (ws->fmax_n[i] <= zero_eps)
        {
            ws->radial_fixed[i] = 1u;
        }
    }

    LtaPreparePower(ws, in, 1.0f);
}

static void LtaBuildInequalities(LtaWorkspace_s *ws, uint8_t fixed_k)
{
    ws->ineq_num = 0u;

    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        if (ws->lateral_col[i] == UINT8_MAX)
        {
            /* |u| <= μN 与 |a u + b| <= M/R 相交。前馈令两个方向余量不同。 */
            if (!ws->radial_fixed[i])
            {
                const float a = ws->radial_scale[i];
                const float limit = a * ws->fric_radius_n[i];
                const float upper = fminf(limit, ws->fmax_n[i] - ws->bias_n[i]);
                const float lower = fminf(limit, ws->fmax_n[i] + ws->bias_n[i]);
                /* 用实际区间半宽归一化，电机很弱时也保持力矩约束的相对精度。 */
                const float inv = 1.0f / fmaxf(upper, lower);
                const float slope = ws->f0_n * a * inv;
                LtaAddLinear(ws, (uint8_t)i, slope, -upper * inv);
                LtaAddLinear(ws, (uint8_t)i, -slope, -lower * inv);
            }
            continue;
        }
        if ((ws->radial_fixed[i] == 0u) &&
            ((ws->cfg.prune_redundant_torque_bounds == 0u) ||
             (ws->fric_radius_n[i] + LtaAbs(ws->bias_n[i]) > ws->fmax_n[i])))
        {
            const float a = ws->f0_n / ws->fmax_n[i];
            const float offset = ws->bias_n[i] / ws->fmax_n[i];
            LtaAddLinear(ws, (uint8_t)i, a, offset - 1.0f);
            LtaAddLinear(ws, (uint8_t)i, -a, -offset - 1.0f);
        }
        if ((ws->radial_fixed[i] == 0u) || (ws->lateral_fixed[i] == 0u))
        {
            const float a = ws->f0_n / ws->fric_radius_n[i];
            LtaAddFriction(ws, (uint8_t)i, a * a);
        }
    }

    if ((ws->power_active != 0u) && (ws->power_budget_w > LTA_POWER_EPS_W))
    {
        LtaAddPower(ws);
    }

    /* 固定 k 已移入等式右端，省去盒约束以允许 k=1。 */
    if (fixed_k) return;
    LtaAddLinear(ws, ws->kxy, -1.0, 0.0);
    LtaAddLinear(ws, ws->kxy, 1.0, -1.0);
    LtaAddLinear(ws, ws->kz, -1.0, 0.0);
    LtaAddLinear(ws, ws->kz, 1.0, -1.0);
}

/*============================================
 *              等式构建与秩约简
 *============================================*/
static uint8_t LtaReduceEqualities(LtaWorkspace_s *ws)
{
    const int rows = (int)ws->eq_num;
    int rank = 0;

    ws->eq_row_count = (uint8_t)rows;

    /* 选一组线性无关的“原始等式行”（不把行变换后的病态组合留给 KKT）：
     * 每次挑在已选行空间外残差最大的行，用修改 Gram-Schmidt 维护正交基。
     * 这样可以去掉重复/零行，同时保持原始行条件数。
     * 这里只处理 A；b 的一致性在 LtaSetEqualityRhs 里按当前 k 值检查，
     * 这样 stage2/3 重试只更新右端，不重新做降秩。 */
    for (int step = 0; step < rows && rank < ws->solve_n; step++)
    {
        int best = -1;
        float best_norm = -1.0f;
        for (int r = rank; r < rows; r++)
        {
            float vec[LTA_VAR_NUM];
            for (int i = 0; i < ws->solve_n; i++)
            {
                vec[i] = ws->eq_a[r][i];
            }
            for (int k = 0; k < rank; k++)
            {
                float dot = 0.0f;
                for (int i = 0; i < ws->solve_n; i++)
                {
                    dot += vec[i] * ws->eq_basis[k][i];
                }
                for (int i = 0; i < ws->solve_n; i++)
                {
                    vec[i] -= dot * ws->eq_basis[k][i];
                }
            }
            float sum = 0.0f;
            for (int i = 0; i < ws->solve_n; i++)
            {
                sum += vec[i] * vec[i];
            }
            const float norm = sqrtf(sum);
            if (norm > best_norm)
            {
                best_norm = norm;
                best = r;
            }
        }
        if ((best < 0) || (best_norm < LTA_EQ_PIVOT_TOL))
        {
            break;
        }
        if (best != rank)
        {
            for (int i = 0; i < ws->solve_n; i++)
            {
                const float tmp = ws->eq_a[rank][i];
                ws->eq_a[rank][i] = ws->eq_a[best][i];
                ws->eq_a[best][i] = tmp;
            }
            const float tmpb = ws->eq_b[rank];
            ws->eq_b[rank] = ws->eq_b[best];
            ws->eq_b[best] = tmpb;
            const uint8_t tmpk = ws->eq_kind[rank];
            ws->eq_kind[rank] = ws->eq_kind[best];
            ws->eq_kind[best] = tmpk;
        }

        float vec[LTA_VAR_NUM];
        for (int i = 0; i < ws->solve_n; i++)
        {
            vec[i] = ws->eq_a[rank][i];
        }
        for (int k = 0; k < rank; k++)
        {
            float dot = 0.0f;
            for (int i = 0; i < ws->solve_n; i++)
            {
                dot += vec[i] * ws->eq_basis[k][i];
            }
            ws->eq_rmat[k][rank] = dot;
            for (int i = 0; i < ws->solve_n; i++)
            {
                vec[i] -= dot * ws->eq_basis[k][i];
            }
        }
        float sum = 0.0f;
        for (int i = 0; i < ws->solve_n; i++)
        {
            sum += vec[i] * vec[i];
        }
        const float norm = sqrtf(sum);
        if (norm < LTA_EQ_PIVOT_TOL)
        {
            break;
        }
        ws->eq_rmat[rank][rank] = norm;
        for (int i = 0; i < ws->solve_n; i++)
        {
            ws->eq_basis[rank][i] = vec[i] / norm;
        }
        rank++;
    }

    /* 保存被丢弃行对保留行的系数；b 由 SetEqualityRhs 检查。 */
    for (int r = rank; r < rows; r++)
    {
        float q[LTA_VAR_NUM];
        for (int k = 0; k < rank; k++)
        {
            float dot = 0.0f;
            for (int i = 0; i < ws->solve_n; i++)
            {
                dot += ws->eq_a[r][i] * ws->eq_basis[k][i];
            }
            q[k] = dot;
        }
        float alpha[LTA_VAR_NUM];
        for (int k = rank - 1; k >= 0; k--)
        {
            float sum = q[k];
            for (int j = k + 1; j < rank; j++)
            {
                sum -= ws->eq_rmat[k][j] * alpha[j];
            }
            alpha[k] = sum / ws->eq_rmat[k][k];
        }
        for (int k = 0; k < rank; k++)
        {
            ws->eq_alpha[r][k] = alpha[k];
        }
    }

    ws->eq_num = (uint8_t)rank;
    return 1u;
}

static uint8_t LtaSetEqualityRhs(LtaWorkspace_s *ws, uint8_t stage, float kxy_fixed, float kz_fixed)
{
    const uint8_t rank = ws->eq_num;
    const uint8_t total = ws->eq_row_count;

    for (uint8_t j = 0u; j < rank; j++)
    {
        const uint8_t kind = ws->eq_kind[j];
        if (kind == (uint8_t)LTA_EQ_KIND_KXY)
        {
            ws->eq_b[j] = kxy_fixed;
        }
        else if (kind == (uint8_t)LTA_EQ_KIND_KZ)
        {
            ws->eq_b[j] = kz_fixed;
        }
        else
        {
            ws->eq_b[j] = 0.0f;
        }
    }

    for (uint8_t r = rank; r < total; r++)
    {
        const uint8_t kind = ws->eq_kind[r];
        float b_row = 0.0f;
        if (kind == (uint8_t)LTA_EQ_KIND_KXY)
        {
            b_row = kxy_fixed;
        }
        else if (kind == (uint8_t)LTA_EQ_KIND_KZ)
        {
            b_row = kz_fixed;
        }
        float b_expected = 0.0f;
        for (uint8_t k = 0u; k < rank; k++)
        {
            b_expected += ws->eq_alpha[r][k] * ws->eq_b[k];
        }
        if (LtaAbs(b_row - b_expected) > LTA_EQ_CONSIST_TOL)
        {
            return 0u;
        }
    }
    (void)stage;
    return 1u;
}

/* 固定轮的侧向分量已消去，仅为确实存在的独立零力变量添加等式。 */
static int LtaAppendContactRows(LtaWorkspace_s *ws, int rows)
{
    for (int i = 0; i < ws->cfg.wheel_count; ++i)
    {
        if (ws->radial_fixed[i])
        {
            ws->eq_a[rows][i] = 1.0f;
            ws->eq_kind[rows++] = (uint8_t)LTA_EQ_KIND_FIXED;
        }
        if (ws->lateral_fixed[i] && ws->lateral_col[i] != UINT8_MAX)
        {
            ws->eq_a[rows][ws->lateral_col[i]] = 1.0f;
            ws->eq_kind[rows++] = (uint8_t)LTA_EQ_KIND_FIXED;
        }
    }
    return rows;
}

/* 同一组投影列供 QR 和 IPM 使用。固定轮已将 Ft/Fr 并入单位方向。 */
static void LtaWrenchColumns(LtaWorkspace_s *ws, const float *inv_sqrt)
{
    for (int i = 0; i < ws->cfg.wheel_count; ++i)
    {
        const float scale = inv_sqrt ? inv_sqrt[i] : 1.0f;
        const float c = ws->axis_x[i] * scale;
        const float s = ws->axis_y[i] * scale;
        ws->eq_a[0][i] = c;
        ws->eq_a[1][i] = s;
        ws->eq_a[2][i] = ws->cfg.x_m[i] * s - ws->cfg.y_m[i] * c;
        const uint8_t col = ws->lateral_col[i];
        if (col == UINT8_MAX) continue;
        ws->eq_a[0][col] = -s;
        ws->eq_a[1][col] = c;
        ws->eq_a[2][col] = ws->cfg.x_m[i] * c + ws->cfg.y_m[i] * s;
    }
}

static uint8_t LtaBuildEqualities(LtaWorkspace_s *ws, uint8_t stage,
                                  const LibChassisTorqueAllocInput_s *in)
{
    int rows = 0;

    memset(ws->eq_a, 0, sizeof(ws->eq_a));
    memset(ws->eq_b, 0, sizeof(ws->eq_b));
    memset(ws->eq_kind, 0, sizeof(ws->eq_kind));

    ws->solve_n = (uint8_t)(ws->kz + 1u);
    LtaWrenchColumns(ws, NULL);
    ws->eq_a[0][ws->kxy] = -in->wrench_fx_n / ws->f0_n;
    ws->eq_a[1][ws->kxy] = -in->wrench_fy_n / ws->f0_n;
    ws->eq_a[2][ws->kz] = -in->wrench_mz_nm / ws->f0_n;
    rows = 3;

    if (stage >= 2u)
    {
        ws->eq_a[rows][ws->kxy] = 1.0f;
        ws->eq_kind[rows] = (uint8_t)LTA_EQ_KIND_KXY;
        rows++;
    }
    if (stage >= 3u)
    {
        ws->eq_a[rows][ws->kz] = 1.0f;
        ws->eq_kind[rows] = (uint8_t)LTA_EQ_KIND_KZ;
        rows++;
    }

    rows = LtaAppendContactRows(ws, rows);

    if (rows > (int)LTA_MAX_EQ)
    {
        return 0u;
    }
    ws->eq_num = (uint8_t)rows;

    for (int r = 0; r < rows; r++)
    {
        float sum = 0.0;
        for (int c = 0; c < ws->solve_n; c++)
        {
            sum += ws->eq_a[r][c] * ws->eq_a[r][c];
        }
        if (sum > 1.0e-20)
        {
            const float norm = sqrtf(sum);
            for (int c = 0; c < ws->solve_n; c++)
            {
                ws->eq_a[r][c] /= norm;
            }
            ws->eq_b[r] /= norm;
        }
    }

    /* Init 已验证三个广义力行满秩。舵角是列正交变换，补上 k 列不会降低秩。 */
    if (rows == 3 && ws->nominal_ready)
    {
        ws->eq_row_count = ws->eq_num;
        return 1u;
    }
    return LtaReduceEqualities(ws);
}

/*============================================
 *              约束求值 / 线性代数
 *============================================*/
/*============================================
 *              通用 IPM 回调（底盘模型）
 *============================================*/
static void LtaIpmGrad(void *ctx, const lib_ipm_real_t *x, lib_ipm_real_t *grad)
{
    const LtaWorkspace_s *ws = (const LtaWorkspace_s *)ctx;
    if (ws->cfg.joint_yaw_weight > 0.0f)
    {
        for (int force = 0; force < ws->kxy; force++)
        {
            const lib_ipm_real_t w = ws->ipm_stage == 3u ? ws->adjusted.force_weight[ws->force_wheel[force]] : ws->cfg.joint_force_weight;
            grad[force] = w * x[force];
        }
        if (ws->ipm_stage == 3u) return; /* 固定 k 已移到等式右端。 */
        grad[ws->kxy] = x[ws->kxy] - ws->cfg.joint_target;
        grad[ws->kz] = (lib_ipm_real_t)ws->cfg.joint_yaw_weight * (x[ws->kz] - ws->cfg.joint_target);
        return;
    }
    for (int i = 0; i < ws->solve_n; i++)
    {
        grad[i] = LIB_IPM_REAL(0.0);
    }
    if (ws->ipm_stage == 1u)
    {
        grad[ws->kxy] = LIB_IPM_REAL(-1.0);
    }
    else if (ws->ipm_stage == 2u)
    {
        grad[ws->kz] = LIB_IPM_REAL(-1.0);
    }
    else
    {
        for (int i = 0; i < ws->kxy; i++)
        {
            grad[i] = x[i];
        }
    }
}

static void LtaHessDiagonal(const LtaWorkspace_s *ws, const lib_ipm_real_t *lambda,
                            lib_ipm_real_t *diagonal)
{
    if (ws->cfg.joint_yaw_weight > 0.0f)
    {
        for (int force = 0; force < ws->kxy; force++)
        {
            diagonal[force] = ws->ipm_stage == 3u ? ws->adjusted.force_weight[ws->force_wheel[force]] : ws->cfg.joint_force_weight;
        }
        if (ws->ipm_stage != 3u)
        {
            diagonal[ws->kxy] = LIB_IPM_REAL(1.0);
            diagonal[ws->kz] = (lib_ipm_real_t)ws->cfg.joint_yaw_weight;
        }
    }
    else
    {
        const lib_ipm_real_t w = ws->ipm_stage == 3u ? LIB_IPM_REAL(1.0) : LIB_IPM_REAL(0.0);
        for (int i = 0; i < ws->kxy; i++) diagonal[i] = w;
        diagonal[ws->kxy] = diagonal[ws->kz] = LIB_IPM_REAL(0.0);
    }
    for (int i = 0; i < (int)ws->ineq_num; i++)
    {
        const uint8_t type = ws->ineq_type[i];
        if (type == (uint8_t)LTA_INEQ_FRICTION)
        {
            const int w = (int)ws->ineq_wheel[i];
            const lib_ipm_real_t a = (lib_ipm_real_t)ws->ineq_a[i] * lambda[i];
            diagonal[w] += a;
            diagonal[ws->lateral_col[w]] += a;
        }
        else if (type == (uint8_t)LTA_INEQ_POWER)
        {
            const lib_ipm_real_t li = lambda[i];
            for (int w = 0; w < ws->cfg.wheel_count; w++)
            {
                diagonal[w] += li * (lib_ipm_real_t)ws->power_c * (lib_ipm_real_t)ws->power_p[w];
            }
        }
    }
}

static void LtaIpmHess(void *ctx, const lib_ipm_real_t *x,
                      const lib_ipm_real_t *y, const lib_ipm_real_t *lambda,
                      lib_ipm_real_t (*hess)[LIB_IPM_MAX_VAR])
{
    (void)x;
    (void)y;
    lib_ipm_real_t diagonal[LTA_VAR_NUM];
    const LtaWorkspace_s *ws = ctx;
    LtaHessDiagonal(ws, lambda, diagonal);
    for (int col = 0; col < ws->solve_n; ++col)
    {
        memset(hess[col], 0, ws->solve_n * sizeof(*diagonal));
        hess[col][col] = diagonal[col];
    }
}

static uint8_t LtaStructuredBlock(void *ctx, LibIpmWorkspace_s *ipm, const LibIpmConfig_s *cfg)
{
    LtaWorkspace_s *model = ctx;
    lib_ipm_real_t diagonal[LTA_VAR_NUM];
    lib_ipm_real_t outer[LTA_VAR_KXY] = {0};
    lib_ipm_real_t cross[LTA_WHEEL_NUM] = {0};
    int friction_row[LTA_WHEEL_NUM];
    for (int i = 0; i < model->cfg.wheel_count; ++i) friction_row[i] = -1;
    const lib_ipm_real_t *power = NULL;
    lib_ipm_real_t power_weight = LIB_IPM_REAL(0.0);
    lib_ipm_real_t power_rhs = LIB_IPM_REAL(0.0);
    model->power_row = -1;
    LtaHessDiagonal(model, ipm->lam, diagonal);
    for (int col = 0; col < model->solve_n; ++col)
    {
        ipm->h_solve[col][0] = -ipm->rdual[col];
        diagonal[col] += cfg->hess_reg;
    }
    for (int row = 0; row < model->ineq_num; ++row)
    {
        const lib_ipm_real_t weight = ipm->dvec[row];
        const lib_ipm_real_t step = ipm->sinv[row] * ipm->rcomp[row] - weight * ipm->rineq[row];
        const lib_ipm_real_t *jac = ipm->Jg[row];
        if (model->ineq_type[row] == LTA_INEQ_LINEAR)
        {
            const int var = model->ineq_var[row];
            ipm->h_solve[var][0] += jac[var] * step;
            diagonal[var] += weight * jac[var] * jac[var];
        }
        else if (model->ineq_type[row] == LTA_INEQ_FRICTION)
        {
            const int radial = model->ineq_wheel[row];
            const int lateral = model->lateral_col[radial];
            if (friction_row[radial] >= 0) return 0u;
            friction_row[radial] = row;
            model->friction_step[radial] = step;
            outer[radial] = weight * jac[radial] * jac[radial];
            outer[lateral] = weight * jac[lateral] * jac[lateral];
            cross[radial] = weight * jac[lateral] * jac[radial];
        }
        else if (model->ineq_type[row] == LTA_INEQ_POWER && power == NULL)
        {
            model->power_row = row;
            power = jac;
            power_weight = weight;
            power_rhs = step;
        }
        else
        {
            return 0u;
        }
    }

    lib_ipm_real_t correction[LTA_VAR_KXY];
    lib_ipm_real_t quadratic = LIB_IPM_REAL(0.0);
    for (int radial = 0; radial < model->cfg.wheel_count; ++radial)
    {
        const int lateral = model->lateral_col[radial];
        if (lateral == UINT8_MAX)
        {
            /* 固定轮只有力区间，局部块为标量。功率仍参与后面的秩一修正。 */
            if (!(diagonal[radial] > cfg->chol_eps) || !LIB_IPM_ISFINITE(diagonal[radial])) return 0u;
            const lib_ipm_real_t inv = LIB_IPM_REAL(1.0) / diagonal[radial];
            ipm->h_solve[radial][0] *= inv;
            for (int eq = 0; eq < ipm->meq; ++eq)
                ipm->h_solve[radial][eq + 1] = ipm->J[eq][radial] * inv;
            if (power != NULL)
            {
                correction[radial] = inv * power[radial];
                quadratic += power[radial] * correction[radial];
            }
            continue;
        }
        const lib_ipm_real_t denom = diagonal[radial] * (diagonal[lateral] + outer[lateral]) +
                                     diagonal[lateral] * outer[radial];
        if (!(denom > cfg->chol_eps) || !LIB_IPM_ISFINITE(denom)) return 0u;
        const lib_ipm_real_t inv = LIB_IPM_REAL(1.0) / denom;
        const lib_ipm_real_t rr = (diagonal[lateral] + outer[lateral]) * inv;
        const lib_ipm_real_t rt = -cross[radial] * inv;
        const lib_ipm_real_t tt = (diagonal[radial] + outer[radial]) * inv;
        const lib_ipm_real_t base_r = ipm->h_solve[radial][0];
        const lib_ipm_real_t base_t = ipm->h_solve[lateral][0];
        ipm->h_solve[radial][0] = rr * base_r + rt * base_t;
        ipm->h_solve[lateral][0] = rt * base_r + tt * base_t;
        const int row = friction_row[radial];
        if (row >= 0)
        {
            const lib_ipm_real_t step = model->friction_step[radial];
            const lib_ipm_real_t proj_r = diagonal[lateral] * inv * ipm->Jg[row][radial];
            const lib_ipm_real_t proj_t = diagonal[radial] * inv * ipm->Jg[row][lateral];
            ipm->h_solve[radial][0] += proj_r * step;
            ipm->h_solve[lateral][0] += proj_t * step;
            model->friction_gain[radial] = ipm->dvec[row] * proj_r;
            model->friction_gain[lateral] = ipm->dvec[row] * proj_t;
            model->friction_step[radial] = model->friction_gain[radial] * base_r +
                                            model->friction_gain[lateral] * base_t -
                                            diagonal[radial] * inv * diagonal[lateral] * step;
        }
        for (int eq = 0; eq < ipm->meq; ++eq)
        {
            const lib_ipm_real_t fr = ipm->J[eq][radial];
            const lib_ipm_real_t ft = ipm->J[eq][lateral];
            ipm->h_solve[radial][eq + 1] = rr * fr + rt * ft;
            ipm->h_solve[lateral][eq + 1] = rt * fr + tt * ft;
        }
        if (power != NULL)
        {
            correction[radial] = rr * power[radial];
            correction[lateral] = rt * power[radial];
            quadratic += power[radial] * correction[radial];
        }
    }
    if (power != NULL)
    {
        const lib_ipm_real_t denom = LIB_IPM_REAL(1.0) + power_weight * quadratic;
        if (!(denom > cfg->chol_eps) || !LIB_IPM_ISFINITE(denom)) return 0u;
        const lib_ipm_real_t gain = power_weight / denom;
        for (int rhs = 0; rhs <= ipm->meq; ++rhs)
        {
            lib_ipm_real_t dot = LIB_IPM_REAL(0.0);
            for (int wheel = 0; wheel < model->cfg.wheel_count; ++wheel)
            {
                dot += power[wheel] * ipm->h_solve[wheel][rhs];
            }
            const lib_ipm_real_t scale = (rhs == 0) ? (power_weight * dot - power_rhs) / denom : gain * dot;
            model->power_step[rhs] = scale;
            for (int force = 0; force < model->kxy; ++force)
            {
                ipm->h_solve[force][rhs] -= correction[force] * scale;
            }
        }
    }
    for (int var = model->kxy; var < model->solve_n; ++var)
    {
        if (!(diagonal[var] > cfg->chol_eps) || !LIB_IPM_ISFINITE(diagonal[var])) return 0u;
        const lib_ipm_real_t inv = LIB_IPM_REAL(1.0) / diagonal[var];
        ipm->h_solve[var][0] *= inv;
        for (int eq = 0; eq < ipm->meq; ++eq)
        {
            ipm->h_solve[var][eq + 1] = ipm->J[eq][var] * inv;
        }
    }
    for (int col = 0; col < model->solve_n; ++col)
    {
        for (int rhs = 0; rhs <= ipm->meq; ++rhs)
        {
            if (!LIB_IPM_ISFINITE(ipm->h_solve[col][rhs])) return 0u;
        }
    }
    return 1u;
}

static void LtaStructuredRecover(void *ctx, LibIpmWorkspace_s *ipm)
{
    const LtaWorkspace_s *model = ctx;
    const lib_ipm_real_t *power = NULL;
    lib_ipm_real_t power_step = LIB_IPM_REAL(0.0);
    if (model->power_row >= 0)
    {
        power = ipm->Jg[model->power_row];
        power_step = model->power_step[0];
        for (int eq = 0; eq < ipm->meq; ++eq) power_step -= model->power_step[eq + 1] * ipm->dy[eq];
    }
    for (int row = 0; row < model->ineq_num; ++row)
    {
        const lib_ipm_real_t *jac = ipm->Jg[row];
        lib_ipm_real_t dot = LIB_IPM_REAL(0.0);
        if (model->ineq_type[row] == LTA_INEQ_LINEAR)
        {
            const int var = model->ineq_var[row];
            dot = jac[var] * ipm->dx[var];
            ipm->dlam[row] = -ipm->sinv[row] * ipm->rcomp[row] + ipm->dvec[row] * (ipm->rineq[row] + dot);
        }
        else if (model->ineq_type[row] == LTA_INEQ_POWER)
        {
            ipm->dlam[row] = power_step;
            for (int wheel = 0; wheel < model->cfg.wheel_count; ++wheel) dot += jac[wheel] * ipm->dx[wheel];
        }
        else
        {
            const int radial = model->ineq_wheel[row];
            const int lateral = model->lateral_col[radial];
            dot = jac[radial] * ipm->dx[radial] + jac[lateral] * ipm->dx[lateral];
            lib_ipm_real_t force_r = (power != NULL) ? power[radial] * power_step : LIB_IPM_REAL(0.0);
            lib_ipm_real_t force_t = LIB_IPM_REAL(0.0);
            for (int eq = 0; eq < ipm->meq; ++eq)
            {
                force_r += ipm->J[eq][radial] * ipm->dy[eq];
                force_t += ipm->J[eq][lateral] * ipm->dy[eq];
            }
            ipm->dlam[row] = model->friction_step[radial] - model->friction_gain[radial] * force_r -
                             model->friction_gain[lateral] * force_t;
        }
        ipm->ds[row] = -ipm->rineq[row] - dot;
    }
}

static void LtaIpmEq(void *ctx, const lib_ipm_real_t *x,
                     lib_ipm_real_t *h,
                     lib_ipm_real_t (*J)[LIB_IPM_MAX_VAR])
{
    const LtaWorkspace_s *ws = (const LtaWorkspace_s *)ctx;
    for (int r = 0; r < (int)ws->eq_num; r++)
    {
        lib_ipm_real_t sum = LIB_IPM_REAL(0.0);
        for (int c = 0; c < ws->solve_n; c++)
        {
            sum += (lib_ipm_real_t)ws->eq_a[r][c] * x[c];
            J[r][c] = (lib_ipm_real_t)ws->eq_a[r][c];
        }
        h[r] = sum - (lib_ipm_real_t)ws->eq_b[r];
    }
}

static inline void LtaEvalInequalities(const LtaWorkspace_s *ws, const lib_ipm_real_t *x,
                                       lib_ipm_real_t *g, lib_ipm_real_t (*Jg)[LIB_IPM_MAX_VAR],
                                       LibIpmWorkspace_s *ipm, uint8_t first)
{
    if (first)
    {
        for (int row = 0; row < ws->ineq_num; ++row)
        {
            memset(Jg[row], 0, ws->solve_n * sizeof(Jg[row][0]));
        }
    }
    for (int i = 0; i < (int)ws->ineq_num; i++)
    {
        const uint8_t type = ws->ineq_type[i];
        if (type == (uint8_t)LTA_INEQ_LINEAR)
        {
            const int var = (int)ws->ineq_var[i];
            g[i] = (lib_ipm_real_t)ws->ineq_a[i] * x[var] +
                   (lib_ipm_real_t)ws->ineq_b[i];
            if (first) Jg[i][var] = (lib_ipm_real_t)ws->ineq_a[i];
            if (ipm != NULL) ipm->rdual[var] += Jg[i][var] * ipm->lam[i];
        }
        else if (type == (uint8_t)LTA_INEQ_FRICTION)
        {
            const int w = (int)ws->ineq_wheel[i];
            const lib_ipm_real_t a = (lib_ipm_real_t)ws->ineq_a[i];
            const lib_ipm_real_t zr = x[w];
            const lib_ipm_real_t zt = x[ws->lateral_col[w]];
            g[i] = LIB_IPM_REAL(0.5) * a * (zr * zr + zt * zt) - LIB_IPM_REAL(0.5);
            Jg[i][w] = a * zr;
            Jg[i][ws->lateral_col[w]] = a * zt;
            if (ipm != NULL)
            {
                ipm->rdual[w] += Jg[i][w] * ipm->lam[i];
                ipm->rdual[ws->lateral_col[w]] += Jg[i][ws->lateral_col[w]] * ipm->lam[i];
            }
        }
        else
        {
            lib_ipm_real_t sum_p = LIB_IPM_REAL(0.0);
            lib_ipm_real_t sum_q = LIB_IPM_REAL(0.0);
            for (int w = 0; w < ws->cfg.wheel_count; w++)
            {
                const lib_ipm_real_t z = x[w];
                sum_p += (lib_ipm_real_t)ws->power_p[w] * z * z;
                sum_q += (lib_ipm_real_t)ws->power_q[w] * z;
            }
            g[i] = LIB_IPM_REAL(0.5) * (lib_ipm_real_t)ws->power_c * sum_p +
                   LIB_IPM_REAL(0.5) * (lib_ipm_real_t)ws->power_d * sum_q -
                   LIB_IPM_REAL(0.5) * (lib_ipm_real_t)ws->power_rhs_normalized;
            for (int w = 0; w < ws->cfg.wheel_count; w++)
            {
                Jg[i][w] = (lib_ipm_real_t)ws->power_c *
                               (lib_ipm_real_t)ws->power_p[w] * x[w] +
                           LIB_IPM_REAL(0.5) * (lib_ipm_real_t)ws->power_d *
                               (lib_ipm_real_t)ws->power_q[w];
                if (ipm != NULL) ipm->rdual[w] += Jg[i][w] * ipm->lam[i];
            }
        }
    }
}

static void LtaIpmIneq(void *ctx, const lib_ipm_real_t *point, lib_ipm_real_t *values,
                       lib_ipm_real_t (*jacobian)[LIB_IPM_MAX_VAR])
{
    LtaEvalInequalities(ctx, point, values, jacobian, NULL, 1u);
}

static void LtaSparseEvaluate(void *ctx, const lib_ipm_real_t *point, LibIpmWorkspace_s *ipm, uint8_t first)
{
    const LtaWorkspace_s *model = ctx;
    LtaIpmGrad(ctx, point, ipm->grad);
    memcpy(ipm->rdual, ipm->grad, model->solve_n * sizeof(ipm->grad[0]));
    for (int row = 0; row < model->eq_num; ++row)
    {
        lib_ipm_real_t sum = LIB_IPM_REAL(0.0);
        for (int col = 0; col < model->solve_n; ++col)
        {
            const lib_ipm_real_t coeff = (lib_ipm_real_t)model->eq_a[row][col];
            if (first) ipm->J[row][col] = coeff;
            sum += coeff * point[col];
            ipm->rdual[col] += coeff * ipm->y[row];
        }
        ipm->h[row] = sum - (lib_ipm_real_t)model->eq_b[row];
    }
    LtaEvalInequalities(model, point, ipm->g, ipm->Jg, ipm, first);
}

static uint8_t LtaIpmEarlyStop(void *ctx, const lib_ipm_real_t *x,
                               lib_ipm_real_t primal_res, lib_ipm_real_t tol)
{
    const LtaWorkspace_s *ws = (const LtaWorkspace_s *)ctx;
    if ((ws->ipm_stage <= 2u) && (primal_res < tol))
    {
        const int kvar = (ws->ipm_stage == 1u) ? ws->kxy : ws->kz;
        if (x[kvar] >= (LIB_IPM_REAL(1.0) - (lib_ipm_real_t)ws->cfg.one_tol))
        {
            return 1u;
        }
    }
    return 0u;
}

/*============================================
 *              单阶段：调用通用 IPM
 *============================================*/
static uint8_t LtaBudgetExpired(void *ctx)
{
    const LtaWorkspace_s *ws = (const LtaWorkspace_s *)ctx;
    return (uint8_t)((ws->cfg.now_us() - ws->solve_start_us) >= ws->cfg.solve_budget_us);
}

static int8_t LtaStageSolve(LtaWorkspace_s *ws, uint8_t stage, uint16_t *iter_out)
{
    LibIpmConfig_s cfg;
    LibIpmProblem_s problem;
    LibIpmResult_s result;

    ws->ipm_stage = stage;
    LibIpmDefaultConfig(&cfg);
    cfg.tol = (lib_ipm_real_t)ws->cfg.tol;
    cfg.max_iter = (uint16_t)ws->cfg.max_iter;
    if ((stage >= 2u) && (ws->cfg.retry_stage_max_iter != 0u) &&
        (ws->cfg.retry_stage_max_iter < cfg.max_iter))
    {
        cfg.max_iter = ws->cfg.retry_stage_max_iter;
    }
#if (LIB_IPM_USE_DOUBLE == 0)
    if (stage == 3u && ws->cfg.joint_yaw_weight > 0.0f)
    {
        /* 摩擦圆贴边时控制固定广义力等式的正则化误差。 */
        cfg.schur_reg = LIB_IPM_REAL(1.0e-7);
    }
    if (stage == 2u)
    {
        cfg.hess_reg = LIB_IPM_REAL(0.1);
        cfg.schur_reg = LIB_IPM_REAL(1.0e-7);
    }
#endif

    memset(&problem, 0, sizeof(problem));
    problem.n = ws->solve_n;
    problem.meq = ws->eq_num;
    problem.mineq = ws->ineq_num;
    problem.ctx = (void *)ws;
    problem.grad = LtaIpmGrad;
    problem.hess = LtaIpmHess;
    problem.eq = LtaIpmEq;
    problem.ineq = LtaIpmIneq;
    problem.early_stop = (ws->cfg.joint_yaw_weight > 0.0f) ? NULL : LtaIpmEarlyStop;
    if (ws->cfg.solve_budget_us != 0u)
    {
        problem.should_cancel = LtaBudgetExpired;
    }

    const uint64_t ipm_start_us = (ws->cfg.now_us != NULL) ? ws->cfg.now_us() : 0u;
    static const LibIpmBlockSolver_s block = {.solve = LtaStructuredBlock, .recover = LtaStructuredRecover};
    static const LibIpmBlockSolver_s sparse = {
        .solve = LtaStructuredBlock, .recover = LtaStructuredRecover, .evaluate = LtaSparseEvaluate};
    const uint8_t structured = (uint8_t)(ws->cfg.use_structured_ipm && ws->cfg.joint_yaw_weight > 0.0f);
    const LibIpmBlockSolver_s *solver = ws->cfg.use_sparse_residuals ? &sparse : &block;
    const int8_t ret = LibIpmSolveWithBlock(&ws->ipm, &cfg, &problem, ws->x, &result,
                                           structured ? solver : NULL);
    if (ws->cfg.now_us != NULL)
    {
        ws->ipm_us += (uint32_t)(ws->cfg.now_us() - ipm_start_us);
    }
    if (iter_out != NULL)
    {
        const uint32_t total = (uint32_t)*iter_out + result.iterations;
        *iter_out = (total > UINT16_MAX) ? UINT16_MAX : (uint16_t)total;
    }
    if (ret == LIB_IPM_OK)
    {
        return LTA_STAGE_OK;
    }
    if ((ret == LIB_IPM_CANCELLED) ||
        ((ws->cfg.solve_budget_us != 0u) && (LtaBudgetExpired(ws) != 0u)))
    {
        ws->budget_stop_stage = stage;
    }
    if (ret == LIB_IPM_NUMERIC)
    {
        return LTA_STAGE_NUMERIC;
    }
    return LTA_STAGE_MAX_ITER;
}

/* 从紧凑坐标恢复物理接地力，固定轮无独立侧向槽。 */
static inline lib_ipm_real_t LtaLateralForce(const LtaWorkspace_s *ws, int i,
                                             lib_ipm_real_t fr, const lib_ipm_real_t *x)
{
    if (ws->lateral_fixed[i]) return LIB_IPM_REAL(0.0);
    if (ws->lateral_col[i] == UINT8_MAX) return ws->lateral_ratio[i] * fr;
    return x[ws->lateral_col[i]] * ws->f0_n;
}

static void LtaFillOutput(LtaWorkspace_s *ws, const LibChassisTorqueAllocInput_s *in,
                          LibChassisTorqueAllocOutput_s *out,
                          const lib_ipm_real_t *x_in)
{
    lib_ipm_real_t fx = LIB_IPM_REAL(0.0);
    lib_ipm_real_t fy = LIB_IPM_REAL(0.0);
    lib_ipm_real_t mz = LIB_IPM_REAL(0.0);
    lib_ipm_real_t power = LIB_IPM_REAL(0.0);
    out->feedforward_scale = ws->feedforward_scale;

    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        const float r = ws->cfg.radius_m[i];
        const lib_ipm_real_t fr = ws->radial_fixed[i] ? LIB_IPM_REAL(0.0) : x_in[i] * ws->f0_n * ws->radial_scale[i];
        const lib_ipm_real_t ft = LtaLateralForce(ws, i, fr, x_in);
        const lib_ipm_real_t c = (lib_ipm_real_t)ws->cos_theta[i];
        const lib_ipm_real_t s = (lib_ipm_real_t)ws->sin_theta[i];

        out->radial_force_n[i] = (float)fr;
        out->lateral_force_n[i] = (float)ft;
        out->wheel_torque_nm[i] = (float)(fr * r);
        out->drive_torque_nm[i] = out->wheel_torque_nm[i] + ws->feedforward_scale * in->feedforward_nm[i];

        fx += fr * c - ft * s;
        fy += fr * s + ft * c;
        mz += (lib_ipm_real_t)ws->cfg.x_m[i] * (fr * s + ft * c) -
              (lib_ipm_real_t)ws->cfg.y_m[i] * (fr * c - ft * s);

        if (ws->power_model_valid != 0u)
        {
            const float w = in->omega_radps[i];
            const float idle = in->k1_w[i] +
                                in->k2_w_per_radps2[i] * w * w +
                                in->k4_w_per_radps[i] * w;
            /* 用实际待下发的总轮矩独立复算，包含铜损交叉项及前馈自身功率。 */
            const float drive = out->drive_torque_nm[i];
            power += (lib_ipm_real_t)idle + in->k3_w_per_nm2[i] * drive * drive +
                     in->k_mech_w_per_n[i] * (drive / r);
        }

        const float fric = ws->fric_radius_n[i];
        if (fric > 1.0e-6)
        {
            out->friction_utilization[i] = (float)(LIB_IPM_SQRT(fr * fr + ft * ft) /
                                                   (lib_ipm_real_t)fric);
        }
        else
        {
            out->friction_utilization[i] = 0.0f;
        }
    }

    out->wrench_fx_n = (float)fx;
    out->ipm_us = ws->ipm_us;
    out->wrench_fy_n = (float)fy;
    out->wrench_mz_nm = (float)mz;
    out->power_w = (ws->power_model_valid != 0u) ? (float)power : 0.0f;
    out->power_limit_w = in->power_limit_w;
    out->power_budget_w = (ws->power_model_valid != 0u) ? ws->power_budget_w : 0.0f;
    out->k_xy = (float)x_in[ws->kxy];
    out->k_z = (float)x_in[ws->kz];
    out->power_model_valid = ws->power_model_valid;
    out->power_constraint_active = (uint8_t)((ws->power_active != 0u) ? 1u : 0u);
    out->power_budget_negative = ws->power_budget_negative;

    uint8_t radial_mask = 0u;
    uint8_t lateral_mask = 0u;
    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        if (ws->radial_fixed[i] != 0u)
        {
            radial_mask = (uint8_t)(radial_mask | (uint8_t)(1u << (uint8_t)i));
        }
        if (ws->lateral_fixed[i] != 0u)
        {
            lateral_mask = (uint8_t)(lateral_mask | (uint8_t)(1u << (uint8_t)i));
        }
    }
    out->radial_fixed_mask = radial_mask;
    out->lateral_fixed_mask = lateral_mask;
}

/* 固定 k，令 z=sqrt(W) F，对 A W^(-1/2) 复用等式 QR，最后还原 F。 */
static uint8_t LtaMinNormForces(LtaWorkspace_s *ws, const LibChassisTorqueAllocInput_s *in, float kxy, float kz,
                                const float *inv_sqrt, lib_ipm_real_t *xf)
{
    int rows = 0;

    memset(ws->eq_a, 0, sizeof(ws->eq_a));
    memset(ws->eq_b, 0, sizeof(ws->eq_b));
    memset(ws->eq_kind, 0, sizeof(ws->eq_kind));

    const float kfx = -in->wrench_fx_n * kxy / ws->f0_n;
    const float kfy = -in->wrench_fy_n * kxy / ws->f0_n;
    const float kmz = -in->wrench_mz_nm * kz / ws->f0_n;

    ws->solve_n = ws->kxy;
    LtaWrenchColumns(ws, inv_sqrt);
    const float target[3] = {kfx, kfy, kmz};
    for (int r = 0; r < 3; ++r)
    {
        float sum = 0.0f;
        for (int i = 0; i < ws->kxy; ++i) sum += ws->eq_a[r][i] * ws->eq_a[r][i];
        const float norm = sqrtf(sum + target[r] * target[r]);
        /* 平行安装等退化几何可能产生 0 = 0，交给降秩和右端一致性检查。 */
        if (norm == 0.0f) continue;
        for (int i = 0; i < ws->kxy; ++i) ws->eq_a[r][i] /= norm;
        ws->eq_b[r] = -target[r] / norm;
    }
    rows = 3;

    rows = LtaAppendContactRows(ws, rows);
    ws->eq_num = (uint8_t)rows;

    if (LtaReduceEqualities(ws) == 0u)
    {
        return 0u;
    }

    /* 被丢弃行的 b 必须与选出行一致。 */
    const uint8_t rank = ws->eq_num;
    for (uint8_t r = rank; r < (uint8_t)rows; r++)
    {
        float b_expected = 0.0f;
        for (uint8_t k = 0u; k < rank; k++)
        {
            b_expected += ws->eq_alpha[r][k] * ws->eq_b[k];
        }
        if (LtaAbs(ws->eq_b[r] - b_expected) > LTA_EQ_CONSIST_TOL)
        {
            return 0u;
        }
    }

    /* 最小范数解：A = B^T Q（Q 行正交），先解 B^T y = b，再 x = Q^T y。 */
    lib_ipm_real_t y[LTA_VAR_NUM] = {LIB_IPM_REAL(0.0)};
    for (uint8_t r = 0u; r < rank; r++)
    {
        lib_ipm_real_t sum = (lib_ipm_real_t)ws->eq_b[r];
        for (uint8_t k = 0u; k < r; k++)
        {
            sum -= (lib_ipm_real_t)ws->eq_rmat[k][r] * y[k];
        }
        y[r] = sum / (lib_ipm_real_t)ws->eq_rmat[r][r];
    }
    for (uint8_t c = 0u; c < ws->kxy; c++)
    {
        xf[c] = LIB_IPM_REAL(0.0);
        for (uint8_t r = 0u; r < rank; r++)
        {
            xf[c] += y[r] * (lib_ipm_real_t)ws->eq_basis[r][c];
        }
        if (inv_sqrt) xf[c] *= inv_sqrt[ws->force_wheel[c]];
    }
    return 1u;
}

/* 等权合力范数在正交旋转下不变。Init 暂将舵轮表示为车体 x/y 两轴，
 * 用三个单位广义力构造最小范数映射。秩不足时每拍按实际目标检查一致性。 */
static void LtaPrepareNominalMap(LtaWorkspace_s *ws)
{
    for (int i = 0; i < ws->cfg.wheel_count; ++i)
        if (ws->lateral_col[i] != UINT8_MAX) ws->axis_x[i] = 1.0f;
    ws->f0_n = 1.0f;
    for (int r = 0; r < 3; ++r)
    {
        LibChassisTorqueAllocInput_s *unit = &ws->adjusted;
        unit->wrench_fx_n = r == 0 ? 1.0f : 0.0f;
        unit->wrench_fy_n = r == 1 ? 1.0f : 0.0f;
        unit->wrench_mz_nm = r == 2 ? 1.0f : 0.0f;
        if (!LtaMinNormForces(ws, unit, 1.0f, 1.0f, NULL, ws->x) || ws->eq_num != 3u) return;
        for (int j = 0; j < ws->kxy; ++j) ws->nominal_map[r][j] = (float)ws->x[j];
    }
    ws->nominal_ready = 1u;
}

static uint8_t LtaNominalForces(LtaWorkspace_s *ws, const LibChassisTorqueAllocInput_s *in,
                                lib_ipm_real_t *xf)
{
    uint8_t cached = ws->nominal_ready;
    for (int i = 0; i < ws->cfg.wheel_count; ++i)
        if (ws->radial_fixed[i] || (ws->lateral_fixed[i] && ws->lateral_col[i] != UINT8_MAX)) cached = 0u;
    if (!cached) return LtaMinNormForces(ws, in, 1.0f, 1.0f, NULL, xf);

    const float fx = in->wrench_fx_n / ws->f0_n;
    const float fy = in->wrench_fy_n / ws->f0_n;
    const float mz = in->wrench_mz_nm / ws->f0_n;
    for (int j = 0; j < ws->kxy; ++j)
        xf[j] = ws->nominal_map[0][j] * fx + ws->nominal_map[1][j] * fy + ws->nominal_map[2][j] * mz;
    for (int i = 0; i < ws->cfg.wheel_count; ++i)
    {
        const uint8_t col = ws->lateral_col[i];
        if (col == UINT8_MAX) continue;
        const lib_ipm_real_t x = xf[i], y = xf[col];
        xf[i] = ws->cos_theta[i] * x + ws->sin_theta[i] * y;
        xf[col] = ws->cos_theta[i] * y - ws->sin_theta[i] * x;
    }
    return 1u;
}

static uint8_t LtaTryMinNormFastPath(LtaWorkspace_s *ws, const LibChassisTorqueAllocInput_s *in,
                                     LibChassisTorqueAllocOutput_s *out,
                                     lib_ipm_real_t *scaled)
{
    lib_ipm_real_t xf[LTA_VAR_KXY];
    if (!LtaNominalForces(ws, in, xf)) return 0u;

    /* 约束检查：用真实力，而不是归一化 x。 */
    lib_ipm_real_t fx = LIB_IPM_REAL(0.0);
    lib_ipm_real_t fy = LIB_IPM_REAL(0.0);
    lib_ipm_real_t mz = LIB_IPM_REAL(0.0);
    lib_ipm_real_t quadratic = LIB_IPM_REAL(0.0);
    lib_ipm_real_t linear = LIB_IPM_REAL(0.0);
    lib_ipm_real_t scale = LIB_IPM_REAL(1.0);
    const lib_ipm_real_t eq_tol = LIB_IPM_REAL(1.0e-4) * (lib_ipm_real_t)ws->f0_n +
                                  LIB_IPM_REAL(1.0e-6);
    const lib_ipm_real_t feas_rel = LIB_IPM_REAL(1.0e-4);
    uint8_t violations = 0u;
    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        if (ws->radial_fixed[i] != 0u)
        {
            xf[i] = LIB_IPM_REAL(0.0);
        }
        if (ws->lateral_fixed[i] && ws->lateral_col[i] != UINT8_MAX) xf[ws->lateral_col[i]] = 0;
        const lib_ipm_real_t u = xf[i] * ws->f0_n;
        const lib_ipm_real_t fr = u * ws->radial_scale[i];
        const lib_ipm_real_t ft = LtaLateralForce(ws, i, fr, xf);
        if ((LIB_IPM_ISFINITE(fr) == 0) || (LIB_IPM_ISFINITE(ft) == 0))
        {
            return 0u;
        }
        /* 缩放接地力时前馈保持不变，正负方向可用余量不同。 */
        const lib_ipm_real_t bias = (lib_ipm_real_t)ws->bias_n[i];
        const lib_ipm_real_t room = (lib_ipm_real_t)ws->fmax_n[i] - (fr >= 0 ? bias : -bias);
        if ((scaled != NULL) && (LIB_IPM_FABS(fr) * scale > room))
        {
            scale = room / LIB_IPM_FABS(fr);
        }
        if (LIB_IPM_FABS(fr + bias) > (lib_ipm_real_t)ws->fmax_n[i])
        {
            violations |= LIB_CHASSIS_TORQUE_ALLOC_VIOL_TORQUE;
        }
        if (ws->fric_radius_n[i] > 0.0f)
        {
            const lib_ipm_real_t fnorm = LIB_IPM_SQRT(fr * fr + ft * ft);
            if ((scaled != NULL) && (fnorm * scale > (lib_ipm_real_t)ws->fric_radius_n[i]))
            {
                scale = (lib_ipm_real_t)ws->fric_radius_n[i] / fnorm;
            }
            if (fnorm > (lib_ipm_real_t)ws->fric_radius_n[i] *
                             (LIB_IPM_REAL(1.0) + feas_rel))
            {
                violations |= LIB_CHASSIS_TORQUE_ALLOC_VIOL_FRICTION;
            }
        }
        else if ((LIB_IPM_FABS(fr) > eq_tol) || (LIB_IPM_FABS(ft) > eq_tol))
        {
            return 0u;
        }
        const lib_ipm_real_t c = (lib_ipm_real_t)ws->cos_theta[i];
        const lib_ipm_real_t s = (lib_ipm_real_t)ws->sin_theta[i];
        fx += fr * c - ft * s;
        fy += fr * s + ft * c;
        mz += (lib_ipm_real_t)ws->cfg.x_m[i] * (fr * s + ft * c) -
              (lib_ipm_real_t)ws->cfg.y_m[i] * (fr * c - ft * s);
        if (ws->power_active != 0u)
        {
            quadratic += (lib_ipm_real_t)ws->power_p[i] * u * u;
            linear += (lib_ipm_real_t)ws->power_q[i] * u;
        }
    }

    if ((LIB_IPM_FABS(fx - (lib_ipm_real_t)in->wrench_fx_n) > eq_tol) ||
        (LIB_IPM_FABS(fy - (lib_ipm_real_t)in->wrench_fy_n) > eq_tol) ||
        (LIB_IPM_FABS(mz - (lib_ipm_real_t)in->wrench_mz_nm) > eq_tol))
    {
        return 0u;
    }
    if ((ws->power_active != 0u) && (ws->power_budget_w > LTA_POWER_EPS_W))
    {
        const lib_ipm_real_t budget = (lib_ipm_real_t)ws->power_rhs_w;
        const lib_ipm_real_t p_used = quadratic + linear;
        if (!LIB_IPM_ISFINITE(p_used))
        {
            return 0u;
        }
        /* 预算非正时原点可能不可行，不能沿用基于正根的缩放初值。 */
        if (budget <= LIB_IPM_REAL(0.0))
        {
            scale = LIB_IPM_REAL(0.0);
        }
        else if ((scaled != NULL) && (scale * (quadratic * scale + linear) > budget))
        {
            const lib_ipm_real_t root = LIB_IPM_SQRT(linear * linear + LIB_IPM_REAL(4.0) * quadratic * budget);
            scale = (linear >= LIB_IPM_REAL(0.0)) ? LIB_IPM_REAL(2.0) * budget / (root + linear)
                                                  : (root - linear) / (LIB_IPM_REAL(2.0) * quadratic);
        }
        if (p_used > budget + LIB_IPM_REAL(1.0e-6))
        {
            violations |= LIB_CHASSIS_TORQUE_ALLOC_VIOL_POWER;
        }
    }
    out->min_norm_violation_mask = violations;
    if (violations != 0u)
    {
        if ((scaled != NULL) && (scale > LIB_IPM_REAL(0.0)) && (scale <= LIB_IPM_REAL(1.0)))
        {
            scale *= LIB_IPM_REAL(0.9999);
            for (int force = 0; force < ws->kxy; force++)
            {
                scaled[force] = scale * xf[force];
            }
            scaled[ws->kxy] = scale;
            scaled[ws->kz] = scale;
        }
        return 0u;
    }

    lib_ipm_real_t x[LTA_VAR_NUM] = {LIB_IPM_REAL(0.0)};
    for (int i = 0; i < ws->kxy; i++)
    {
        x[i] = xf[i];
    }
    x[ws->kxy] = LIB_IPM_REAL(1.0);
    x[ws->kz] = LIB_IPM_REAL(1.0);

    LtaFillOutput(ws, in, out, x);
    out->k_xy_raw = 1.0f;
    out->k_z_raw = 1.0f;
    out->fallback = (uint8_t)LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_NONE;
    out->converged = 1u;
    out->valid = 1u;
    out->k_xy_set_to_one = 1u;
    out->k_z_set_to_one = 1u;
    out->min_norm_fast_path = 1u;
    return 1u;
}

/* 固定 k 后重新核对车体等式、各轮物理约束和含实际前馈的功率。 */
static uint8_t LtaAcceptRedistribution(LtaWorkspace_s *ws, LibChassisTorqueAllocOutput_s *out,
                                       lib_ipm_real_t *x, uint8_t method)
{
    const LibChassisTorqueAllocInput_s *in = &ws->adjusted;
    LibChassisTorqueAllocOutput_s *next = &ws->candidate;
    x[ws->kxy] = out->k_xy;
    x[ws->kz] = out->k_z;
    float before = 0.0f, after = 0.0f;
    for (unsigned i = 0; i < ws->cfg.wheel_count; ++i)
    {
        if (ws->radial_fixed[i]) x[i] = 0;
        if (ws->lateral_fixed[i] && ws->lateral_col[i] != UINT8_MAX) x[ws->lateral_col[i]] = 0;
    }
    *next = *out;
    LtaFillOutput(ws, in, next, x);
    const float tol = 2.0e-4f * ws->f0_n + 1.0e-5f;
    if (!(fabsf(next->wrench_fx_n - in->wrench_fx_n * out->k_xy) <= tol) ||
        !(fabsf(next->wrench_fy_n - in->wrench_fy_n * out->k_xy) <= tol) ||
        !(fabsf(next->wrench_mz_nm - in->wrench_mz_nm * out->k_z) <= tol) ||
        (in->power_enable && (!next->power_model_valid || !isfinite(next->power_w) ||
                              next->power_w > in->power_limit_w + 0.001f))) return 0u;
    for (unsigned i = 0; i < ws->cfg.wheel_count; ++i)
    {
        if (!(fabsf(next->drive_torque_nm[i]) <= ws->cfg.torque_max_nm[i]) ||
            !(next->friction_utilization[i] <= 1.0001f)) return 0u;
        const float fr = next->radial_force_n[i], ft = next->lateral_force_n[i];
        const float br = out->radial_force_n[i], bt = out->lateral_force_n[i];
        before += in->force_weight[i] * (br * br + bt * bt);
        after += in->force_weight[i] * (fr * fr + ft * ft);
    }
    if (!(after <= before * 1.00001f + 1.0e-6f)) return 0u;
    next->redistribution = method;
    *out = *next;
    return 1u;
}

/* 第一阶段等权，两阶段共用有效摩擦圆和计时预算，重分配不改变 k。 */
static void LtaRedistribute(LtaWorkspace_s *ws, const LibChassisTorqueAllocInput_s *in, LibChassisTorqueAllocOutput_s *out)
{
    if (!out->converged || !(ws->cfg.joint_yaw_weight > 0.0f)) return;
    uint8_t requested = 0u, change_ff = 0u;
    for (unsigned i = 0; i < ws->cfg.wheel_count; ++i)
    {
        if (in->force_weight[i] > 1.0f) requested = 1u;
        if (in->feedforward_reduction[i] > 0.0f && in->feedforward_nm[i] != 0.0f) change_ff = 1u;
    }
    if (!requested && !change_ff) return;

    out->redistribution = LTA_REDISTRIBUTION_BASELINE;
    LibChassisTorqueAllocInput_s *adjusted = &ws->adjusted;
    *adjusted = *in;
    float inv_sqrt[LTA_WHEEL_NUM] = {0};
    for (unsigned i = 0; i < ws->cfg.wheel_count; ++i)
    {
        const float w = in->force_weight[i] > 0.0f ? in->force_weight[i] : 1.0f;
        adjusted->force_weight[i] = w;
        inv_sqrt[i] = 1.0f / sqrtf(w);
        ws->baseline[i] = out->radial_force_n[i] / (ws->f0_n * ws->radial_scale[i]);
        if (ws->lateral_col[i] != UINT8_MAX)
            ws->baseline[ws->lateral_col[i]] = out->lateral_force_n[i] / ws->f0_n;
        adjusted->feedforward_nm[i] *= 1.0f - in->feedforward_reduction[i];
        ws->bias_n[i] = adjusted->feedforward_nm[i] / ws->cfg.radius_m[i];
    }
    ws->baseline[ws->kxy] = out->k_xy;
    ws->baseline[ws->kz] = out->k_z;
    /* 保持基准统一前馈限幅，不将省出的功率分给其他轮的前馈。 */
    LtaPreparePower(ws, adjusted, out->feedforward_scale);
    const uint8_t eq_ok = LtaMinNormForces(ws, in, out->k_xy, out->k_z, inv_sqrt, ws->x);
    if (eq_ok && LtaAcceptRedistribution(ws, out, ws->x, LTA_REDISTRIBUTION_QR)) return;

    /* 基准力是同拍热启动点。固定两个 k 后不再使用 near-one、余量或缩放重试。 */
    if (ws->cfg.solve_budget_us && LtaBudgetExpired(ws))
    {
        out->budget_stop_stage = 3u;
    }
    else if (eq_ok)
    {
        /* 复用已降秩的 A W^(-1/2) 和固定 k 的右端，将列从 z 坐标还原到 F。
         * 固定为零的单轮力行只改变非零系数，右端仍为零。无需额外两行 k 等式。 */
        for (uint8_t row = 0u; row < ws->eq_num; ++row)
        {
            for (uint8_t col = 0u; col < ws->kxy; ++col)
                ws->eq_a[row][col] /= inv_sqrt[ws->force_wheel[col]];
        }
        LtaBuildInequalities(ws, 1u);
        memcpy(ws->x, ws->baseline, sizeof(ws->x));
        const int8_t status = LtaStageSolve(ws, 3u, &out->iterations[2]);
        out->ipm_us = ws->ipm_us;
        out->budget_stop_stage = ws->budget_stop_stage;
        if (status == LTA_STAGE_OK && LtaAcceptRedistribution(ws, out, ws->x, LTA_REDISTRIBUTION_IPM)) return;
    }
    /* 贴边无严格内点或预算用尽时，先尝试只减助滑前馈；不可行则保留本拍基准解。 */
    if (change_ff) (void)LtaAcceptRedistribution(ws, out, ws->baseline, LTA_REDISTRIBUTION_FF_ONLY);
}

/*============================================
 *              对外接口
 *============================================*/
void LibChassisTorqueAllocDefaultConfig(LibChassisTorqueAllocConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->wheel_count = LTA_WHEEL_NUM;
    cfg->joint_force_weight = 0.1f;
    cfg->joint_target = 1.5f;
    cfg->mu = 0.7f;
    cfg->k_fix_margin = 1.0e-3f;
    cfg->k_fix_rel_margin = 1.0e-2f;
    cfg->one_tol = 1.0e-4f;
    cfg->tol = 1.0e-4f;
    cfg->max_iter = 40u;
    cfg->max_stage_retry = 2u;
}

int8_t LibChassisTorqueAllocInit(LibChassisTorqueAllocInstance_s *ws,
                                 const LibChassisTorqueAllocConfig_s *cfg)
{
    if (ws == NULL || cfg == NULL || !cfg->wheel_count || cfg->wheel_count > LTA_WHEEL_NUM)
    {
        return LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG;
    }
    if ((LtaFinite(cfg->mu) == 0u) || (cfg->mu < 0.0f) ||
        (LtaFinite(cfg->k_fix_margin) == 0u) || (cfg->k_fix_margin < 0.0f) ||
        (LtaFinite(cfg->k_fix_rel_margin) == 0u) || (cfg->k_fix_rel_margin < 0.0f) ||
        (LtaFinite(cfg->one_tol) == 0u) || (cfg->one_tol < 0.0f) || (cfg->one_tol > 1.0f) ||
        (LtaFinite(cfg->tol) == 0u) || (cfg->tol <= 0.0f) || (cfg->max_iter == 0u) ||
        ((cfg->solve_budget_us != 0u) && (cfg->now_us == NULL)) ||
        (LtaFinite(cfg->joint_yaw_weight) == 0u) || (cfg->joint_yaw_weight < 0.0f) ||
        !LtaFinite(cfg->joint_force_weight) || !(cfg->joint_force_weight > 0.0f) ||
        !LtaFinite(cfg->joint_target) || cfg->joint_target < 1.0f ||
        !(cfg->feedforward_power_fraction >= 0.0f && cfg->feedforward_power_fraction < 1.0f))
    {
        return LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG;
    }
    unsigned rudders = 0u;
    for (int i = 0; i < cfg->wheel_count; i++)
    {
        const LibChassisTorqueWheelKind_e kind = cfg->wheel_kind[i];
        if (kind == LTA_WHEEL_RUDDER && ++rudders > LIB_CHASSIS_TORQUE_ALLOC_MAX_RUDDERS)
            return LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG;
        if ((kind != LTA_WHEEL_RUDDER && kind != LTA_WHEEL_OMNI && kind != LTA_WHEEL_MECANUM) ||
            (kind != LTA_WHEEL_RUDDER && !LtaFinite(cfg->mount_angle_rad[i])) ||
            (kind == LTA_WHEEL_MECANUM && (!LtaFinite(cfg->roller_angle_rad[i]) ||
                                            fabsf(sinf(cfg->roller_angle_rad[i])) < 1.0e-4f)) ||
            (LtaFinite(cfg->x_m[i]) == 0u) || (LtaFinite(cfg->y_m[i]) == 0u) ||
            (LtaFinite(cfg->radius_m[i]) == 0u) || (cfg->radius_m[i] <= 0.0f) ||
            (LtaFinite(cfg->torque_max_nm[i]) == 0u) || (cfg->torque_max_nm[i] < 0.0f))
        {
            return LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG;
        }
    }

    /* 支持传入实例自身的配置重新初始化。未使用的轮位不占变量。 */
    const LibChassisTorqueAllocConfig_s saved = *cfg;
    memset(ws, 0, sizeof(*ws));
    ws->cfg = saved;
    cfg = &ws->cfg;
    ws->inv_wheel_count = 1.0f / (float)cfg->wheel_count;
    ws->kxy = cfg->wheel_count;
    for (int i = 0; i < cfg->wheel_count; i++)
    {
        if (cfg->wheel_kind[i] != LTA_WHEEL_RUDDER)
        {
            ws->sin_theta[i] = sinf(cfg->mount_angle_rad[i]);
            ws->cos_theta[i] = cosf(cfg->mount_angle_rad[i]);
        }
        if (cfg->wheel_kind[i] == LTA_WHEEL_MECANUM)
        {
            const float beta = cfg->roller_angle_rad[i];
            ws->lateral_ratio[i] = -cosf(beta) / sinf(beta);
        }
        ws->force_wheel[i] = (uint8_t)i;
        ws->lateral_col[i] = UINT8_MAX;
        ws->radial_scale[i] = 1.0f;
        if (cfg->wheel_kind[i] == LTA_WHEEL_RUDDER)
        {
            ws->lateral_col[i] = ws->kxy;
            ws->force_wheel[ws->kxy++] = (uint8_t)i;
        }
        else
        {
            /* 以有符号合力 u 为坐标，使目标仍是 u²，保留物理 Fr 用于轮矩、功率和输出。 */
            const float t = ws->lateral_ratio[i];
            const float scale = 1.0f / sqrtf(1.0f + t * t);
            ws->radial_scale[i] = scale;
            ws->axis_x[i] = (ws->cos_theta[i] - t * ws->sin_theta[i]) * scale;
            ws->axis_y[i] = (ws->sin_theta[i] + t * ws->cos_theta[i]) * scale;
        }
        ws->fmax_n[i] = (cfg->torque_max_nm[i] > 0.0f) ?
                          (cfg->torque_max_nm[i] / cfg->radius_m[i]) : 0.0f;
        const float r = hypotf(cfg->x_m[i], cfg->y_m[i]);
        ws->r_ref = LtaMax(ws->r_ref, r);
    }
    if (ws->r_ref < 1.0e-3f)
    {
        ws->r_ref = 1.0f;
    }
    ws->kz = (uint8_t)(ws->kxy + 1u);
    LtaPrepareNominalMap(ws);
    ws->solve_n = (uint8_t)(ws->kz + 1u);
    ws->inited = 1u;
    return LIB_CHASSIS_TORQUE_ALLOC_OK;
}

int8_t LibChassisTorqueAllocSolve(LibChassisTorqueAllocInstance_s *ws,
                                  const LibChassisTorqueAllocInput_s *in,
                                  LibChassisTorqueAllocOutput_s *out)
{
    if (out == NULL)
    {
        return LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG;
    }
    memset(out, 0, sizeof(*out));

    if ((ws == NULL) || (in == NULL) || (ws->inited == 0u))
    {
        return LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG;
    }
    if ((LtaFinite(in->wrench_fx_n) == 0u) ||
        (LtaFinite(in->wrench_fy_n) == 0u) ||
        (LtaFinite(in->wrench_mz_nm) == 0u))
    {
        return LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG;
    }
    for (int i = 0; i < ws->cfg.wheel_count; i++)
    {
        if ((ws->cfg.wheel_kind[i] == LTA_WHEEL_RUDDER && !LtaFinite(in->steer_angle_rad[i])) ||
            !LtaFinite(in->force_weight[i]) || !(in->force_weight[i] == 0.0f || in->force_weight[i] >= 1.0f) ||
            !(in->friction_reduction[i] >= 0.0f && in->friction_reduction[i] <= 1.0f) ||
            !(in->feedforward_reduction[i] >= 0.0f && in->feedforward_reduction[i] <= 1.0f) ||
            !(LtaAbs(in->feedforward_nm[i]) <= ws->cfg.torque_max_nm[i]))
        {
            return LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG;
        }
    }

    ws->budget_stop_stage = 0u;
    ws->ipm_us = 0u;
    if (ws->cfg.solve_budget_us != 0u)
    {
        ws->solve_start_us = ws->cfg.now_us();
    }
    out->min_norm_violation_mask = LIB_CHASSIS_TORQUE_ALLOC_VIOL_OTHER;
    LtaPrepareModel(ws, in);
    lib_ipm_real_t x1[LTA_VAR_NUM] = {LIB_IPM_REAL(0.0)};
    const uint8_t joint = (uint8_t)(ws->cfg.joint_yaw_weight > 0.0f);
    if (LtaTryMinNormFastPath(ws, in, out, (joint != 0u) ? x1 : NULL) != 0u)
    {
        LtaRedistribute(ws, in, out);
        return LIB_CHASSIS_TORQUE_ALLOC_OK;
    }
    LtaBuildInequalities(ws, 0u);

    uint16_t iters1 = 0u;
    uint8_t stage1_ok = 0u;
    if (joint == 0u)
    {
        x1[ws->kxy] = 0.5;
        x1[ws->kz] = 0.5;
    }

    if (LtaBuildEqualities(ws, 1u, in) != 0u)
    {
        if (LtaSetEqualityRhs(ws, 1u, 0.0f, 0.0f) != 0u)
        {
            memcpy(ws->x, x1, sizeof(x1));
            if (LtaStageSolve(ws, 1u, &iters1) == LTA_STAGE_OK)
            {
                stage1_ok = 1u;
                memcpy(x1, ws->x, sizeof(x1));
            }
        }
    }

    if (joint != 0u)
    {
        LtaFillOutput(ws, in, out, x1);
        out->k_xy_raw = out->k_xy;
        out->k_z_raw = out->k_z;
        out->valid = 1u;
        out->converged = stage1_ok;
        out->iterations[0] = iters1;
        out->budget_stop_stage = ws->budget_stop_stage;
        if (stage1_ok == 0u)
        {
            out->fallback = (x1[ws->kxy] > LIB_IPM_REAL(0.0)) ? LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_SCALED
                                                                  : LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_ZERO;
        }
        LtaRedistribute(ws, in, out);
        return LIB_CHASSIS_TORQUE_ALLOC_OK;
    }

    lib_ipm_real_t x2[LTA_VAR_NUM] = {LIB_IPM_REAL(0.0)};
    lib_ipm_real_t x3[LTA_VAR_NUM] = {LIB_IPM_REAL(0.0)};
    uint16_t iters2 = 0u;
    uint16_t iters3 = 0u;
    uint8_t retry_count = 0u;
    const float k1_raw = (stage1_ok != 0u) ? (float)x1[ws->kxy] : 0.0f;
    float k2_raw = 0.0f;
    float k1_use = 0.0f;
    float k2_use = 0.0f;
    uint8_t stage2_ok = 0u;
    uint8_t stage3_ok = 0u;

    if (stage1_ok != 0u)
    {
        if ((k1_raw >= (1.0 - ws->cfg.one_tol)) && (k1_raw < 1.0))
        {
            k1_use = 1.0;
        }
        else
        {
            const float margin = LtaEffectiveMargin(&ws->cfg, k1_raw);
            k1_use = LtaClamp(k1_raw - margin, 0.0, 1.0);
        }

        const float margin1 = LtaEffectiveMargin(&ws->cfg, k1_raw);
        const float step1 = (margin1 > 0.0f) ? margin1 : (0.01f * k1_use);
        const uint8_t eq2_ok = LtaBuildEqualities(ws, 2u, in);
        uint8_t attempt = 0u;
        while ((eq2_ok != 0u) && (attempt <= ws->cfg.max_stage_retry))
        {
            if (LtaSetEqualityRhs(ws, 2u, k1_use, 0.0f) != 0u)
            {
                memcpy(ws->x, x1, sizeof(x1));
                ws->x[ws->kxy] = k1_use;
                if (LtaStageSolve(ws, 2u, &iters2) == LTA_STAGE_OK)
                {
                    stage2_ok = 1u;
                    memcpy(x2, ws->x, sizeof(x2));
                    k2_raw = (float)x2[ws->kz];
                    break;
                }
            }
            if ((ws->budget_stop_stage != 0u) || (attempt >= ws->cfg.max_stage_retry))
            {
                break;
            }
            if (k1_use > k1_raw)
            {
                k1_use = LtaClamp(k1_raw - step1, 0.0, 1.0);
            }
            else if (step1 > 0.0)
            {
                k1_use = LtaClamp(k1_use - step1, 0.0, 1.0);
            }
            attempt++;
            retry_count++;
        }
    }

    if (stage2_ok != 0u)
    {
        /* stage3 直接固定到 stage2 的原始 k_z：stage2 的解本身就证明了该点可行。
         * 只有 near-1 规则把 k_z 抬到 1 时才需要先尝试 1，失败后退回 k_z_raw。
         * 不能像 stage2 那样无条件减余量：可用轮不足/约束紧时，固定 k_xy 后的
         * 可行 k_z 集合可能退化成单点，减余量会反而无解。 */
        if ((k2_raw >= (1.0 - ws->cfg.one_tol)) && (k2_raw < 1.0))
        {
            k2_use = 1.0;
        }
        else
        {
            k2_use = k2_raw;
        }

        const float margin2 = LtaEffectiveMargin(&ws->cfg, k2_raw);
        const float step2 = (margin2 > 0.0f) ? margin2 : (0.01f * k2_use);
        const uint8_t eq3_ok = LtaBuildEqualities(ws, 3u, in);
        uint8_t attempt = 0u;
        while ((eq3_ok != 0u) && (attempt <= ws->cfg.max_stage_retry))
        {
            if (LtaSetEqualityRhs(ws, 3u, k1_use, k2_use) != 0u)
            {
                memcpy(ws->x, x2, sizeof(x2));
                ws->x[ws->kxy] = k1_use;
                ws->x[ws->kz] = k2_use;
                if (LtaStageSolve(ws, 3u, &iters3) == LTA_STAGE_OK)
                {
                    stage3_ok = 1u;
                    memcpy(x3, ws->x, sizeof(x3));
                    break;
                }
            }
            if ((ws->budget_stop_stage != 0u) || (attempt >= ws->cfg.max_stage_retry))
            {
                break;
            }
            if (k2_use > k2_raw)
            {
                k2_use = k2_raw;
            }
            else if (step2 > 0.0)
            {
                k2_use = LtaClamp(k2_use - step2, 0.0, 1.0);
            }
            attempt++;
            retry_count++;
        }
    }

    if (stage3_ok != 0u)
    {
        LtaFillOutput(ws, in, out, x3);
        out->k_xy_raw = (float)k1_raw;
        out->k_z_raw = (float)k2_raw;
        out->fallback = (uint8_t)LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_NONE;
        out->converged = 1u;
    }
    else if (stage2_ok != 0u)
    {
        LtaFillOutput(ws, in, out, x2);
        out->k_xy_raw = (float)k1_raw;
        out->k_z_raw = (float)k2_raw;
        out->fallback = (uint8_t)LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_STAGE2;
        out->converged = 0u;
    }
    else if (stage1_ok != 0u)
    {
        LtaFillOutput(ws, in, out, x1);
        out->k_xy_raw = (float)k1_raw;
        out->k_z_raw = (float)x1[ws->kz];
        out->fallback = (uint8_t)LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_STAGE1;
        out->converged = 0u;
    }
    else
    {
        lib_ipm_real_t x_zero[LTA_VAR_NUM];
        memset(x_zero, 0, sizeof(x_zero));
        LtaFillOutput(ws, in, out, x_zero);
        out->k_xy_raw = 0.0f;
        out->k_z_raw = 0.0f;
        out->fallback = (uint8_t)LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_ZERO;
        out->converged = 0u;
    }

    out->valid = 1u;
    out->k_xy_set_to_one = (uint8_t)((k1_raw >= (1.0 - ws->cfg.one_tol)) &&
                                     (out->k_xy == 1.0f));
    out->k_z_set_to_one = (uint8_t)((k2_raw >= (1.0 - ws->cfg.one_tol)) &&
                                    (out->k_z == 1.0f));
    out->retry_count = retry_count;
    out->budget_stop_stage = ws->budget_stop_stage;
    out->iterations[0] = iters1;
    out->iterations[1] = iters2;
    out->iterations[2] = iters3;
    return LIB_CHASSIS_TORQUE_ALLOC_OK;
}
