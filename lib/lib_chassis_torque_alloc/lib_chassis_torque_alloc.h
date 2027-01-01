/**
 * @file lib_chassis_torque_alloc.h
 * @brief 多轮底盘转矩矢量分配：联合目标或三级字典序 SOCP
 *
 * 建模来源：docs/四轮驱动车辆转矩矢量分配的数学建模与求解.md
 *
 * 决策变量（实际轮数 n，其中舵轮 s 个）：
 *   x = [u[0..n-1], 独立舵轮 F_t[0..s-1], k_xy, k_z]，共 n+s+2 个。
 *   舵轮、全向轮 u=Fr，麦轮 u=Fr·sqrt(1+cot²β)。联合模式固定 k 重分配仅求 n+s 个力。
 *   固定轮在 Init 时消去 Ft，摩擦与含前馈的转矩约束相交为一个区间。
 *   F_ri：第 i 轮沿当前轮面方向（舵角 theta_i）的径向力 [N]
 *   F_ti：轮面逆时针 90° 的侧向力 [N]。全向轮为 0，麦轮为 -cot(β)·F_ri
 *   k_xy：纵向/侧向需求统一降额，0..1
 *   k_z ：横摆力矩需求降额，0..1
 *
 * joint_yaw_weight > 0 时联合求解；为 0 时使用三级字典序：
 *   1) max k_xy（完整约束）
 *   2) 固定 k_xy，max k_z
 *   3) 固定 k_xy、k_z，min Σ(F_ri² + F_ti²)
 *
 * 联合模式按需固定基准 k 重分配。以下 τ_ff,i 使用本阶段实际前馈。
 * 约束：
 *   3 条整车等式（Fx/Fy/Mz）、逐轮轮端转矩盒 |R·F_ri + feedforward_scale·τ_ff,i| <= M_i、
 *   各轮轮胎摩擦圆 F_ri² + F_ti² <= (μ·F_Ni·(1−friction_reduction[i]))²、
 *   1 条总功率上限 ΣP_i <= P_limit、
 *   k_xy/k_z 盒约束 0..1。
 *
 * 求解器：
 *   本模块只构建底盘专用 SOCP 模型（变量/等式/摩擦圆/功率/阶段调度），
 *   原对偶内点法调用仓库通用模块 `BetaRobot/lib/lib_ipm`；接口/输出/底盘模型系数为 float，
 *   IPM 标量类型由 LIB_IPM_USE_DOUBLE 切换（默认 float）。
 *   每个实例持有独立工作区，无堆分配。非线性约束只包含摩擦圆和功率二次式，
 *   消去松弛量后 KKT 阶数最多 2(n+s+2)。
 *
 * 功率模型：
 *   b_i = feedforward_scale·τ_ff,i/R_i，F_di = F_ri + b_i。仅功率与驱动力矩使用 F_di。
 *   P_i = k1_i + k2_i·ω_i² + k3_i·(R_i·F_di)² + k4_i·ω_i + k_mech_i·F_di
 *   展开后 p_i = k3_i·R_i²，q_i = k_mech_i + 2p_i·b_i。
 *   P_avail = P_limit - Σ(k1_i + k2_i·ω_i² + k4_i·ω_i)。
 *   Σ(p_i·F_ri² + q_i·F_ri + p_i·b_i² + k_mech_i·b_i) <= P_avail。
 *
 * 退化处理：
 *   - F_Ni<=0 或 μ<=0 的轮子径向/切向力都固定为 0；
 *   - 轮端转矩上限不足的轮子径向力固定为 0，仅舵轮可保留独立侧向力；
 *   - P_avail<=0 且该轮力会影响功率时，保守地把径向力固定为 0。
 *
 * @note 同一实例需串行访问。上电/改配置时调用一次 Init，之后每拍 Solve。
 * @note 本模块不做舵角/法向力/功率系数估计，全部由调用方作为输入给出。
 */

#ifndef __LIB_CHASSIS_TORQUE_ALLOC_H
#define __LIB_CHASSIS_TORQUE_ALLOC_H

#include <stdint.h>
#include "lib_ipm.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 应用目标统一指定容量。实例的实际轮数由 cfg.wheel_count 给出。 */
#ifndef LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM
#define LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM 4u
#endif
#if LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM < 1 || LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM > 8
#error "wheel capacity must be 1..8 (uint8_t wheel masks)"
#endif

/* 全向轮/麦轮专用工程可在应用目标设为 0，缩小静态工作区。 */
#ifndef LIB_CHASSIS_TORQUE_ALLOC_MAX_RUDDERS
#define LIB_CHASSIS_TORQUE_ALLOC_MAX_RUDDERS LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM
#endif
#if LIB_CHASSIS_TORQUE_ALLOC_MAX_RUDDERS < 0 || LIB_CHASSIS_TORQUE_ALLOC_MAX_RUDDERS > LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM
#error "rudder capacity must be between 0 and wheel capacity"
#endif

enum
{
    LTA_WHEEL_NUM = LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM,
    LTA_VAR_KXY = LTA_WHEEL_NUM + LIB_CHASSIS_TORQUE_ALLOC_MAX_RUDDERS, /* 以下为静态容量，实际下标由 Init 确定 */
    LTA_VAR_KZ = LTA_VAR_KXY + 1,
    LTA_VAR_NUM = LTA_VAR_KZ + 1,
    LTA_MAX_EQ = LTA_VAR_KXY + 5,   /* 3 条平衡 + 2 条固定比例 + 逐轮零力 */
    LTA_MAX_INEQ = LTA_WHEEL_NUM + LTA_VAR_KXY + 5, /* 逐轮力矩盒、摩擦圆 + 功率 + 比例盒 */
};
#define LIB_CHASSIS_TORQUE_ALLOC_STAGE_NUM 3u
#define LIB_CHASSIS_TORQUE_ALLOC_VIOL_TORQUE 1u
#define LIB_CHASSIS_TORQUE_ALLOC_VIOL_FRICTION 2u
#define LIB_CHASSIS_TORQUE_ALLOC_VIOL_POWER 4u
#define LIB_CHASSIS_TORQUE_ALLOC_VIOL_OTHER 8u

/* 联合模式第二阶段结果。 */
typedef enum
{
    LTA_REDISTRIBUTION_NONE = 0,
    LTA_REDISTRIBUTION_QR = 1,
    LTA_REDISTRIBUTION_IPM = 2,
    LTA_REDISTRIBUTION_FF_ONLY = 3,
    LTA_REDISTRIBUTION_BASELINE = 4,
} LibChassisTorqueRedistribution_e;

/* 返回码（Solve 的返回值） */
typedef enum
{
    LIB_CHASSIS_TORQUE_ALLOC_OK = 0,
    LIB_CHASSIS_TORQUE_ALLOC_ERR_ARG = -1,      /* 参数/输入非法 */
    LIB_CHASSIS_TORQUE_ALLOC_ERR_NUMERIC = -2,  /* Cholesky/求解数值失败 */
    LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_NONE = 0, /* 无回退 */
    LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_STAGE1 = 1, /* stage2 失败，回退 stage1 解 */
    LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_STAGE2 = 2, /* stage3 失败，回退 stage2 解 */
    LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_ZERO = 3,   /* stage1 失败，输出零力 */
    LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_SCALED = 4,
} LibChassisTorqueAllocStatus_e;

/* 按轮选择接触模型。默认值 0 保留原舵轮模型。 */
typedef enum
{
    LTA_WHEEL_RUDDER = 0,
    LTA_WHEEL_OMNI,
    LTA_WHEEL_MECANUM,
} LibChassisTorqueWheelKind_e;

/* 配置（几何、执行器上限、求解器参数）；Init 时拷贝 */
typedef struct
{
    uint8_t wheel_count; /* 有效轮位为 [0, wheel_count)，默认等于容量 */
    LibChassisTorqueWheelKind_e wheel_kind[LTA_WHEEL_NUM];
    float mount_angle_rad[LTA_WHEEL_NUM];  /* 全向轮、麦轮的固定轮面方向 α */
    float roller_angle_rad[LTA_WHEEL_NUM]; /* 麦轮滚子角 β，沿用 lib_chassis 约定，通常为 ±π/4 */
    /* 轮子相对质心的位置 [m]，与输入 steer_angle_rad 的轮序一致 */
    float x_m[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];
    float y_m[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];
    float radius_m[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 轮地摩擦系数（标量，输入里可按 via F_N 逐轮体现差异） */
    float mu;

    /* 每轮轮端力矩上限 [N·m]；0 表示该轮不可驱动 */
    float torque_max_nm[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 固定 k 时的数值安全余量：
     * margin_i = min(k_fix_margin, k_fix_rel_margin * k_raw)，k_raw 为上一级原始解。
     * 留出内部可行点，避免下一阶段贴着边界不可行。 */
    float k_fix_margin;
    float k_fix_rel_margin;

    /* k_raw >= 1 - one_tol 时按文档约定直接固定为 1 */
    float one_tol;

    /* 内点法收敛阈值（残差与互补间隙的最大绝对值） */
    float tol;

    /* 单阶段 Newton 最大迭代次数 */
    uint16_t max_iter;

    /* stage2/3 求解失败后最多重试次数（每次降低固定 k 的余量） */
    uint8_t max_stage_retry;
    uint16_t retry_stage_max_iter;
    uint32_t solve_budget_us;
    uint64_t (*now_us)(void);
    float joint_yaw_weight;   /* 0 选择三级模式，正数选择联合模式 */
    float joint_force_weight; /* 归一化轮力二次项权重，默认 0.1 */
    float joint_target;       /* 两个比例的代价目标，默认 1.5，实际比例仍限于 [0,1] */
    uint8_t use_structured_ipm;
    uint8_t prune_redundant_torque_bounds;
    uint8_t use_sparse_residuals;
    float feedforward_power_fraction; /* 前馈允许占用的 P_avail 比例，0 禁用预限幅，启用时取 (0,1) */
} LibChassisTorqueAllocConfig_s;

/* 每拍输入 */
typedef struct
{
    /* 舵轮实时轮面方向 θ_i [rad]，固定轮忽略此项（车体系，x+ 前、y+ 左、逆时针为正） */
    float steer_angle_rad[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 逐轮法向载荷 [N]（非有限值按 0 处理） */
    float normal_force_n[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 上层广义力需求（未降额）：Fx [N], Fy [N], Mz [N·m] */
    float wrench_fx_n;
    float wrench_fy_n;
    float wrench_mz_nm;

    /* 功率模型：0 = 忽略功率约束，仅计算/输出功率诊断值 */
    uint8_t power_enable;

    /* 整车总功率上限 [W] */
    float power_limit_w;

    /* 每轮轮速 [rad/s] */
    float omega_radps[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 文档功率模型系数（逐轮给出，便于各电机分别标定） */
    float k1_w[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];
    float k2_w_per_radps2[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];
    float k3_w_per_nm2[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];
    float k4_w_per_radps[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 可选机械功率线性项 q_i [W/N]，乘 F_di；不用时置 0 */
    float k_mech_w_per_n[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 有符号轮端前馈 [N·m]，默认 0。绝对值不得超过轮端上限。 */
    float feedforward_nm[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 联合模式先用原始前馈和等权目标确定 k，再锁定 k 重分配。零初始化保持原行为。 */
    float force_weight[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM]; /* 同一轮 Fr/Ft 共用，0 等价于 1 */
    float feedforward_reduction[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM]; /* 助滑净前馈扣除比例 [0,1] */
    /* 两阶段共用的摩擦圆半径扣除比例 [0,1]。零初始化不缩小，保留原始轮载。 */
    float friction_reduction[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];
} LibChassisTorqueAllocInput_s;

/* 输出 */
typedef struct
{
    /* 最终分配（轮序由调用方决定） */
    float radial_force_n[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];
    float lateral_force_n[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM]; /* 轮面侧向接地分量，包含麦轮耦合力 */
    float wheel_torque_nm[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM]; /* 接地轮矩 R·Fr */
    /* 电机轮端 R·Fr + feedforward_scale·τ_ff·keep。redistribution 为 1/2/3 时
     * keep = 1 - feedforward_reduction，其他情况 keep = 1。 */
    float drive_torque_nm[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];
    float feedforward_scale; /* 本拍四轮前馈统一比例，与 k_xy、k_z 无关 */

    /* 最终使用的降额系数与各级原始解 */
    float k_xy;
    float k_z;
    float k_xy_raw;
    float k_z_raw;

    /* 由分配结果反算的实际广义力（用于核对） */
    float wrench_fx_n;
    float wrench_fy_n;
    float wrench_mz_nm;

    /* 功率诊断 */
    float power_w;
    float power_limit_w;
    float power_budget_w; /* P_limit - 静态/轮速项 */
    float friction_utilization[LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 状态 */
    uint8_t valid;                  /* 1 = 本拍得到了可用分配（可能来自降级） */
    uint8_t converged;              /* 1 = 快路径或所选求解模式成功且无降级 */
    uint8_t power_model_valid;      /* 1 = 功率模型输入有限且 k3>=0 */
    uint8_t power_constraint_active;/* 1 = 本拍实际启用了功率约束（含强制零力） */
    uint8_t power_budget_negative;  /* 1 = P_limit < 静态/轮速项之和 */
    uint8_t k_xy_set_to_one;        /* 1 = 触发 near-1 约定的 stage1 解 */
    uint8_t k_z_set_to_one;         /* 1 = 触发 near-1 约定的 stage2 解 */
    uint8_t radial_fixed_mask;      /* bit i = 1：径向力被固定为 0 */
    uint8_t lateral_fixed_mask;     /* bit i = 1：切向力被固定为 0 */
    uint8_t fallback;               /* LibChassisTorqueAllocStatus_e 的 fallback 值 */
    uint8_t min_norm_fast_path;     /* 1 = 基准解走 k_xy=k_z=1 的最小范数快路径 */
    uint8_t retry_count;            /* stage2/3 重试次数 */
    uint16_t iterations[LIB_CHASSIS_TORQUE_ALLOC_STAGE_NUM];
    uint8_t budget_stop_stage;
    uint8_t min_norm_violation_mask;
    uint8_t redistribution; /* LibChassisTorqueRedistribution_e，独立于基准解的 fallback */
    uint32_t ipm_us;
} LibChassisTorqueAllocOutput_s;

/* 调用方持有的完整工作区。每个底盘一个实例，初始化后仅通过接口操作。
 * 建议放入静态存储区或长生命周期的设备结构体，避免占用任务栈。 */
typedef struct
{
    LibChassisTorqueAllocConfig_s cfg;
    uint8_t inited;
    float inv_wheel_count;
    uint8_t kxy, kz;                    /* 两个比例的实际下标，kxy 也是独立力数量 */
    uint8_t solve_n;                    /* 当前阶段的 IPM 维数 */
    uint8_t lateral_col[LTA_WHEEL_NUM]; /* 舵轮侧向列，固定轮为 UINT8_MAX */
    uint8_t force_wheel[LTA_VAR_KXY];   /* 独立力列对应的轮位 */
    float radial_scale[LTA_WHEEL_NUM];  /* Fr / u，舵轮和全向轮为 1 */
    float axis_x[LTA_WHEEL_NUM];        /* u 的车体系单位方向 */
    float axis_y[LTA_WHEEL_NUM];
    uint8_t nominal_ready;
    float nominal_map[3][LTA_VAR_KXY]; /* 满秩、无固定零力时的最小范数映射。舵轮在车体系。 */

    /* 本拍模型 */
    float fric_radius_n[LTA_WHEEL_NUM];
    float fmax_n[LTA_WHEEL_NUM];     /* Init 预计算：torque_max / radius */
    float bias_n[LTA_WHEEL_NUM];     /* 本拍前馈折算的轮缘力，仅用于电机约束 */
    float feedforward_scale;
    float r_ref;                     /* Init 预计算：max hypot(x,y)，下限 1e-3 -> 1 */
    float sin_theta[LTA_WHEEL_NUM];  /* 固定轮由 Init 计算，舵轮每拍更新 */
    float cos_theta[LTA_WHEEL_NUM];
    float lateral_ratio[LTA_WHEEL_NUM]; /* 麦轮 Ft/Fr = -cot(β)，其余轮为 0 */
    float f0_n;
    float power_budget_w;
    float power_rhs_w;               /* 扣除前馈常数项后可为负，制动仍可能满足功率 */
    float power_rhs_normalized;
    float power_p[LTA_WHEEL_NUM]; /* power_p 和 power_q 已换元到 u */
    float power_q[LTA_WHEEL_NUM];
    float power_c;
    float power_d;
    uint8_t power_model_valid;
    uint8_t power_active;
    uint8_t power_budget_negative;
    uint8_t radial_fixed[LTA_WHEEL_NUM];
    uint8_t lateral_fixed[LTA_WHEEL_NUM];

    /* 等式约束：A/秩基按阶段预计算一次；重试只更新 b。 */
    uint8_t eq_num;       /* 选出的独立行数（秩） */
    uint8_t eq_row_count; /* 降秩前的原始行数 */
    uint8_t eq_kind[LTA_MAX_EQ];
    float eq_alpha[LTA_MAX_EQ][LTA_VAR_NUM]; /* 被丢弃行对选出行的系数 */
    float eq_a[LTA_MAX_EQ][LTA_VAR_NUM];
    float eq_b[LTA_MAX_EQ];
    float eq_basis[LTA_VAR_NUM][LTA_VAR_NUM];
    float eq_rmat[LTA_VAR_NUM][LTA_VAR_NUM];

    /* 不等式约束（每次 Solve 重建一次） */
    uint8_t ineq_num;
    uint8_t ineq_type[LTA_MAX_INEQ];
    uint8_t ineq_wheel[LTA_MAX_INEQ];
    uint8_t ineq_var[LTA_MAX_INEQ];
    float ineq_a[LTA_MAX_INEQ];
    float ineq_b[LTA_MAX_INEQ];

    /* 通用 IPM 求解器实例；底盘模型系数与公共接口仍为 float。 */
    LibIpmWorkspace_s ipm;
    int power_row;
    lib_ipm_real_t power_step[1u + LIB_IPM_MAX_EQ];
    lib_ipm_real_t friction_gain[LTA_VAR_KXY];
    lib_ipm_real_t friction_step[LTA_WHEEL_NUM];
    lib_ipm_real_t x[LTA_VAR_NUM];
    uint8_t ipm_stage;
    uint8_t budget_stop_stage;
    uint32_t ipm_us;
    uint64_t solve_start_us;
    /* 第二次分配与基准解隔离，避免增加底盘任务的栈峰值。 */
    LibChassisTorqueAllocInput_s adjusted;
    LibChassisTorqueAllocOutput_s candidate;
    lib_ipm_real_t baseline[LTA_VAR_NUM];
} LibChassisTorqueAllocInstance_s;

/**
 * @brief 填默认求解器参数（几何/mu/torque_max 仍需调用方填写）
 */
void LibChassisTorqueAllocDefaultConfig(LibChassisTorqueAllocConfig_s *cfg);

/**
 * @brief 初始化分配器（拷贝配置到调用方实例）
 * @retval 0 成功；-1 参数非法
 */
int8_t LibChassisTorqueAllocInit(LibChassisTorqueAllocInstance_s *ws,
                                 const LibChassisTorqueAllocConfig_s *cfg);

/**
 * @brief 求解一次 SOCP 分配
 *
 * 联合模式一次求解，失败使用解析缩放或零力；三级模式内部完成：
 *   1) 按输入建立功率/摩擦半径/固定零力掩码；
 *   2) stage1 max k_xy；按 near-1/余量规则确定 k_xy_fix；
 *   3) stage2 固定 k_xy max k_z；确定 k_z_fix；
 *   4) stage3 固定两者最小力范数；失败时回退到 stage2/stage1/零力。
 *
 * @retval 0 成功（out->valid=1，是否完全收敛看 out->converged）；
 * @retval -1 输入非法/未初始化；-2 数值失败且无可用回退
 */
int8_t LibChassisTorqueAllocSolve(LibChassisTorqueAllocInstance_s *ws,
                                  const LibChassisTorqueAllocInput_s *in,
                                  LibChassisTorqueAllocOutput_s *out);

#ifdef __cplusplus
}
#endif

#endif /* __LIB_CHASSIS_TORQUE_ALLOC_H */
