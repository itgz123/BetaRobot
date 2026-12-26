/**
 * @file lib_chassis_eskf.h
 * @brief 通用底盘 6+n 维 ESKF 观测器（底盘正解 + 6 轴 IMU，n = 轮数）
 *
 * ═══════════════════ 分层定位 ═══════════════════
 *   drv（任意 6 轴 IMU）   只出原始物理量
 *   lib/lib_imu_preproc    标定 + 安装 + 杆臂 + 质量指标
 *   本模块                 6+n 维 ESKF 观测器
 *   lib/lib_chassis        轮式底盘几何/正解/逆解/力分配
 *
 * 本模块**不包含** IMU 通信、标定、预处理、底盘控制、电机驱动，也不包含 WFC
 * 支持力/摩擦圆。它直接消费：
 *   - `LibImuPreproc_Output_s`：已到目标系的 gyro/acc、valid、tilt_meas_ok、r_inflate；
 *   - `LibChassisState_s`：各轮当前舵角与轮侧角速度；
 *   - 每轮有效位 `wheel_valid[]`。
 * 轮子几何/种类（全向/麦轮/舵轮）与轮半径由 `LibChassisConfig_s` 提供，行约束、
 * 正解与加速度门控全部按该配置生成，因此同一套代码可复用于不同 n、不同轮型。
 *
 * ═══════════════════ 状态 ═══════════════════
 * 名义状态：
 *   q       机体系→世界系四元数
 *   vx, vy  机体系速度 (m/s)
 *   w       机体系 z 轴角速度 (rad/s，即 yaw_v)
 *   c[0..n-1] 每轮打滑置信度 ∈ [0,1]
 * 误差状态（n_state = 6 + n）：
 *   δx = [δθ(3), δvx, δvy, δw, δc(0..n-1)]
 *   q_true = q_nom ⊗ Exp(δθ)（δθ 在机体系、右乘）
 *   v_true = v_nom + δv；w_true = w_nom + δw；c_true = c_nom + δc
 * 陀螺零偏不在本模块估计（沿用 lib_imu_preproc 的标定）。
 *
 * ═══════════════════ 传播 ═══════════════════
 *   q ← q ⊗ Δq((gyro_x, gyro_y, w)·dt)
 *   v ← v + (acc - g·u - ω×v)·dt，u = R(q)ᵀ·ẑ
 *   w ← w（随机游走）
 *   c_i ← 1 - (1 - c_i)·exp(-dt/τ_rec)（无打滑证据时缓慢回 1）
 *   gyro_z 作为 w 的量测，而不是直接积分，避免与状态 w 重复。
 * 这里与当前 app 的 10 维 ESKF 相同：姿态偏航率用状态 w，gyro x/y 直接进 q；w 由
 * gyro z 量测修正。
 *
 * ═══════════════════ 量测 ═══════════════════
 * 行布局（总 m = 3 重力 + (n + n_rudder) 轮速约束 + 1 gyro w + n 置信度）：
 *   0..2                         归一化重力方向（3 行，rank 2；tilt_meas_ok 且门控关闭）
 *   3..3+row_num-1               轮速约束行（与 LibChassisForward 同一个 J；逐轮
 *                                先驱动行，舵轮再追加侧向行）
 *   3+row_num                     gyro_z → w
 *   3+row_num+1 .. 3+row_num+n   每轮置信度伪量测
 *   row_num = n + n_rudder，m = 4 + 2n + n_rudder。
 * 无效轮的行用 H=0 + R=1 屏蔽（不能用 1e6；混合量级会让 float32 的 S 病态）。
 * 固定轮（全向/麦轮）只有驱动行；舵轮多一条"轮面不侧滑"的侧向行。每轮置信度
 * 残差在固定轮上用驱动残差，在舵轮上用 hypot(驱动, 侧向)。
 *
 * ═══════════════════ 正解 / 加速度门控 ═══════════════════
 * 每拍用**有效轮**行做最小二乘正解 (JᵀJ)ξ = Jᵀs（s=驱动行 R·ω、侧向行 0）。
 * 因此某个轮缺反馈时，正解/门控仍可用其余轮，不会像"四轮等权正解"那样被无效轮
 * 拖偏；有效行不足或 JᵀJ 奇异时 `fwd_valid=0`，门控关闭。
 * 门控用该有效轮正解的速度差分算车体加速度（水平门限迟滞），决定是否冻结重力
 * 方向量测。它只影响重力行，不影响轮速行。
 *
 * ═══════════════════ 置信度 ═══════════════════
 * 每轮：
 *   res_i = 驱动残差（固定轮）或 hypot(驱动残差, 侧向残差)（舵轮）
 *   z_ci = 1 - clamp((res_i - lo)/(hi - lo), 0, 1)，低速（< min_speed）时 z_ci=1
 * c 是 ESKF 状态，由伪量测平滑；同一拍轮速行用传播后的 c（下限 conf_floor）加权
 * R = R0 / max(c, conf_floor)。
 * 注意：无效轮不接置信度量测，内部 c 会按过程恢复回到 1；但**输出 `conf[]` 对
 * 无效轮强制为 0**，这样下游 `Fn_dynamic = Fn_static × conf` 不会把掉线轮当成满
 * 附着。`wheel_valid[]` 仍同时输出，便于诊断；恢复有效后内部 c 连续，输出跟着恢复。
 *
 * ═══════════════════ 静态 / 动态支持力 ═══════════════════
 * 静态支持力 `Fn_static` **由调用方直接传入**（例如 4 个称重传感器），本 lib 不计算
 * 法向力模型，也不包含 WFC。输入 `fn_static[n]` + `fn_static_valid`；输出：
 *   `fn_dynamic[i] = fn_static[i] * conf[i]`（无效轮 conf=0 -> 动态 0）。
 * 这是纯乘法，不在 lib 内做载荷转移/摩擦圆；`support_valid` 表示本拍输入有效。
 *
 * ═══════════════════ 使用方式 ═══════════════════
 * @code
 *     // 1) 选轮子配置：n 轮、每轮几何/种类（可直接用 lib_chassis 的类型）
 *     LibChassisConfig_s chassis = {...};
 *     LibChassisEskfConfig_s cfg = {...};
 *     cfg.chassis = chassis;
 *     cfg.gravity_mps2 = 9.80665f;
 *
 *     // 2) 静态实例：WHEELS / RUDDERS 是编译期常量（例如 4 / 4）
 *     LIB_CHASSIS_ESKF_INSTANCE_DEF(g_chassis_eskf, 4, 4);
 *     LibChassisEskfInit(&g_chassis_eskf, &cfg);
 *
 *     // 3) 每拍：raw IMU → LibImuPreprocUpdate → 本模块
 *     LibImuPreproc_Output_s imu;
 *     LibImuPreprocUpdate(&imu_pre, &raw, &imu);
 *     LibChassisState_s wheel = {...};
 *     uint8_t valid[4] = {1,1,1,1};
 *     float fn_static[4] = {34.0f, 34.0f, 33.0f, 35.0f}; // 4 个称的实测值
 *     LibChassisEskfInput_s in = {
 *         .imu = &imu, .chassis_state = &wheel, .wheel_valid = valid,
 *         .fn_static = fn_static, .fn_static_valid = 1u,
 *     };
 *     LibChassisEskfUpdate(&g_chassis_eskf, &in, dt_s);
 *     LibChassisEskfData_s out = LibChassisEskfGetData(&g_chassis_eskf);
 * @endcode
 *
 * ═══════════════════ 与 app 当前实现的关系 ═══════════════════
 * 本模块是 app/all_rudder_chassis/appdrvlib/appdrvlib_chassis_eskf 中 10 维 ESKF
 * 的通用化提取：状态/传播/量测/置信度/门控算法保持一致，但：
 *   - 轮数 n 可变（1..LIB_CHASSIS_MAX_WHEEL），轮型由 LibChassisConfig_s 决定；
 *   - 轮速约束行/侧向行由 lib_chassis 的 J 行生成，不再把"四舵轮"写死；
 *   - 输入直接是 lib_imu_preproc 的输出，不依赖具体 IMU 驱动或 lib_imu_eskf；
 *   - 正解/门控用有效轮，而不是四轮等权；
 *   - 不含 WFC/法向力计算模型；静态支持力由调用方传入，本模块只做
 *     `Fn_dynamic = Fn_static × conf`。
 */

#ifndef __LIB_CHASSIS_ESKF_H
#define __LIB_CHASSIS_ESKF_H

#include <stdint.h>

#include "lib_chassis.h"
#include "lib_imu_preproc.h"
#include "lib_eskf.h"
#include "lib_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================
 *              维度 / 索引
 *============================================*/
/** 最大轮数（沿用 lib_chassis 的 8 轮上限）。 */
#define LIB_CHASSIS_ESKF_MAX_WHEEL LIB_CHASSIS_MAX_WHEEL
/** 最大误差态维数：6 + n。 */
#define LIB_CHASSIS_ESKF_MAX_STATE (6 + LIB_CHASSIS_ESKF_MAX_WHEEL)
/** 最大量测行数：3 重力 + 2n 轮速(按每轮最多舵轮两行) + 1 gyro + n 置信度。 */
#define LIB_CHASSIS_ESKF_MAX_MEAS (4 + 2 * LIB_CHASSIS_ESKF_MAX_WHEEL + LIB_CHASSIS_ESKF_MAX_WHEEL)

/** 给定 n 轮时的状态维数。 */
#define LIB_CHASSIS_ESKF_STATE_NUM(wheels) (6 + (wheels))
/** 给定 n 轮、n_rudder 个舵轮时的量测维数。 */
#define LIB_CHASSIS_ESKF_MEAS_NUM(wheels, rudders) (4 + 2 * (wheels) + (rudders))
/** 轮速约束行数 = n + n_rudder。 */
#define LIB_CHASSIS_ESKF_ROW_NUM(wheels, rudders) ((wheels) + (rudders))
/** gyro_z→w 在量测向量中的行号。 */
#define LIB_CHASSIS_ESKF_ROW_GYRO(wheels, rudders) (3 + LIB_CHASSIS_ESKF_ROW_NUM(wheels, rudders))
/** 置信度伪量测的起始行号。 */
#define LIB_CHASSIS_ESKF_ROW_CONF(wheels, rudders) (4 + LIB_CHASSIS_ESKF_ROW_NUM(wheels, rudders))

/* 误差状态索引（n 轮时有效范围 0..5+n-1） */
typedef enum : uint8_t
{
    LIB_CHASSIS_ESKF_IDX_THETA_X = 0, /* δθ_x（机体系） */
    LIB_CHASSIS_ESKF_IDX_THETA_Y = 1,
    LIB_CHASSIS_ESKF_IDX_THETA_Z = 2,
    LIB_CHASSIS_ESKF_IDX_VX = 3, /* δvx（机体系） */
    LIB_CHASSIS_ESKF_IDX_VY = 4,
    LIB_CHASSIS_ESKF_IDX_W = 5, /* δw */
    LIB_CHASSIS_ESKF_IDX_C_BASE = 6, /* δc[0] 的起始索引 */
} LibChassisEskfStateIdx_e;

#define LIB_CHASSIS_ESKF_IDX_C(i) (LIB_CHASSIS_ESKF_IDX_C_BASE + (i))

/*============================================
 *              配置
 *============================================*/
typedef struct
{
    /** 底盘几何/轮数/轮型/每轮半径。Init 会校验并拷贝；n 必须 1..MAX。 */
    LibChassisConfig_s chassis;

    /** 重力加速度 m/s²（平地 9.80665）。 */
    float gravity_mps2;

    /* ---- ESKF 噪声（<=0 用 DefaultConfig 缺省） ---- */
    float q_att; /* 姿态过程噪声 rad²/s */
    float q_v;   /* 速度过程噪声 (m/s)²/s */
    float q_w;   /* 偏航角速度过程噪声 (rad/s)²/s */
    float q_c;   /* 置信度过程噪声 1/s */

    float r_acc; /* 重力方向量测噪声 rad² */
    float r_wheel_drive;   /* 驱动行基础方差 m²；R=R0/max(c,floor) */
    float r_wheel_lateral; /* 侧向行基础方差 m²；R=R0/max(c,floor) */
    float r_gyro_w;        /* gyro_z→w 量测方差 (rad/s)² */
    float r_conf;          /* 置信度伪量测方差 1 */

    /* ---- 初始协方差（播种后 P0） ---- */
    float p0_att;
    float p0_v;
    float p0_w;
    float p0_c;

    /* ---- 置信度映射 / 恢复 ---- */
    float slip_res_lo_mps;
    float slip_res_hi_mps;
    float slip_min_speed_mps;
    float conf_floor;
    float conf_tau_recovery_s;

    /* ---- 加速度输出 / 重力门控 ---- */
    float acc_scale;
    float acc_lpf_rc_s;
    float acc_gate_on_mps2;
    float acc_gate_off_mps2;
} LibChassisEskfConfig_s;

/*============================================
 *              输入
 *============================================*/
typedef struct
{
    /** lib_imu_preproc 的输出（目标系 gyro/acc + 质量指标）。必须非 NULL。 */
    const LibImuPreproc_Output_s *imu;

    /** 当前轮反馈（舵角 + 轮侧角速度）。必须非 NULL。 */
    const LibChassisState_s *chassis_state;

    /**
     * 每轮有效位数组（长度 chassis.num）。NULL = 全部有效。
     * 置 0 时该轮的量测行、正解行、置信度伪量测全部屏蔽；其 c 不接量测，
     * 会按过程恢复回到 1（下游使用动态支持力时必须结合本数组）。
     */
    const uint8_t *wheel_valid;

    /**
     * 各轮测得的静态支持力（长度 chassis.num）；NULL = 本拍没有测量值。
     * 这不是模型计算的量：app 直接传入 4 个称重（或其它来源）的 Fn_static。
     * `fn_static_valid=1` 且指针非 NULL 时才使用。本 lib 只做
     * `fn_dynamic[i] = fn_static[i] * conf[i]`（无效轮 conf=0）。
     */
    const float *fn_static;
    uint8_t fn_static_valid;

    /** 首次播种用姿态（可不用；不用时由 acc 方向播种）。 */
    uint8_t has_q_seed;
    quaternion_t q_seed;
} LibChassisEskfInput_s;

/*============================================
 *              输出
 *============================================*/
typedef struct
{
    /* ---- 6+n 维名义状态 ---- */
    quaternion_t quat; /* 机体系→世界系 */
    euler_t euler;     /* 标准 ZYX：roll/pitch/yaw rad */
    float vx;          /* 机体系 m/s */
    float vy;
    float w;           /* 机体系 z 轴角速度 rad/s（yaw_v） */
    float conf[LIB_CHASSIS_ESKF_MAX_WHEEL]; /* 打滑置信度 0..1，按轮序；无效轮输出 0 */

    /* ---- 支持力（静态值是输入，动态值只是乘以 conf） ---- */
    float fn_static[LIB_CHASSIS_ESKF_MAX_WHEEL];  /* 本拍输入的各轮静态支持力 N */
    float fn_dynamic[LIB_CHASSIS_ESKF_MAX_WHEEL]; /* = fn_static * conf */
    uint8_t support_valid;                        /* 1 = 本拍 fn_static 输入有效 */

    /* ---- 本拍量测/残差 ---- */
    float residual_long[LIB_CHASSIS_ESKF_MAX_WHEEL]; /* 驱动残差 m/s（本拍更新前） */
    float residual_lat[LIB_CHASSIS_ESKF_MAX_WHEEL];  /* 侧向残差 m/s（固定轮为 0） */
    float slip_mag[LIB_CHASSIS_ESKF_MAX_WHEEL];      /* 置信度映射用残差模 m/s */
    float z_conf[LIB_CHASSIS_ESKF_MAX_WHEEL];        /* 软映射置信度伪量测 0..1 */

    /* ---- 派生量 ---- */
    float acc_filt[3]; /* 重力补偿 + 低通后的机体系加速度 m/s² */
    float p_diag[LIB_CHASSIS_ESKF_MAX_STATE]; /* 误差态 P 对角（前 state_num 个） */

    /* ---- 有效轮正解（用于门控/对照，不是控制正解） ---- */
    float fwd_vx;
    float fwd_vy;
    float fwd_w;
    uint8_t fwd_valid; /* 1 = 有效轮正解 JᵀJ 可解 */

    /* ---- 状态位 ---- */
    uint8_t valid;       /* 1 = 已播种且本拍完成更新 */
    uint8_t seeded;      /* 1 = 已完成播种 */
    uint8_t update_ok;   /* 1 = 本拍 ESKF Update+Inject 成功 */
    uint8_t acc_gate_on; /* 1 = 本拍加速度门控冻结重力更新 */
    uint8_t tilt_meas_ok;/* 1 = 本拍预处理允许重力方向量测 */
    uint8_t wheel_valid[LIB_CHASSIS_ESKF_MAX_WHEEL]; /* 本拍实际使用的有效位 */
    uint8_t wheel_num;   /* n */
    uint8_t row_num;     /* n + n_rudder */
    uint8_t state_num;   /* 6 + n */
    uint8_t meas_num;    /* 4 + 2n + n_rudder */

    float r_inflate; /* 本拍使用的预处理量测放大倍数 */
    float dt_s;      /* 本拍积分步长 s */
} LibChassisEskfData_s;

/*============================================
 *              实例
 *============================================*/
typedef struct LibChassisEskfInstance
{
    EskfInstance *eskf; /* 由 LIB_CHASSIS_ESKF_INSTANCE_DEF 绑定 */
    LibChassisEskfConfig_s cfg;
    LibChassisInstance_s chassis; /* 本实例自己的 lib_chassis 内核（J 行/几何） */
    LibChassisEskfData_s data;

    /* 本拍输入快照（量测回调读取） */
    LibImuPreproc_Output_s imu;
    LibChassisState_s chassis_state;
    uint8_t wheel_valid[LIB_CHASSIS_ESKF_MAX_WHEEL];

    /* 名义状态 */
    quaternion_t quat;
    float vx;
    float vy;
    float w;
    float conf[LIB_CHASSIS_ESKF_MAX_WHEEL];

    /* 每拍预计算量（measure 回调与输出共用） */
    float h_drive[LIB_CHASSIS_ESKF_MAX_WHEEL];
    float h_lat[LIB_CHASSIS_ESKF_MAX_WHEEL];
    float residual_long[LIB_CHASSIS_ESKF_MAX_WHEEL];
    float residual_lat[LIB_CHASSIS_ESKF_MAX_WHEEL];
    float slip_mag[LIB_CHASSIS_ESKF_MAX_WHEEL];
    float z_conf[LIB_CHASSIS_ESKF_MAX_WHEEL];
    float conf_measure_r[LIB_CHASSIS_ESKF_MAX_WHEEL];

    /* 有效轮正解 / 加速度门控状态 */
    float fwd_vx;
    float fwd_vy;
    float fwd_w;
    uint8_t fwd_valid;
    float acc_filt[3];
    float gate_ax_lpf;
    float gate_ay_lpf;
    uint8_t gate_on;
    uint8_t gate_primed;
    float fwd_prev_vx;
    float fwd_prev_vy;
    uint8_t fwd_prev_valid;
    uint8_t acc_filt_primed;

    /* 运行时维度 */
    uint8_t wheel_num;
    uint8_t rudder_num;
    uint8_t row_num;
    uint8_t state_num;
    uint8_t meas_num;
    uint8_t has_lateral[LIB_CHASSIS_ESKF_MAX_WHEEL];

    uint8_t seeded;
    uint8_t initialized;
} LibChassisEskfInstance_s;

/*============================================
 *              实例声明宏
 *============================================*/
/**
 * @brief 按实际轮数/舵轮数静态分配 ESKF 与实例
 * @param name 实例名
 * @param wheels 轮数 n（编译期常量）
 * @param rudders 舵轮数（0..n，编译期常量）
 * @note 例如 `LIB_CHASSIS_ESKF_INSTANCE_DEF(g_chassis_eskf, 4, 4);`
 * @note `wheels`/`rudders` 必须与 Init 时传入的 chassis 配置一致；不一致时 Init 会
 *       因 `eskf->n_max/m_max` 不足而返回错误。
 */
#define LIB_CHASSIS_ESKF_INSTANCE_DEF(name, wheels, rudders)                                                                                                   \
    ESKF_INSTANCE_DEF(name##_eskf, LIB_CHASSIS_ESKF_STATE_NUM(wheels), LIB_CHASSIS_ESKF_MEAS_NUM(wheels, rudders), 0);                                           \
    static LibChassisEskfInstance_s name = {.eskf = &name##_eskf}

/**
 * @brief 最大尺寸实例（8 轮全舵轮，状态 14、量测 28）
 * @note 不关心具体轮数时可用；Init 仍按实际 chassis 配置的 n/n_rudder 运行。
 */
#define LIB_CHASSIS_ESKF_INSTANCE_DEF_MAX(name)                                                                                                                 \
    ESKF_INSTANCE_DEF(name##_eskf, LIB_CHASSIS_ESKF_MAX_STATE, LIB_CHASSIS_ESKF_MAX_MEAS, 0);                                                                   \
    static LibChassisEskfInstance_s name = {.eskf = &name##_eskf}

/*============================================
 *              公开接口
 *============================================*/
/** 填缺省噪声/门限/重力（chassis 清零；调用者必须填 chassis）。 */
void LibChassisEskfDefaultConfig(LibChassisEskfConfig_s *cfg);

/**
 * @brief 初始化/配置
 * @return 0 成功；-1 参数非法（inst/eskf/几何/维度/ESKF 初始化失败）
 * @note 会拷贝 chassis 配置、初始化自己的 lib_chassis 内核，清空状态与 ESKF。
 *       维度会按 chassis 的 n 与舵轮数检查 `eskf->n_max/m_max`。
 */
int8_t LibChassisEskfInit(LibChassisEskfInstance_s *inst, const LibChassisEskfConfig_s *cfg);

/** 清空滤波器（保留配置），下次有效 IMU 到来时重新播种。 */
void LibChassisEskfReset(LibChassisEskfInstance_s *inst);

/**
 * @brief 每拍更新（建议与底盘控制/IMU 预处理同频）
 * @param inst 实例
 * @param in   本拍 preproc 输出 + 轮反馈 + 有效位
 * @param dt_s 本拍时间步长 [s]
 * @note 纯计算，不读硬件、不驱动电机。IMU/轮反馈无效时保留名义状态并返回。
 * @note 本函数每次调用都会做预测、量测、注入；调用者负责保证 dt_s 与数据更新率
 *       一致。输入 `imu->fresh` 不参与门控（同 app 当前 500Hz 用法）。
 */
void LibChassisEskfUpdate(LibChassisEskfInstance_s *inst, const LibChassisEskfInput_s *in, float dt_s);

/** 取本拍输出（按值拷贝，适合作 VOFA/日志/调试；不阻塞 ISR）。 */
LibChassisEskfData_s LibChassisEskfGetData(const LibChassisEskfInstance_s *inst);

#ifdef __cplusplus
}
#endif

#endif /* __LIB_CHASSIS_ESKF_H */
