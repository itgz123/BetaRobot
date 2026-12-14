/**
 * @file lib_imu_preproc.h
 * @brief IMU 预处理：传感器系标定 → 目标系安装矩阵 + 杆臂补偿 → 质量指标
 *
 * ═══════════════════ 分层定位 ═══════════════════
 *   drv_bmi088      : 只做通信（寄存器/初始化/物理量换算/时间戳/温度）
 *   本模块          : ① 标定 → ② 安装矩阵 + 杆臂 → ③ 质量指标，自包含
 *   下游（app）     : ESKF / 记录回放 —— 谁用谁接
 *
 * 本模块**不含任何姿态解算、不含任何 drv 依赖**：输入输出全是 float/uint8，
 * 因此可以在 PC 上用录好的 CSV 原样回放（见 tools/test_imu_preproc.c）。
 * 旧 drvlib_bmi088_kalman 曾把通信、标定、门限、KF、yaw 积分、VOFA 焊在一个
 * 函数里，换算法就得整块重写；本模块只负责"把一条样本整理成下游能直接用的
 * 形式"，换算法只换下游（当前下游是 drvlib_bmi088_kalman_eskf）。
 *
 * ═══════════════════ 为什么 ② 的数学也在这里 ═══════════════════
 * R_{T←I} 的构造与校验、α 差分/限幅/低通、杆臂补偿原先在 lib_imu_transform，
 * 现已**全部集成到本模块**（数学与校验逐条照搬，只换了名字与归属）：预处理链
 * 不再依赖任何其它 IMU 模块，只依赖 lib_math。
 * 这样以后要拆要合、要改成四元数参与，都只动这一处。
 *
 * ═══════════════════ 三步顺序（不可交换） ═══════════════════
 * ① 标定   零偏(+温漂) → 非正交 → 尺度      传感器系，逐样本
 * ② 安装   R·ω → 差分出 α → R·a − α×r − ω×(ω×r)   目标系，逐样本
 * ③ 质量   |a| 与 g 的偏离 → tilt_meas_ok / r_inflate   目标系，只出指标
 *
 * 为什么必须是这个顺序：
 * - ① 最前：标定量是"每轴对传感器本身"定义的（scale/misalign 不是旋转不变量），
 *   温补也是传感器系逐轴；且 ② 里的 α 是对 ω 求导，零偏没扣干净时温漂的阶跃会在
 *   差分里变成 α 的脉冲，再乘杆臂打进加速度计。
 * - ② 其次，且 R 在杆臂之前：α 在目标系差分得到、r 也在目标系，一次算完；
 *   反过来要把 r 转回传感器系、算完两项再转回来，多两次矩阵乘且极易错符号。
 * - ③ 最后：阈值（|a|−g、后面的轮速一致性）语义都是目标系的。放在杆臂补偿之前，
 *   高速偏航时离心项会先被当成"加速度污染"而误杀好帧。
 *
 * ⚠ ③ 只出指标、**不改数据、不丢帧**。器件级数值非法（NaN/Inf、dt<0）才置
 *   valid=0。原因：两条下游对加速度计的用法是相反的 ——
 *   LKF 里 acc 只是量测（污染了就跳过这一帧）；ESKF 里 acc 是**预测输入**
 *   （跳掉等于停止推算）。所以"要不要跳过"必须由消费者结合自己的外部信息
 *   （轮速正解、控制指令、新息）来判，不能由共享的预处理替它决定。
 *
 * ═══════════════════ 坐标与符号约定 ═══════════════════
 * - R = R_{T←I}，v_T = R·v_I；由三列组成，第 1~3 列分别是 IMU 的 x/y/z 轴在
 *   目标系中的单位方向。
 * - pos = r = p_IMU − p_O，目标系下 IMU 原点相对目标原点的位置 (m)。
 * - ω_T = R·ω_I
 * - α 流程（顺序不可交换）：先旋转 → 差分 → 逐轴限幅 → 一阶低通 k = dt/(rc+dt)
 * - a_T = R·a_I − α×r − ω_T×(ω_T×r)（比力与惯性加速度的杆臂项相同，故无需扣重力）
 *
 * ═══════════════════ 输出契约 ═══════════════════
 * - gyro/acc 都是**目标系**：gyro 已扣零偏/尺度/温漂、acc 已杆臂补偿。
 * - acc 是**比力**（specific force，含重力），不是线加速度。扣重力需要姿态，
 *   而姿态是下游的输出 —— 在预处理里扣会形成循环依赖。
 * - acc **不做低通**：LKF 路径的"低通"应该由 KF 本身 + r_inflate 完成；
 *   ESKF 路径给预测输入加低通等于凭空加滞后。
 * - dt 由调用方从陀螺时间戳差出来（秒），dt==0 表示本拍没有新样本：α 保持上次值、
 *   fresh=0，但输出照常重发当前样本（任务比 ODR 快时必然出现，属正常）。
 * - dt > cfg.dt_max 会被钳位（任务被拖长时防 α 差分爆掉），输出 dt 是**钳位后**
 *   的值，即"本帧实际用了多少时间"。
 * - 温度不可用（输入 NAN）时按 ΔT=0 处理，即先按标定值原样生效；首次拿到有效
 *   温度直接装载滤波器（不从 0 冷启动，否则会产生一段假 ΔT 阶跃）。
 * - valid=0 只影响输出标志，数值链路照常跑（含 α 差分）。若调用方知道样本是脏的
 *   （SPI 读回旧值 / 半帧），应传 dt=0，让 α 差分状态停在上一帧。
 *
 * ═══════════════════ 编译开关 ═══════════════════
 *   固件在 app_cfg.h 定义 LIB_IMU_PREPROC_USED；
 *   PC 单测用 -DLIB_IMU_PREPROC_USED -DLIB_IMU_PREPROC_STANDALONE
 *   （同时要 -DLIB_MATH_TRIG_LUT_STANDALONE，因为 lib_math 伞形头会拉 app_cfg.h）。
 *
 * ═══════════════════ 使用示例 ═══════════════════
 * @code
 *     // PC 端标定结果，写死进固件（static const → .rodata）
 *     static const LibImuCalib_s s_imu_calib = {
 *         .gyro = { .bias = {0.00089f, -0.00011f, 0.00169f} },
 *         .temp_ref = 25.0f,
 *     };
 *
 *     LibImuPreproc_Config_s cfg = {
 *         .calib = &s_imu_calib,                       // NULL = 完全不修正
 *         .mount = {
 *             .pos    = {.x = CHASSIS_IMU_POS_X, ...}, // 杆臂 r = p_IMU - p_O
 *             .x_axis = {CHASSIS_IMU_X_AXIS_X, ...},   // IMU x 轴在目标系的方向
 *             .y_axis = {CHASSIS_IMU_Y_AXIS_X, ...},
 *             .z_axis = {CHASSIS_IMU_Z_AXIS_X, ...},
 *         },
 *     };
 *     LibImuPreprocInit(&s_pre, &cfg);
 *
 *     // 周期任务里（dt 来自陀螺时间戳差分，任务抖动不影响）
 *     LibImuPreproc_Input_s in = {
 *         .gyro_raw = {raw[0], raw[1], raw[2]},        // drv 未补偿的物理量
 *         .acc_raw  = {acc[0], acc[1], acc[2]},
 *         .temp     = BMI088GetTemperature(imu),
 *         .dt       = dt,
 *         .valid    = 1u,
 *     };
 *     LibImuPreproc_Output_s out;
 *     if (LibImuPreprocUpdate(&s_pre, &in, &out) == LIB_IMU_PREPROC_OK && out.valid != 0u) {
 *         if (out.tilt_meas_ok != 0u) { 用 out.acc 做倾角量测，R 乘 out.r_inflate }
 *         用 out.gyro 做预测 / 积分
 *     }
 * @endcode
 *
 * ═══════════════════ 适用域与已知取舍 ═══════════════════
 * - IMU 与目标系必须刚性固定（R 不随时间变化）；有相对运动时本模块不含附加项。
 * - α 来自相邻两帧陀螺差分，**对噪声敏感**：默认不做低通（mount.alpha_lpf_rc 由
 *   调用方给，0 = 不滤波；alpha_limit 同理，0 = 不限幅）。
 * - acc 与陀螺是两条采样流：本模块按**同一拍**处理（dt 由陀螺给）。若下游对
 *   亚毫秒的时间对齐敏感（大角加速度 + 大杆臂），应由调用方用 drv 的
 *   BMI088_READ_INTERP 先把两流对齐再喂进来。
 * - 量程/饱和/在线状态属于器件语义（要器件量程枚举），本模块不判：由调用方
 *   把 drv 的在线状态折进 in.valid，本模块只做数值合法性（NaN/Inf、dt）。
 * - 本模块不估计任何零偏：bias 全部来自 PC 离线标定；"标定之后的残差"由下游
 *   KF 的零偏状态估（那是估计器的事，不是预处理的事）。
 */

#ifndef __LIB_IMU_PREPROC_H
#define __LIB_IMU_PREPROC_H

#include <stdint.h>

#include "lib_imu_calib.h"
#include "lib_math.h" /* vector3_t / matrix3_t / Lib_Math_* */

/*============================ 缺省值 ============================*/
/* 本模块的缺省值都是 #ifndef 可覆盖的：在 app_cfg.h（或任何先于本头文件包含的
 * 头文件、编译选项 -D）里定义同名宏即可覆盖，不必改库源码。
 * ⚠ 覆盖值要带类型后缀（如 4.0f 而不是 4），否则会在 float 表达式里走 double 运算。 */

/* 温度低通系数 (0,1]：≈0.01 @500Hz ≈ 0.2s，只留分钟级的温漂。
 * Config 里填 0 视为未填、用本值；温度系数全 0 时本项无影响。
 * ⚠ 低通按**调用节拍**推进（不是按 dt），与旧模块一致：任务频率变了要重算本值，
 *   否则时间常数会跟着节拍一起变。 */
#ifndef LIB_IMU_PREPROC_DEF_TEMP_LPF_ALPHA
#define LIB_IMU_PREPROC_DEF_TEMP_LPF_ALPHA 0.01f
#endif // !LIB_IMU_PREPROC_DEF_TEMP_LPF_ALPHA

/* 标准重力加速度 (m/s²)：|acc| 与倾角判据的参考值 */
#ifndef LIB_IMU_PREPROC_DEF_G
#define LIB_IMU_PREPROC_DEF_G 9.80665f
#endif // !LIB_IMU_PREPROC_DEF_G

/* |acc| 偏离 g 的门限 (m/s²)：超过即 tilt_meas_ok=0（"这帧不能当重力参考"）。
 * 缺省与旧 LKF 的 BMI088_KALMAN_ACC_REJECT 一致（3.0 m/s²），
 * 于是从旧模块迁过来时行为可以逐帧对齐。 */
#ifndef LIB_IMU_PREPROC_DEF_ACC_GATE_TOL
#define LIB_IMU_PREPROC_DEF_ACC_GATE_TOL 3.0f
#endif // !LIB_IMU_PREPROC_DEF_ACC_GATE_TOL

/* r_inflate 随偏离程度连续放大的最大倍数（实际放大 1+该值 倍）：
 * 越不像"只剩重力"就越不信它。用连续放大而不是硬性切断 —— 硬切断会让大机动
 * 期间倾角完全靠陀螺积分布漂。缺省与旧模块的 BMI088_KALMAN_R_INFLATE_MAX 一致。
 * 想彻底关掉门限效果，把 acc_gate_tol 设得远大于实际偏离即可（tilt_meas_ok
 * 恒 1、r_inflate ≈ 1）。 */
#ifndef LIB_IMU_PREPROC_DEF_R_INFLATE_MAX
#define LIB_IMU_PREPROC_DEF_R_INFLATE_MAX 10.0f
#endif // !LIB_IMU_PREPROC_DEF_R_INFLATE_MAX

/* 单步积分 dt 上限 (s)：任务被拖长时钳位，防一步跳变（α 差分尤其怕这个） */
#ifndef LIB_IMU_PREPROC_DEF_DT_MAX
#define LIB_IMU_PREPROC_DEF_DT_MAX 0.01f
#endif // !LIB_IMU_PREPROC_DEF_DT_MAX

/*============================ 状态码 ============================*/

typedef enum : int8_t
{
    LIB_IMU_PREPROC_OK = 0,
    LIB_IMU_PREPROC_ERR_ARG = -1,        /* 空指针 / 配置非法（含安装矩阵不正交）/ dt < 0 */
    LIB_IMU_PREPROC_ERR_NOT_INIT = -2,   /* 未 Init 就 Update */
    LIB_IMU_PREPROC_ERR_NOT_FINITE = -3, /* 运行时输入含 NaN/Inf，或链路算出非有限值 */
} LibImuPreproc_Status_e;

/*============================ 安装（② 的输入） ============================*/

/**
 * @brief 安装矩阵 + 杆臂配置
 *
 * @note 三轴全零视为单位阵（"不修正"）；否则各轴先归一化，再校验两两正交
 *       与右手性（det ≈ +1）。校验失败 Init 返回 ERR_ARG，不修改实例。
 * @note alpha_limit == 0 表示不限幅，alpha_lpf_rc == 0 表示不滤波。
 */
typedef struct
{
    vector3_t pos;      /* r = p_IMU − p_O，目标系 (m) */
    vector3_t x_axis;   /* IMU x 轴在目标系的单位方向 */
    vector3_t y_axis;   /* IMU y 轴在目标系的单位方向 */
    vector3_t z_axis;   /* IMU z 轴在目标系的单位方向 */
    float alpha_lpf_rc; /* 角加速度一阶低通 RC (s)；0 = 不滤波 */
    float alpha_limit;  /* 角加速度逐轴限幅 (rad/s²)；0 = 不限幅 */
} LibImuPreproc_Mount_s;

/*============================ 配置 ============================*/

/**
 * @brief 预处理配置
 *
 * @note 所有标量字段填 0 = 用 .h 里的缺省值（见上面的缺省值块）；填负数非法，
 *       Init 会返回 ERR_ARG（不会被"0 = 缺省"悄悄吞掉）。
 *       `calib` 为 NULL 等价于"完全不修正"；`mount` 三个轴全 0 等价于单位阵。
 */
typedef struct
{
    /* ---- PC 端标定结果（NULL = 完全不修正）；Init 时整份拷贝进实例 ---- */
    const LibImuCalib_s *calib;

    /* ---- 安装矩阵 + 杆臂 + α 滤波/限幅 ---- */
    LibImuPreproc_Mount_s mount;

    /* ---- 温度低通系数 (0,1]：参与温补的温度量测抖动抑制 ---- */
    float temp_lpf_alpha;

    /* ---- 质量指标（③）用 ---- */
    float acc_ref_g;      /* 重力参考 (m/s²)；0 = 缺省 9.80665 */
    float acc_gate_tol;   /* |acc| 偏离 g 的门限 (m/s²)；0 = 缺省 3.0 */
    float r_inflate_max;  /* 连续放大的最大倍数；0 = 缺省 10.0 */

    /* 角速度模长门限 (rad/s)：|ω| 超过它就把本帧 acc 判为"不是重力参考"
     * （tilt_meas_ok=0）。0 = 不启用。
     * 为什么需要：IMU 离目标系原点 r ≠ 0 时，旋转会产生离心加速度 ω×(ω×r)，
     * 它和重力同量级（ω=7.5 rad/s、r=5.7 cm 时约 3.2 m/s²）而 |acc|-g 判据
     * 可能照样放行；这时 acc 的方向已经偏了十几度，下游若拿它修姿态会把姿态
     * （连带 yaw 与零偏）带跑。杆臂补偿填准后这一项可放宽，但高速段本来也该
     * 只信陀螺，建议保留 1~2 rad/s 的门限。 */
    float gyro_gate;

    /* ---- 单步 dt 上限 (s)；0 = 缺省 0.01 ---- */
    float dt_max;
} LibImuPreproc_Config_s;

/*============================ 输入 ============================*/

/**
 * @brief 一帧原始样本（drv 层输出，传感器系、未补偿）
 *
 * @note 本结构与下游估计器的输入刻意分开：这边是"标定前"的量，标定与安装的
 *       边界因此是显式的。
 */
typedef struct
{
    float gyro_raw[LIB_IMU_AXIS_NUM]; /* 陀螺原始角速度 (rad/s)，传感器系 */
    float acc_raw[LIB_IMU_AXIS_NUM];  /* 加速度计原始比力 (m/s²)，传感器系 */
    float temp;                       /* 温度 (℃)；NAN = 本帧没有（按 ΔT=0 处理） */
    float dt;                         /* 新样本间隔 (s)；0 = 无新陀螺样本，>0 = 有新样本 */
    uint8_t valid;                    /* 1 = drv 认为本帧可信（在线状态由调用方折进来） */
} LibImuPreproc_Input_s;

/*============================ 输出 ============================*/

/**
 * @brief 预处理结果（目标系，可直接喂给下游估计器）
 *
 * @note acc 是**比力**，未扣重力、未低通 —— 见头注释"输出契约"。
 * @note 出错时本结构全 0、valid=0、temp_filt=NAN。
 */
typedef struct
{
    float gyro[LIB_IMU_AXIS_NUM];      /* 目标系角速度 (rad/s)，已扣零偏/尺度/温漂 */
    float acc[LIB_IMU_AXIS_NUM];       /* 目标系比力 (m/s²)，已杆臂补偿到目标原点 */
    float alpha[LIB_IMU_AXIS_NUM];     /* 目标系角加速度 (rad/s²)，已限幅+低通 */

    /* ① 之后的传感器系值（已标定、**未换帧**）：只给日志/标定脚本/VOFA 用。
     * ⚠ 估计器请用上面的目标系量；这一对存在是因为标定量（bias/scale/misalign）
     *   与 PC 端标定脚本都定义在传感器系，混用两个系会把零偏写错轴。 */
    float gyro_sensor[LIB_IMU_AXIS_NUM];
    float acc_sensor[LIB_IMU_AXIS_NUM];
    float gyro_bias[LIB_IMU_AXIS_NUM]; /* 本帧生效陀螺零偏 (rad/s) = 标定值 + 温漂项 */
    float acc_bias[LIB_IMU_AXIS_NUM];  /* 本帧生效 acc 零偏 (m/s²)，同上 */

    float temp_filt; /* 参与温补的温度 (℃)；NAN = 还没有过有效温度 */

    float dt;        /* 本帧实际使用的步长 (s)，已按 dt_max 钳位；0 = 无新样本 */
    float acc_norm;  /* |acc| (m/s²) */
    float acc_dev_g; /* |acc| − g (m/s²)：给下游定自己的门限/日志 */
    float r_inflate; /* 建议量测方差放大倍数：1 = 完全可信，最大 1+r_inflate_max */

    uint8_t tilt_meas_ok; /* 1 = 本帧 acc 可当重力参考：
                           *     |acc_dev_g| < acc_gate_tol 且（启用时）|ω| < gyro_gate */
    uint8_t valid;        /* 1 = 本帧数据可用（输入有效 && 数值有限） */
    uint8_t fresh;        /* 1 = valid && dt>0：本拍真的消费到了新样本 */
} LibImuPreproc_Output_s;

/*============================ 实例 ============================*/

/**
 * @brief 预处理实例
 * @note 唯一的"状态"是三样东西：温度低通、α 差分状态、最近一次输出。
 *       姿态、零偏估计、门限策略都不在这里。
 */
typedef struct
{
    /* 标定参数（config 拷贝）*/
    LibImuCalib_Axis_s gyro_calib;
    LibImuCalib_Axis_s acc_calib;
    float temp_ref;

    /* 温度低通 */
    float temp_lpf_alpha;
    float temp_filt;
    uint8_t temp_valid; /* 0 = 还没拿到过有效温度（此时按 ΔT=0 处理） */

    /* 质量指标参数 */
    float acc_ref_g;
    float acc_gate_tol;
    float r_inflate_max;
    float dt_max;
    float gyro_gate; /* 角速度门限 (rad/s)；0 = 不启用 */

    /* ② 的数学状态：R、杆臂、α 差分/滤波 */
    matrix3_t rot;        /* R_{T←I}，由三轴构造（供外部复用，如去重力） */
    vector3_t pos;        /* 杆臂 r（目标系） */
    float alpha_lpf_rc;   /* 角加速度一阶低通 RC (s) */
    float alpha_limit;    /* 角加速度逐轴限幅 (rad/s²) */
    vector3_t gyro_prev;  /* 上一次目标系角速度 */
    vector3_t alpha_lpf;  /* 低通后的目标系角加速度 */
    uint8_t gyro_prev_valid;
    uint8_t alpha_valid;

    LibImuPreproc_Output_s out; /* 最近一次输出（Live Watch / 复位用） */
    uint8_t inited;
} LibImuPreproc_Instance_s;

/*============================ 公开接口 ============================*/

/**
 * @brief 初始化：装载标定、构造并校验安装矩阵、复位状态
 * @param inst 实例
 * @param cfg  配置
 * @return LIB_IMU_PREPROC_OK 成功；ERR_ARG 参数/配置非法
 *
 * @note 安装矩阵的三轴正交性与右手性在此校验（轴退化、不正交、det≈−1 的反射
 *       都会被拒）。Init 失败不改动实例。
 * @note 可重复调用（等价于重新配置 + 复位）。
 */
LibImuPreproc_Status_e LibImuPreprocInit(LibImuPreproc_Instance_s *inst, const LibImuPreproc_Config_s *cfg);

/**
 * @brief 复位运行期状态（保留配置）：温度低通、α 差分、最近输出
 * @param inst 实例
 */
void LibImuPreprocReset(LibImuPreproc_Instance_s *inst);

/**
 * @brief 处理一帧：① 标定 → ② 安装矩阵 + 杆臂 → ③ 质量指标
 * @param inst 实例（必须已 Init）
 * @param in   原始样本（传感器系）
 * @param out  结果（目标系 + 指标）；出错时清零
 * @return LIB_IMU_PREPROC_OK 成功；其余见 LibImuPreproc_Status_e
 *
 * @note 本函数**不修改输入的数据内容**，也不会把"被门限判坏的帧"丢掉：
 *       只在数值非法时置 valid=0。要不要用这一帧由调用方决定。
 * @note dt==0 时 α 保持上次值、fresh=0，但 acc/gyro 仍按当前样本重发。
 */
LibImuPreproc_Status_e LibImuPreprocUpdate(LibImuPreproc_Instance_s *inst, const LibImuPreproc_Input_s *in, LibImuPreproc_Output_s *out);

#endif /* __LIB_IMU_PREPROC_H */
