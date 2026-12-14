/**
 * @file drvlib_bmi088_kalman_eskf.h
 * @brief BMI088 通信 + IMU 预处理 + 四元数 ESKF 姿态
 *
 * ═══════════════════ 这是什么 ═══════════════════
 * BMI088 这一层的"器件 + 算法"联合模块（drvlib 的定位：把 drv 和 lib 拼起来，
 * 让 app 只面对一个实例）：
 *   - **全部计算用四元数与旋转矩阵**：名义姿态是 q(机体系→世界系)，误差态是
 *     δθ(3)+δb_g(3)，量测是归一化重力方向，杆臂/安装变换用 R；
 *   - 只在 Update 末尾把 q 转**一次**欧拉角，供调试/上位机检查（data.euler），
 *     任何计算都不读它；
 *   - 预处理（标定 → 安装矩阵 + 杆臂 → 质量指标）全部交给 lib_imu_preproc，
 *     本模块不再持有任何标定/安装的数学；
 *   - 姿态滤波用 lib_eskf（通用误差状态 KF），本模块只提供三个回调。
 *
 * 本模块现在是**控制用**姿态估计器：
 *   - 旧的 `drvlib_bmi088_kalman`（欧拉角 roll/pitch 线性 KF + yaw 积分）已删除；
 *   - 本模块（`BMI088KalmanEskf*`）从同一颗 BMI088 读样本，做标定/安装变换/ESKF；
 *   - drv_bmi088 实例由 app 直接 `BMI088_INSTANCE_DEF` + `BMI088Register/Config`，
 *     本模块只读不碰硬件（便于换驱动/做回放）；
 *   - 标定结构统一在 lib_imu_preproc 的 lib_imu_calib.h。
 *
 * ═══════════════════ 坐标与状态约定 ═══════════════════
 *   q : 机体系(底盘系) → 世界系；R = R(q) 把机体系向量转到世界系。
 *   世界系 z 轴朝上；静止时加速度计测的是比力 ≈ +g·ẑ，因此在机体系里
 *   m = Rᵀ·ẑ 就是"上"的方向（归一化后作量测 z）。
 *   误差态 δx = [δθ(3); δb_g(3)]，δθ 在**机体系**、右乘：
 *       q_true = q_nom ⊗ δq,  δq ≈ [1, δθ/2]
 *   ESKF 由 lib_eskf 提供（误差态 n=6、量测 m=3），本模块只给三个回调：
 *       propagate : ω = gyro − b_g，q ← q ⊗ Δq(ω·dt)，
 *                   F = I + [[−[ω]×, −I],[0,0]]·dt，Q = diag(q_att·dt, q_bg·dt)
 *       measure   : h = Rᵀ·ẑ，y = m − h，H = [[h]× 0]，R = diag(r_acc·r_inflate)
 *       inject    : q ← normalize(q ⊗ [1, δθ/2])，b_g += δb_g
 *
 * ═══════════════════ 与旧欧拉角 LKF 的行为差异（历史说明） ═══════════════════
 * 1. 旧 LKF 的 roll/pitch 用欧拉角线性 KF，倒装时要在 ±π 分支上搬量测；本版姿态
 *    整体是四元数，倒装只是"绕 x 转 180°"，**不存在分支跳变**。
 * 2. 旧 LKF 的 data.yaw_rate 是欧拉角速率 ψ̇；本版给的是**世界系角速度在竖直轴上的分量**
 *    (R·ω)_z。两者在 |φ̇| 不为 0 且存在倾角时差一个 sinθ·φ̇ 项；底盘倾角≈0 时一致。
 *    需要机体系 z 轴角速度请直接用 data.gyro[2]；底盘控制用这个值，不是 data.yaw_rate。
 * 3. 旧 LKF 的 yaw 是"世界系 ψ̇ 积分"，本版 yaw 来自 q 的积分；六轴下二者都不可观测、
 *    只靠零偏准确性，区别只在于本版不会因为倾角分支处理而跳变。
 * 4. 加速度计门限由 lib_imu_preproc 出指标（tilt_meas_ok / r_inflate），不再在
 *    本模块里写死阈值；r_inflate 作用到 ESKF 的 r_acc 上。
 *
 * ═══════════════════ VOFA 调试输出 ═══════════════════
 * vofa_enable = 1 时每次 Update 只写通道，**不调用 VofaSend**；app 必须在同一拍
 * Update 之后调用一次 VofaSend（和 lib_axis_pid_lite 的 vofa_enable 用法一致）。
 * 通道号 = vofa_base_ch + 偏移，共 19 通道：
 *   base+0..2  : euler roll/pitch/yaw (rad)，**基座系** ← 仅调试用，由 q 转一次
 *   base+3..5  : gyro  (**传感器系** rad/s，已按标定 + 温漂修正) ← 标定脚本要用
 *   base+6..8  : acc   (**传感器系**比力 m/s²，已标定)
 *   base+9     : dt (ms)，0 = 本帧没有新陀螺样本
 *   base+10    : yaw_rate (rad/s) = (R·ω)_z
 *   base+11    : BMI088 温度 (℃)，未采到为 NAN
 *   base+12..14: 本帧生效零偏 (rad/s, **传感器系**) = 标定值 + 温度系数·ΔT
 *   base+15..18: 四元数 w/x/y/z（q: 机体系(基座/底盘系)→世界系）
 *
 * ⚠ base+3..8 / base+12..14 保持**传感器系**（与 bmi088_calib.py 的约定一致），因为
 *   标定脚本的"残差法"要求零偏与角速度同系；base+0..2 / base+15..18 是估计器的
 *   **基座系**结果。混用两套系去算零偏会把 y/z 轴的零偏写错。
 *
 * ═══════════════════ 使用顺序（控制用） ═══════════════════
 * drv 由 app 直接 Register/Config，本模块只读同一个 drv 实例：
 * @code
 *     BMI088_INSTANCE_DEF(bmi088_imu);                 // app 持有 drv 实例
 *     BMI088_KALMAN_ESKF_INSTANCE_DEF(bmi088_eskf);    // 本模块（不含 drv 实例）
 *
 *     BMI088Register(&bmi088_imu);
 *     BMI088Config(&bmi088_imu, &imu_cfg);             // 硬件配置
 *
 *     BMI088KalmanEskf_Config_s cfg = {
 *         .imu = &bmi088_imu,                          // 同一个 drv 实例
 *         .preproc = { .calib = &s_calib, .mount = {...} },
 *         .q_att = 1e-5f, .r_acc = 4e-2f,
 *     };
 *     BMI088KalmanEskfConfig(&bmi088_eskf, &cfg);
 *
 *     // 每拍
 *     BMI088KalmanEskfUpdate(&bmi088_eskf);
 *     BMI088KalmanEskf_Data_t d = BMI088KalmanEskfGetData(&bmi088_eskf);
 * @endcode
 */

#ifndef __BMI088_KALMAN_ESKF_H
#define __BMI088_KALMAN_ESKF_H

#include "app_cfg.h"

/* 依赖：drv 通信层 + 预处理 + 通用 ESKF（任一未开则本模块整体不编译） */
#if defined(DRVLIB_BMI088_KALMAN_ESKF_USED) && defined(DRV_BMI088_USED) && defined(LIB_IMU_PREPROC_USED) && defined(LIB_ESKF_USED)

#include "drv_bmi088.h"
#include "lib_eskf.h"
#include "lib_imu_preproc.h"
#include "lib_math.h"

/*============================ 常量 ============================*/

/* 误差态维数：δθ(3) + δb_g(3)；量测维数：归一化重力方向(3) */
#define BMI088_KALMAN_ESKF_N 6
#define BMI088_KALMAN_ESKF_M 3

/* 本模块所有可调参数都是 #ifndef 可覆盖的（写在 app_cfg.h 即可）。 */

/* ESKF 姿态过程噪声谱密度 (rad²/s)：陀螺积分的不确定度增长。
 * 大 → 更信陀螺（抗加速度干扰）；小 → 更信加速度计（抗漂移）。 */
#ifndef BMI088_KALMAN_ESKF_DEF_Q_ATT
#define BMI088_KALMAN_ESKF_DEF_Q_ATT 1e-5f
#endif // !BMI088_KALMAN_ESKF_DEF_Q_ATT

/* 陀螺零偏残差随机游走谱密度 ((rad/s)²/s)。标定做得好时应为 0（合法值）：
 * 4 状态耦合让 P12 ≠ 0，b_g 仍会被量测残差推动，并非"关闭零偏估计"；
 * 要真正冻结请用 Config 的 bias_est_disable=1。 */
#ifndef BMI088_KALMAN_ESKF_DEF_Q_BG
#define BMI088_KALMAN_ESKF_DEF_Q_BG 0.0f
#endif // !BMI088_KALMAN_ESKF_DEF_Q_BG

/* 重力方向量测噪声方差 (rad²)：量测是归一化方向，残差量纲为弧度 */
#ifndef BMI088_KALMAN_ESKF_DEF_R_ACC
#define BMI088_KALMAN_ESKF_DEF_R_ACC 4e-2f
#endif // !BMI088_KALMAN_ESKF_DEF_R_ACC

/* 误差态初值方差：姿态 ±5.7°、零偏残差 ±0.01 rad/s（只影响上电前若干秒） */
#ifndef BMI088_KALMAN_ESKF_DEF_P0_ATT
#define BMI088_KALMAN_ESKF_DEF_P0_ATT 1e-2f
#endif // !BMI088_KALMAN_ESKF_DEF_P0_ATT
#ifndef BMI088_KALMAN_ESKF_DEF_P0_BG
#define BMI088_KALMAN_ESKF_DEF_P0_BG 1e-4f
#endif // !BMI088_KALMAN_ESKF_DEF_P0_BG

/* 温度低通系数 (0,1]：0 = 用 lib_imu_preproc 的缺省 */
#ifndef BMI088_KALMAN_ESKF_DEF_TEMP_LPF_ALPHA
#define BMI088_KALMAN_ESKF_DEF_TEMP_LPF_ALPHA 0.01f
#endif // !BMI088_KALMAN_ESKF_DEF_TEMP_LPF_ALPHA

/*============================ 配置 ============================*/

/**
 * @brief 配置结构体
 * @note 噪声参数填 0 = 用上面的缺省值；ESKF 的 Q/R 每帧按 dt 重写，
 *       Config 里的值只决定"量级"。
 */
typedef struct
{
    /* ---- 外部 drv_bmi088 实例（**必须已由 app Register + Config**） ----
     * 本模块只读不配置：它读同一颗 IMU 的样本做姿态估计。
     * 在 app 里传 `&bmi088_imu`（app 的 BMI088_INSTANCE_DEF 实例）。 */
    BMI088Instance *imu;

    /* ---- 预处理（标定 + 安装矩阵 + 杆臂 + 门限参数 + dt 上限） ---- */
    LibImuPreproc_Config_s preproc;

    /* ---- ESKF 噪声（0 = 缺省） ---- */
    float q_att; /* 姿态过程噪声 (rad²/s) */
    float q_bg;  /* 零偏残差过程噪声 ((rad/s)²/s)；0 是合法值 */
    float r_acc; /* 重力方向量测噪声 (rad²) */
    float p0_att;
    float p0_bg;

    /* 1 = 冻结零偏残差状态（F 耦合与 P/Q 的 b 块同时置 0，退化为纯姿态滤波） */
    uint8_t bias_est_disable;

    /* 1 = 每帧把标定数据写到 VOFA 通道（**不自己发帧**，app 在同一拍调用 VofaSend）；
     * 通道号从 vofa_base_ch 开始，占 19 通道。用法同 lib_axis_pid_lite 的 vofa_enable。 */
    uint8_t vofa_enable;

    /* VOFA 块起始通道；0 按 1 处理。base+18 不能超过 VOFA_CHANNELS。 */
    uint8_t vofa_base_ch;
} BMI088KalmanEskf_Config_s;

/*============================ 输出 ============================*/

/**
 * @brief 融合输出
 */
typedef struct
{
    quaternion_t quat; /* 姿态 q: 机体系→世界系 */
    euler_t euler;     /* **仅供调试**：每次 Update 末尾由 quat 转一次，计算不读它 */

    float gyro[LIB_IMU_AXIS_NUM]; /* 机体系(底盘/基座系)角速度 (rad/s)，已扣标定零偏 */
    float acc[LIB_IMU_AXIS_NUM];  /* 机体系比力 (m/s²)，已杆臂补偿 */
    /* 传感器系、已标定、未换帧：给日志 / VOFA / PC 端标定脚本用。
     * ⚠ 估计器用上面的机体系量；标定量与 bmi088_calib.py 都在传感器系，
     *   混用两套系去算零偏会把 y/z 轴写错（安装矩阵含 z→−z 时尤其明显）。 */
    float gyro_sensor[LIB_IMU_AXIS_NUM];
    float acc_sensor[LIB_IMU_AXIS_NUM];
    float bias[LIB_IMU_AXIS_NUM]; /* 本帧生效零偏 (rad/s, 传感器系) = 标定 + 温漂 */
    float bg[LIB_IMU_AXIS_NUM];   /* ESKF 估出的零偏残差 (rad/s) */

    float yaw_rate;       /* 世界系角速度在竖直轴上的分量 (R·ω)_z (rad/s) */
    float dt;             /* 本帧积分的步长 (s)：0 = 无新陀螺样本 */
    float temperature;    /* 原始温度 (℃)，不可用为 NAN */
    float r_inflate;      /* 本帧建议的量测方差放大倍数（预处理③） */
    uint8_t tilt_meas_ok; /* 1 = 本帧 acc 可当重力参考（含 |acc|-g 与 |ω| 两道门限） */

    uint64_t time_stamp_g; /* 本帧陀螺时间戳 (us)，0 = 尚无数据 */
    uint8_t valid;         /* 1 = 姿态可用（已播种） */
    uint8_t seeded;        /* 1 = 已用加速度计播种过 */
} BMI088KalmanEskf_Data_t;

/*============================ 实例 ============================*/

/**
 * @brief 实例
 * @note 名义状态（q / b_g）也放在实例里：lib_eskf 的 ctx 直接指向本实例，
 *       回调里就地更新名义值，滤波器只持有 δ 与 P。
 */
typedef struct BMI088KalmanEskfInstance
{
    BMI088Instance *imu; /* drv_bmi088 实例 */
    EskfInstance *eskf;  /* lib_eskf 实例（δθ+δb_g / 归一化方向量测） */

    LibImuPreproc_Instance_s pre; /* ① 标定 ② 安装/杆臂 ③ 质量指标 */

    /* config 快照 */
    float q_att;
    float q_bg;
    float r_acc;
    float p0_att;
    float p0_bg;
    uint8_t bias_est_disable;
    uint8_t vofa_enable;
    uint8_t vofa_base_ch;

    /* 名义状态（ESKF 的 ctx） */
    quaternion_t quat; /* 机体系→世界系 */
    vector3_t bg;      /* 陀螺零偏残差 (rad/s) */

    /* 本拍喂给 propagate / measure 回调的输入 */
    vector3_t gyro_meas; /* 已扣标定零偏的机体系角速度 (rad/s) */
    float meas_r;        /* 本拍量测方差 (rad²) = r_acc · r_inflate */

    /* dt（由陀螺时间戳差分得到） */
    uint64_t last_gyro_ts;
    float dt;

    uint8_t seeded;     /* 1 = 已用加速度计播种 */
    uint8_t acc_reject; /* 1 = 本帧跳过加速度计量测（由 app 门控写入） */

    BMI088KalmanEskf_Data_t data; /* 最近一次输出 */
} BMI088KalmanEskfInstance;

/*============================ 实例定义宏 ============================*/

/**
 * @brief 定义实例（只有 ESKF；drv 实例由调用方通过 Config 传入）
 * @param name 实例名
 * @note ESKF 预留 6 误差态 / 3 量测 / 0 控制输入，静态 RAM ≈ 1.3 KB
 */
#define BMI088_KALMAN_ESKF_INSTANCE_DEF(name)                                                                                                                  \
    ESKF_INSTANCE_DEF(name##_eskf, BMI088_KALMAN_ESKF_N, BMI088_KALMAN_ESKF_M, 0);                                                                             \
    static BMI088KalmanEskfInstance name = {.eskf = &name##_eskf}

/*============================ 公开接口 ============================*/

/**
 * @brief 配置（绑定外部 drv 实例、装载预处理、初始化 ESKF，可重复调用）
 * @return 0 成功，-1 失败
 * @note **不碰 drv_bmi088 的硬件配置**：imu 必须已被 app Register + Config
 * @note 重复调用会重置姿态、ESKF 与预处理状态
 */
int8_t BMI088KalmanEskfConfig(BMI088KalmanEskfInstance *inst, const BMI088KalmanEskf_Config_s *config);

/**
 * @brief 更新一帧：读 drv → 预处理 → (播种) → ESKF 预测 → 加速度计量测 → 输出
 * @note 由 app 周期任务调用；按陀螺时间戳差分算 dt，与调用抖动无关
 */
void BMI088KalmanEskfUpdate(BMI088KalmanEskfInstance *inst);

/**
 * @brief 本帧加速度计量测门控（app 用底盘加速度等外部量给出）
 * @param reject 1 = 本帧跳过加速度计量测（陀螺预测照常）
 * @note "本帧"语义：Update 用完即清零，app 必须每帧在 Update 之前重新设置
 */
void BMI088KalmanEskfSetAccelGate(BMI088KalmanEskfInstance *inst, uint8_t reject);

/**
 * @brief 取最近一次输出（按值返回；inst 为空返回全 0，valid=0）
 */
BMI088KalmanEskf_Data_t BMI088KalmanEskfGetData(const BMI088KalmanEskfInstance *inst);

#endif /* DRVLIB_BMI088_KALMAN_ESKF_USED && DRV_BMI088_USED && LIB_IMU_PREPROC_USED && LIB_ESKF_USED */

#endif /* __BMI088_KALMAN_ESKF_H */
