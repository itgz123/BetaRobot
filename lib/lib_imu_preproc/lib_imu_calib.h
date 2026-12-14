/**
 * @file lib_imu_calib.h
 * @brief 三轴 IMU 的标定结构体与修正：传感器系内的零偏 / 非正交 / 尺度 / 温漂
 *
 * ═══════════════════ 为什么在 lib 而不是 drvlib ═══════════════════
 * 标定是**数值属性**，不是通信属性：只有 float 进 float 出，不碰寄存器、不碰
 * 时间戳、不做量纲换算。按 `docs/project_docs/项目架构.md` 的分层，
 *   lib    = 与硬件无关的独立计算库
 *   drvlib = 把 drv 和 lib 联合起来、图"用起来方便"
 * 它天然属于 lib。放在这里还有一个硬理由：**依赖方向**。预处理（lib_imu_preproc）、
 * 以后的 ESKF、PC 端回放都要用这套修正；它原先放在 drvlib_bmi088_calib.h 里
 * （那个头 `#include "drv_bmi088.h"`），由 lib 反向依赖会变成 lib → drvlib → drv 的倒挂。
 *
 * 原来的 drvlib/drvlib_bmi088_calib（BMI088_AxisCalib_s / BMI088_Calib_s 与
 * 修正函数）已删除，本文件是这份标定模型**唯一**的定义处：drvlib_bmi088_kalman_eskf
 * 与 lib_imu_preproc 用的都是 LibImuCalib_*，不再有"两处同构结构体"需要同步。
 *
 * ═══════════════════ 标定模型 ═══════════════════
 *   m = M·(S⊙t) + b   ⇒   t = S⁻¹ ⊙ (M⁻¹·(m - b))
 *   b 零偏，S 尺度真值（修正时**除以**它），M 非正交/轴间失准
 *   M 取对角为 1 的上三角，一阶近似 M⁻¹ ≈ I - offdiag（本文件按这个近似实现）
 *
 *   **顺序不可交换**：先扣零偏 → 再去非正交 → 最后除尺度。
 *   零偏在 M/S 之前，是因为模型本身 `m = M·S·t + b` 就是"真值先过尺度/失准、
 *   最后叠零偏"；反过来先把零偏乘进 M/S 里就等于给零偏乘了个尺度因子。
 *
 * ═══════════════════ 温漂 ═══════════════════
 *   b(T) = b(T_ref) + bias_tempco·(T - T_ref)
 * 本文件**不持有温度状态**（温度低通、ΔT、逐帧生效零偏都在 lib_imu_preproc）：
 * LibImuCalibBias() 只负责"给定 ΔT 和标定表，算出这一帧的零偏向量"，
 * 再由调用方把它喂给 LibImuCalibCorrect()。这样本头保持无状态、可重入。
 *
 * ═══════════════════ 取值约定 ═══════════════════
 * - 除 scale 外，**零值即不修正**；scale 填 0 在 Load 时归一成 1。
 *   于是 `static const LibImuCalib_s c = {0};` 与"完全不修正"完全等价。
 * - 全部参数来自 PC 端离线标定（lib/lib_imu_preproc/tools 下的 Python 脚本），
 *   随固件落进 .rodata。本库不做任何运行期标定（无静止检测、无自学习、无状态机）。
 * - 单位：陀螺 rad/s、rad/s/℃；加速度计 m/s²、m/s²/℃。
 *
 * ⚠ 安装矩阵与非正交不可重复计入：M 的交叉项描述的是"传感器轴不理想"，
 *   安装矩阵（lib_imu_preproc 的 R）描述的是"传感器整体相对目标系的朝向"。
 *   两者若都从同一批静态数据辨识，就会把同一个 1° 误差扣两次。仓库现行做法是
 *   R 只来自机械 / CAD（robot_def.h），数据只标 M 与 S —— 保持这个分工。
 */

#ifndef __LIB_IMU_CALIB_H
#define __LIB_IMU_CALIB_H

#include <stddef.h>
#include <stdint.h>

/*============================ 常量 ============================*/

/* 三轴传感器的轴数：与 drv_bmi088.h 的 BMI088_AXIS_NUM 同值，但本库不包含任何
 * drv 头（分层要求）。两处若有一天分叉，各自按自己的常量循环，会在使用处编不过，
 * 不会静默错位。 */
#define LIB_IMU_AXIS_NUM 3

/*============================ 标定结构体 ============================*/

/**
 * @brief 单个三轴传感器的标定参数（全部来自 PC 端离线标定）
 */
typedef struct
{
    float bias[LIB_IMU_AXIS_NUM];        /* 零偏：陀螺 rad/s，acc m/s²；0 = 不修正 */
    float scale[LIB_IMU_AXIS_NUM];       /* 尺度因子真值：修正时**除以**它；0 或 1 = 不修正 */
    float misalign[LIB_IMU_AXIS_NUM];    /* 非正交/轴间失准（上三角交叉项）：[0]=xy [1]=xz [2]=yz */
    float bias_tempco[LIB_IMU_AXIS_NUM]; /* 零偏温度系数 (1/℃)；0 = 不补偿 */
} LibImuCalib_Axis_s;

/**
 * @brief PC 端标定结果总表
 * @note 建议在 app 里定义为 static const（落在 .rodata = 编进 flash 的数值）
 */
typedef struct
{
    LibImuCalib_Axis_s gyro; /* 陀螺：单位 rad/s、rad/s/℃ */
    LibImuCalib_Axis_s acc;  /* 加速度计：单位 m/s²、m/s²/℃ */
    float temp_ref;          /* 温漂参考温度 (℃)：bias 是在该温度下测的 */
} LibImuCalib_s;

/*============================ 内联函数 ============================*/

/**
 * @brief 装载单个三轴传感器的标定参数：拷贝 + 合法性归一（scale ≤ 0 → 1）
 * @param dst 目标（通常是实例里的一份拷贝）
 * @param src 源（取 LibImuCalib_s 的 gyro 或 acc 成员）；NULL = 完全不修正
 *
 * @note 拷贝而非存指针：调用方不必保证指针长期有效；源头仍在 flash 里
 * @note NaN 不做拦截：标定表是 PC 端生成的常量，若含 NaN 应该在上位机脚本里
 *       就报错，而不是在飞控里每帧判断一次
 */
static inline void LibImuCalibLoad(LibImuCalib_Axis_s *dst, const LibImuCalib_Axis_s *src)
{
    const LibImuCalib_Axis_s zero = {0};

    *dst = (src != NULL) ? *src : zero;

    for (uint8_t i = 0; i < LIB_IMU_AXIS_NUM; i++)
    {
        if (dst->scale[i] <= 0.0f)
            dst->scale[i] = 1.0f;
    }
}

/**
 * @brief 由标定表与温差算本帧生效零偏：b + tempco·ΔT
 * @param c   标定参数
 * @param dT  相对 temp_ref 的温差 (℃)；温度不可用时传 0，等价于"不补偿温漂"
 * @param out 生效零偏（bias 数组，可直接喂给 LibImuCalibCorrect）
 *
 * @note 逐轴、传感器系。温度低通与"首次有效温度直接装载"的逻辑在调用方
 *       （lib_imu_preproc），本函数是无状态的纯计算
 */
static inline void LibImuCalibBias(const LibImuCalib_Axis_s *c, float dT, float out[LIB_IMU_AXIS_NUM])
{
    for (uint8_t i = 0; i < LIB_IMU_AXIS_NUM; i++)
    {
        out[i] = c->bias[i] + c->bias_tempco[i] * dT;
    }
}

/**
 * @brief 按标定参数修正一个三轴传感器：扣零偏 → 去非正交 → 除尺度
 * @param raw  drv 层输出的原始物理量（传感器系）
 * @param bias 本帧生效零偏（标定值 + 温度系数·ΔT，见 LibImuCalibBias）
 * @param c    标定参数（scale 已由 LibImuCalibLoad 归一，除法安全）
 * @param out  修正结果（可与 raw 同一数组）
 *
 * @note 本函数**只做传感器系内的修正**，不做安装矩阵旋转、不做杆臂补偿 ——
 *       那一步需要目标系的 R 与 r，在 lib_imu_preproc。
 *       本函数是整条预处理链的第 ① 步，必须在旋转之前调用：
 *       先旋转再扣零偏只有在"纯零偏"模型下才等价，一旦有 scale/misalign 就错。
 */
static inline void LibImuCalibCorrect(const float raw[LIB_IMU_AXIS_NUM], const float bias[LIB_IMU_AXIS_NUM], const LibImuCalib_Axis_s *c,
                                      float out[LIB_IMU_AXIS_NUM])
{
    /* ① 零偏（含温漂项） */
    float x = raw[0] - bias[0];
    float y = raw[1] - bias[1];
    float z = raw[2] - bias[2];

    /* ② 非正交：M⁻¹ ≈ I - offdiag（上三角，先修正 x，再用修正后的 x 修正 y） */
    float x1 = x - c->misalign[0] * y - c->misalign[1] * z;
    float y1 = y - c->misalign[2] * z;

    /* ③ 尺度：真值 = 测量值 / scale */
    out[0] = x1 / c->scale[0];
    out[1] = y1 / c->scale[1];
    out[2] = z / c->scale[2];
}

#endif /* __LIB_IMU_CALIB_H */
