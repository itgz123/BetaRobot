/**
 * @file lib_imu_eskf.c
 * @brief 六轴 IMU 预处理与四元数 ESKF 姿态估计
 */

#include "lib_imu_eskf.h"

#ifdef LIB_IMU_ESKF_USED

#include <math.h>

/*============================ 内部工具 ============================*/

/* 世界系"上"方向：静止时加速度计测到的比力方向（归一化后作量测参考） */
static const vector3_t s_up_world = {0.0f, 0.0f, 1.0f};

/**
 * @brief 由加速度计方向播种姿态：求 q 使 R(q)·m = ẑ（m = 机体系"上"方向）
 * @note 只用向量与四元数：最小旋转 = 绕 (m × ẑ) 转 angle(m, ẑ)。
 *       正装/倒装/任意安装都不需要分支处理（原欧拉角 KF 在 ±π 处需要搬量测）。
 */
static void KalmanSeed(LibImuEskfInstance_s *inst, const float acc[LIB_IMU_AXIS_NUM])
{
    const vector3_t acc_v = {acc[0], acc[1], acc[2]};
    const float n = Lib_Math_Vec3Length(acc_v);
    if (n < 1.0e-3f)
    {
        return;
    }

    const vector3_t m = Lib_Math_Vec3Scale(acc_v, 1.0f / n);
    const float d = Lib_Math_Clamp(Lib_Math_Vec3Dot(m, s_up_world), -1.0f, 1.0f);
    vector3_t axis = Lib_Math_Vec3Cross(m, s_up_world);
    const float s = Lib_Math_Vec3Length(axis);

    quaternion_t q;
    if (s < 1.0e-6f)
    {
        /* m 与 ẑ 平行：同向 = 单位阵；反向（理论上已被 |acc| 门限排除）= 绕 x 转 π */
        q = (d > 0.0f) ? Lib_Math_QuatIdentity() : (quaternion_t){0.0f, 1.0f, 0.0f, 0.0f};
    }
    else
    {
        const float angle = Lib_Math_Atan2(s, d);
        float sin_half = 0.0f;
        float cos_half = 0.0f;
        Lib_Math_SinCos(angle * 0.5f, &sin_half, &cos_half);
        axis = Lib_Math_Vec3Scale(axis, 1.0f / s);
        q.w = cos_half;
        q.x = axis.x * sin_half;
        q.y = axis.y * sin_half;
        q.z = axis.z * sin_half;
    }

    inst->quat = Lib_Math_QuatNormalize(q);
    inst->bg = (vector3_t){0.0f, 0.0f, 0.0f};
    inst->seeded = 1u;
    inst->acc_reject = 0u;

    /* 滤波器从"姿态已知"重新起滤：P ← P0、δ ← 0（名义状态已在上面写好） */
    (void)EskfReset(inst->eskf);
}

/*============================ ESKF 回调（全部在四元数/旋转矩阵上算） ============================*/

/**
 * @brief 名义传播：q ← q ⊗ Δq(ω·dt)，并写出 F/Q
 * @note ω = 已扣标定零偏的角速度 − 零偏残差；δq 右乘 ⇒ δθ 在机体系
 */
static void KalmanPropagate(void *ctx, const float *u, float dt, float *F, float *Q)
{
    (void)u;
    LibImuEskfInstance_s *inst = (LibImuEskfInstance_s *)ctx;

    /* ω = gyro − b_g（机体系） */
    const vector3_t w = Lib_Math_Vec3Sub(inst->gyro_meas, inst->bg);

    /* 名义姿态积分：左乘 q、右乘 Δq（机体系角速率 ⇒ 右乘） */
    const float wn = Lib_Math_Vec3Length(w);
    const float theta = wn * dt;
    quaternion_t dq;
    if (theta > 1.0e-9f)
    {
        float sin_half = 0.0f;
        float cos_half = 0.0f;
        Lib_Math_SinCos(theta * 0.5f, &sin_half, &cos_half);
        const float s = sin_half / wn;
        dq.w = cos_half;
        dq.x = w.x * s;
        dq.y = w.y * s;
        dq.z = w.z * s;
    }
    else
    {
        /* 小角近似：Δq ≈ [1, ω·dt/2] 再归一化，避免 0/0 */
        dq.w = 1.0f;
        dq.x = w.x * dt * 0.5f;
        dq.y = w.y * dt * 0.5f;
        dq.z = w.z * dt * 0.5f;
        dq = Lib_Math_QuatNormalize(dq);
    }
    inst->quat = Lib_Math_QuatNormalize(Lib_Math_QuatMul(inst->quat, dq));

    const uint8_t n = (uint8_t)LIB_IMU_ESKF_N;

    /* F = I₆ + [[−[ω]×, −I₃],[0₃, 0₃]]·dt */
    for (uint8_t i = 0; i < n; i++)
    {
        for (uint8_t j = 0; j < n; j++)
        {
            F[(uint16_t)i * n + j] = 0.0f;
        }
        F[(uint16_t)i * n + i] = 1.0f;
    }
    F[0u * n + 1u] = w.z * dt;  /* −[ω]×: (0,1)= +wz */
    F[0u * n + 2u] = -w.y * dt; /*         (0,2)= −wy */
    F[1u * n + 0u] = -w.z * dt;
    F[1u * n + 2u] = w.x * dt;
    F[2u * n + 0u] = w.y * dt;
    F[2u * n + 1u] = -w.x * dt;
    if (inst->bias_est_disable == 0u)
    {
        for (uint8_t i = 0; i < 3u; i++)
        {
            F[(uint16_t)i * n + 3u + i] = -dt; /* δθ ← −I·δb */
        }
    }

    /* Q = diag(q_att·dt·I₃, q_bg·dt·I₃) */
    for (uint16_t k = 0; k < (uint16_t)n * n; k++)
    {
        Q[k] = 0.0f;
    }
    for (uint8_t i = 0; i < 3u; i++)
    {
        Q[(uint16_t)i * n + i] = inst->q_att * dt;
        if (inst->bias_est_disable == 0u)
        {
            Q[(uint16_t)(3u + i) * n + 3u + i] = inst->q_bg * dt;
        }
    }
}

/**
 * @brief 量测：h = Rᵀ·ẑ（机体预测的"上"），y = z − h，H = [[h]× 0]
 * @note z 是归一化后的加速度计方向（机体系），与 h 同在机体系 ⇒ 残差量纲为弧度
 */
static void KalmanMeasure(void *ctx, const float *z, int m_now, float *y, float *H, float *R)
{
    LibImuEskfInstance_s *inst = (LibImuEskfInstance_s *)ctx;
    const uint8_t n = (uint8_t)LIB_IMU_ESKF_N;

    /* h = R(q)ᵀ·ẑ = R(q⁻¹)·ẑ（q 是机体系→世界系） */
    const vector3_t h = Lib_Math_QuatRotateVector(Lib_Math_QuatConjugate(inst->quat), s_up_world);
    const float h_arr[3] = {h.x, h.y, h.z};

    for (int i = 0; i < m_now; i++)
    {
        y[i] = z[i] - h_arr[i];
    }

    /* H = [[h]×, 0₃]：第 i 行 = e_i × h；行距恒为 n */
    for (int i = 0; i < m_now; i++)
    {
        for (uint8_t j = 0; j < n; j++)
        {
            H[(uint16_t)i * n + j] = 0.0f;
        }
    }
    if (m_now >= 3)
    {
        H[0u * n + 1u] = -h.z;
        H[0u * n + 2u] = h.y;
        H[1u * n + 0u] = h.z;
        H[1u * n + 2u] = -h.x;
        H[2u * n + 0u] = -h.y;
        H[2u * n + 1u] = h.x;
    }

    /* R = diag(meas_r)：r_inflate 已由预处理按 |acc|−g 的偏离放大过 */
    for (int i = 0; i < m_now; i++)
    {
        for (int j = 0; j < m_now; j++)
        {
            R[(uint16_t)i * m_now + j] = (i == j) ? inst->meas_r : 0.0f;
        }
    }
}

/**
 * @brief 注入：q ← normalize(q ⊗ [1, δθ/2])，b_g += δb_g
 */
static void KalmanInject(void *ctx, const float *delta)
{
    LibImuEskfInstance_s *inst = (LibImuEskfInstance_s *)ctx;

    const quaternion_t dq = {1.0f, delta[0] * 0.5f, delta[1] * 0.5f, delta[2] * 0.5f};
    inst->quat = Lib_Math_QuatNormalize(Lib_Math_QuatMul(inst->quat, Lib_Math_QuatNormalize(dq)));

    inst->bg.x += delta[3];
    inst->bg.y += delta[4];
    inst->bg.z += delta[5];
}

/*============================ 公开接口实现 ============================*/

int8_t LibImuEskfInit(LibImuEskfInstance_s *inst, const LibImuEskfConfig_s *config)
{
    if (inst == NULL || inst->eskf == NULL || config == NULL)
    {
        return -1;
    }

    /* ---- ESKF 参数快照：0 = 缺省；q_bg 允许 0（标定好时推荐），负值非法 ---- */
    if ((isfinite(config->q_att) == 0) || (isfinite(config->q_bg) == 0) || (isfinite(config->r_acc) == 0) || (isfinite(config->p0_att) == 0) ||
        (isfinite(config->p0_bg) == 0) || (config->q_att < 0.0f) || (config->q_bg < 0.0f) || (config->r_acc < 0.0f) || (config->p0_att < 0.0f) ||
        (config->p0_bg < 0.0f))
    {
        return -1;
    }
    if (LibImuPreprocInit(&inst->pre, &config->preproc) != LIB_IMU_PREPROC_OK)
    {
        return -1;
    }
    inst->q_att = (config->q_att > 0.0f) ? config->q_att : LIB_IMU_ESKF_DEF_Q_ATT;
    inst->q_bg = config->q_bg; /* 0 是合法值：表示零偏残差不做随机游走 */
    inst->r_acc = (config->r_acc > 0.0f) ? config->r_acc : LIB_IMU_ESKF_DEF_R_ACC;
    inst->p0_att = (config->p0_att > 0.0f) ? config->p0_att : LIB_IMU_ESKF_DEF_P0_ATT;
    inst->p0_bg = (config->p0_bg > 0.0f) ? config->p0_bg : LIB_IMU_ESKF_DEF_P0_BG;
    inst->bias_est_disable = (config->bias_est_disable != 0u) ? 1u : 0u;

    /* ---- ESKF：误差态 [δθ, δb_g]，量测 = 归一化重力方向 ---- */
    float P0[(LIB_IMU_ESKF_N) * (LIB_IMU_ESKF_N)] = {0};
    P0[0] = inst->p0_att;
    P0[7] = inst->p0_att;
    P0[14] = inst->p0_att;
    if (inst->bias_est_disable == 0u)
    {
        P0[21] = inst->p0_bg;
        P0[28] = inst->p0_bg;
        P0[35] = inst->p0_bg;
    }

    const Eskf_Init_Config_s eskf_cfg = {
        .n = (uint8_t)LIB_IMU_ESKF_N,
        .m = (uint8_t)LIB_IMU_ESKF_M,
        .l = 0u,
        .opt = (uint8_t)ESKF_OPT_JOSEPH,
        .ctx = inst, /* 名义状态就在实例里，回调就地更新 */
        .propagate = KalmanPropagate,
        .measure = KalmanMeasure,
        .inject = KalmanInject,
        .reset_jac = NULL,
        .P0 = P0,
        .Q = NULL,
        .R = NULL,
    };
    if (EskfInit(inst->eskf, &eskf_cfg) != ESKF_OK)
    {
        return -1;
    }

    /* ---- 状态复位：姿态回到"未播种"，零偏残差清零 ---- */
    inst->quat = Lib_Math_QuatIdentity();
    inst->bg = (vector3_t){0.0f, 0.0f, 0.0f};
    inst->gyro_meas = (vector3_t){0.0f, 0.0f, 0.0f};
    inst->meas_r = inst->r_acc;
    inst->last_gyro_ts = 0u;
    inst->seeded = 0u;
    inst->acc_reject = 0u;

    LibImuEskfData_s zero = {0};
    zero.quat = Lib_Math_QuatIdentity();
    zero.temperature = NAN;
    inst->data = zero;

    return 0;
}

void LibImuEskfUpdate(LibImuEskfInstance_s *inst, const float gyro[LIB_IMU_AXIS_NUM], const float acc[LIB_IMU_AXIS_NUM], float temperature, uint64_t time_stamp_g)
{
    if (inst == NULL || inst->pre.inited == 0u || gyro == NULL || acc == NULL)
    {
        return;
    }

    inst->data.temperature = temperature;

    /* 启动瞬态：陀螺还没出数据，姿态保持上一次 */
    if (time_stamp_g == 0u)
    {
        inst->data.dt = 0.0f;
        inst->data.time_stamp_g = 0u;
        return;
    }

    /* ---- dt：陀螺相邻两帧时间戳之差（与参与积分的样本严格同源）---- */
    float dt = 0.0f;
    if (inst->last_gyro_ts != 0u && time_stamp_g > inst->last_gyro_ts)
    {
        dt = (float)(time_stamp_g - inst->last_gyro_ts) * 1e-6f;
    }
    inst->last_gyro_ts = time_stamp_g;

    /* ---- 预处理：标定 → 安装矩阵/杆臂 → 质量指标 ---- */
    const LibImuPreproc_Input_s pin = {
        .gyro_raw = {gyro[0], gyro[1], gyro[2]},
        .acc_raw = {acc[0], acc[1], acc[2]},
        .temp = temperature,
        .dt = dt,
        .valid = 1u,
    };
    LibImuPreproc_Output_s pout;
    if (LibImuPreprocUpdate(&inst->pre, &pin, &pout) != LIB_IMU_PREPROC_OK)
    {
        /* 数值非法：保持上一次的姿态，但本帧标记为不可用 */
        inst->data.dt = 0.0f;
        inst->data.time_stamp_g = time_stamp_g;
        inst->data.valid = 0u;
        return;
    }

    /* 门控是"本帧"语义：取完立刻清零，app 必须每帧在 Update 之前重设 */
    const uint8_t gate = inst->acc_reject;
    inst->acc_reject = 0u;

    /* ---- 上电播种：六轴无法观测航向，yaw 以播种时刻的朝向为基准 ---- */
    if (inst->seeded == 0u && pout.tilt_meas_ok != 0u)
    {
        KalmanSeed(inst, pout.acc);
    }

    /* ---- 预测 + 量测（全部在四元数/旋转矩阵上） ---- */
    if (inst->seeded != 0u && pout.fresh != 0u)
    {
        inst->gyro_meas = (vector3_t){pout.gyro[0], pout.gyro[1], pout.gyro[2]};

        if (EskfPredict(inst->eskf, NULL, pout.dt) == ESKF_OK)
        {
            if ((pout.tilt_meas_ok != 0u) && (gate == 0u))
            {
                /* 归一化重力方向作量测；R 由预处理按 |acc|−g 的偏离连续放大 */
                const vector3_t acc_v = {pout.acc[0], pout.acc[1], pout.acc[2]};
                const float an = Lib_Math_Vec3Length(acc_v);
                float z[LIB_IMU_ESKF_M];
                z[0] = acc_v.x / an;
                z[1] = acc_v.y / an;
                z[2] = acc_v.z / an;

                inst->meas_r = inst->r_acc * pout.r_inflate;
                if (EskfUpdateM(inst->eskf, (uint8_t)LIB_IMU_ESKF_M, z, NULL) == ESKF_OK)
                {
                    (void)EskfInject(inst->eskf);
                }
            }
        }
    }

    /* ---- 输出：欧拉角只在这里转一次，供调试/上位机看 ---- */
    inst->data.quat = inst->quat;
    inst->data.euler = Lib_Math_QuatToEuler(inst->quat);
    for (uint8_t i = 0; i < (uint8_t)LIB_IMU_AXIS_NUM; i++)
    {
        inst->data.gyro[i] = pout.gyro[i];
        inst->data.acc[i] = pout.acc[i];
        inst->data.gyro_sensor[i] = pout.gyro_sensor[i];
        inst->data.acc_sensor[i] = pout.acc_sensor[i];
        inst->data.bias[i] = pout.gyro_bias[i];
    }
    inst->data.bg[0] = inst->bg.x;
    inst->data.bg[1] = inst->bg.y;
    inst->data.bg[2] = inst->bg.z;

    /* 世界系角速度在竖直轴上的分量：ω_w = R·(ω_body − b_g) */
    const vector3_t omega_body = Lib_Math_Vec3Sub(inst->gyro_meas, inst->bg);
    const vector3_t omega_world = Lib_Math_QuatRotateVector(inst->quat, omega_body);
    inst->data.yaw_rate = omega_world.z;

    inst->data.dt = pout.dt;
    inst->data.r_inflate = pout.r_inflate;
    inst->data.tilt_meas_ok = pout.tilt_meas_ok;
    inst->data.time_stamp_g = time_stamp_g;
    inst->data.seeded = inst->seeded;
    inst->data.valid = (uint8_t)((inst->seeded != 0u) && (pout.valid != 0u));
}

void LibImuEskfSetAccelGate(LibImuEskfInstance_s *inst, uint8_t reject)
{
    if (inst == NULL)
    {
        return;
    }
    inst->acc_reject = (reject != 0u) ? 1u : 0u;
}

LibImuEskfData_s LibImuEskfGetData(const LibImuEskfInstance_s *inst)
{
    LibImuEskfData_s d = {0};
    d.quat = Lib_Math_QuatIdentity();
    d.temperature = NAN;

    if (inst != NULL)
    {
        d = inst->data;
    }

    return d;
}

#endif /* LIB_IMU_ESKF_USED */
