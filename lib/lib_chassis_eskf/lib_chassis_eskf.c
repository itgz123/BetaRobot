/**
 * @file lib_chassis_eskf.c
 * @brief 通用底盘 6+n 维 ESKF 观测器（底盘正解 + 6 轴 IMU）
 *
 * 算法/坐标/状态/量测布局见 lib_chassis_eskf.h。本文件只做纯计算：
 *   - IMU 输入是 lib/lib_imu_preproc 的输出；
 *   - 轮子几何/种类/半径来自 lib_chassis 的配置；
 *   - 不做 WFC 支持力，不读 CAN/SPI，不驱动电机。
 */

#include "lib_chassis_eskf.h"

#include <math.h>
#include <string.h>

/*============================ 内部工具 ============================*/

static inline float ChassisEskfClamp(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

static inline uint8_t ChassisEskfFinite(float x)
{
    return (uint8_t)(isfinite(x) ? 1u : 0u);
}

/* 机体系"上"方向：u = R(q)ᵀ·ẑ（q: 机体系→世界系） */
static inline vector3_t ChassisEskfUp(const quaternion_t q)
{
    const vector3_t up_world = {0.0f, 0.0f, 1.0f};
    return Lib_Math_QuatRotateVector(Lib_Math_QuatConjugate(q), up_world);
}

/* 由加速度方向播种姿态：求 q 使 R(q)·m = ẑ（m = 归一化比力方向） */
static quaternion_t ChassisEskfSeedQuatFromAcc(const float acc[3])
{
    const float n = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (!(n > 0.1f))
    {
        return Lib_Math_QuatIdentity();
    }
    vector3_t m = {acc[0] / n, acc[1] / n, acc[2] / n};
    const vector3_t up = {0.0f, 0.0f, 1.0f};
    const float d = Lib_Math_Clamp(m.x * up.x + m.y * up.y + m.z * up.z, -1.0f, 1.0f);
    const vector3_t axis_v = Lib_Math_Vec3Cross(m, up);
    const float s = Lib_Math_Vec3Length(axis_v);
    if (s < 1.0e-6f)
    {
        return (d > 0.0f) ? Lib_Math_QuatIdentity() : (quaternion_t){0.0f, 1.0f, 0.0f, 0.0f};
    }
    const float angle = Lib_Math_Atan2(s, d);
    float sh = 0.0f, ch = 0.0f;
    Lib_Math_SinCos(angle * 0.5f, &sh, &ch);
    const float inv_s = 1.0f / s;
    quaternion_t q;
    q.w = ch;
    q.x = axis_v.x * inv_s * sh;
    q.y = axis_v.y * inv_s * sh;
    q.z = axis_v.z * inv_s * sh;
    return Lib_Math_QuatNormalize(q);
}

/* 每拍/复位把状态清空（不动配置、不动底盘几何实例） */
static void ChassisEskfClearState(LibChassisEskfInstance_s *inst)
{
    inst->quat = Lib_Math_QuatIdentity();
    inst->vx = 0.0f;
    inst->vy = 0.0f;
    inst->w = 0.0f;
    inst->data = (LibChassisEskfData_s){0};
    inst->data.wheel_num = inst->wheel_num;
    inst->data.row_num = inst->row_num;
    inst->data.state_num = inst->state_num;
    inst->data.meas_num = inst->meas_num;

    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        inst->conf[i] = 1.0f;
        inst->h_drive[i] = 0.0f;
        inst->h_lat[i] = 0.0f;
        inst->residual_long[i] = 0.0f;
        inst->residual_lat[i] = 0.0f;
        inst->slip_mag[i] = 0.0f;
        inst->z_conf[i] = 1.0f;
        inst->conf_measure_r[i] = 1.0f;
    }
    inst->acc_filt[0] = 0.0f;
    inst->acc_filt[1] = 0.0f;
    inst->acc_filt[2] = 0.0f;
    inst->acc_filt_primed = 0u;

    inst->gate_ax_lpf = 0.0f;
    inst->gate_ay_lpf = 0.0f;
    inst->gate_on = 0u;
    inst->gate_primed = 0u;

    inst->fwd_prev_vx = 0.0f;
    inst->fwd_prev_vy = 0.0f;
    inst->fwd_prev_valid = 0u;
    inst->fwd_vx = 0.0f;
    inst->fwd_vy = 0.0f;
    inst->fwd_w = 0.0f;
    inst->fwd_valid = 0u;

    inst->seeded = 0u;
}

/* 无效输入/预测失败时，保留最后一次名义状态，只清本次更新成功标志 */
static void ChassisEskfMarkInvalid(LibChassisEskfData_s *d)
{
    d->valid = 0u;
    d->update_ok = 0u;
}

/*============================ 有效轮正解 ============================*/
/**
 * @brief 用有效轮行做 (JᵀJ)ξ = Jᵀs；s=驱动行 R·ω，侧向行 0
 * @note 与 LibChassisForward 同一组行，只是把无效轮的行使跳过。某个轮缺反馈时
 *       仍可能从其余轮解出 ξ；有效行不足/JᵀJ 奇异则 fwd_valid=0。
 */
static void ChassisEskfForward(LibChassisEskfInstance_s *inst)
{
    const LibChassisConfig_s *ccfg = &inst->chassis.cfg;
    matrix3_t a = {0};
    vector3_t b = {0};

    for (uint8_t r = 0; r < inst->row_num; r++)
    {
        const uint8_t wi = inst->chassis.row_wheel[r];
        if ((wi >= inst->wheel_num) || (inst->wheel_valid[wi] == 0u))
            continue;

        const vector3_t j = inst->chassis.jacobian[r];
        const float e[3] = {j.x, j.y, j.z};
        for (uint8_t rr = 0; rr < 3u; rr++)
            for (uint8_t cc = 0; cc < 3u; cc++)
                a.data[rr][cc] += e[rr] * e[cc];

        if (inst->chassis.row_lateral[r] == 0u)
        {
            const float s = inst->chassis_state.wheel_speed[wi] * ccfg->wheel[wi].radius;
            b.x += j.x * s;
            b.y += j.y * s;
            b.z += j.z * s;
        }
    }

    if (fabsf(Lib_Math_Mat3Determinant(a)) < 1.0e-9f)
    {
        inst->fwd_vx = 0.0f;
        inst->fwd_vy = 0.0f;
        inst->fwd_w = 0.0f;
        inst->fwd_valid = 0u;
        return;
    }

    const matrix3_t inv = Lib_Math_Mat3Inverse(a);
    const vector3_t twist = Lib_Math_Mat3MulVec3(inv, b);
    inst->fwd_vx = twist.x;
    inst->fwd_vy = twist.y;
    inst->fwd_w = twist.z;
    inst->fwd_valid = 1u;
}

/*============================ 名义传播回调 ============================*/
/**
 * @brief 传播 q/v/w/c，并写 F/Q
 * @note ω=(gyro_x,gyro_y,w)：z 轴用状态 w，gyro_z 是 w 的量测。
 *       q_true=q_nom⊗Exp(δθ)，δθ 机体系；F_θθ=I-[ω]×dt。
 */
static void ChassisEskfPropagate(void *ctx, const float *u, float dt, float *F, float *Q)
{
    (void)u;
    LibChassisEskfInstance_s *inst = (LibChassisEskfInstance_s *)ctx;
    const LibChassisEskfConfig_s *cfg = &inst->cfg;
    const float g = cfg->gravity_mps2;
    const int n = (int)inst->state_num;

    const float wx = inst->imu.gyro[0];
    const float wy = inst->imu.gyro[1];
    const float wz = inst->w;
    const float vx_old = inst->vx;
    const float vy_old = inst->vy;

    /* 1) 姿态：q ← q ⊗ Δq(ω·dt) */
    const float wn = sqrtf(wx * wx + wy * wy + wz * wz);
    const float theta = wn * dt;
    quaternion_t dq;
    if (theta > 1.0e-9f)
    {
        float sh = 0.0f, ch = 0.0f;
        Lib_Math_SinCos(theta * 0.5f, &sh, &ch);
        const float s = sh / wn;
        dq.w = ch;
        dq.x = wx * s;
        dq.y = wy * s;
        dq.z = wz * s;
    }
    else
    {
        dq.w = 1.0f;
        dq.x = wx * dt * 0.5f;
        dq.y = wy * dt * 0.5f;
        dq.z = wz * dt * 0.5f;
        dq = Lib_Math_QuatNormalize(dq);
    }
    inst->quat = Lib_Math_QuatNormalize(Lib_Math_QuatMul(inst->quat, dq));

    /* 2) 速度：v̇ = f - g·u - ω×v */
    const vector3_t up = ChassisEskfUp(inst->quat);
    const float ax = inst->imu.acc[0] - g * up.x;
    const float ay = inst->imu.acc[1] - g * up.y;
    const float az = inst->imu.acc[2] - g * up.z;
    (void)az;
    inst->vx = vx_old + (ax + wz * vy_old) * dt;
    inst->vy = vy_old + (ay - wz * vx_old) * dt;

    /* 3) c 向 1 缓慢恢复 */
    const float tau = (cfg->conf_tau_recovery_s > 1.0e-4f) ? cfg->conf_tau_recovery_s : 0.5f;
    const float f_c = expf(-dt / tau);
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        inst->conf[i] = 1.0f - (1.0f - inst->conf[i]) * f_c;
        inst->conf[i] = ChassisEskfClamp(inst->conf[i], 0.0f, 1.0f);
    }

    /* 4) F/Q */
    for (int i = 0; i < n * n; i++)
    {
        F[i] = 0.0f;
        Q[i] = 0.0f;
    }
    for (int i = 0; i < n; i++)
        F[i * n + i] = 1.0f;

    /* 姿态块 */
    F[0 * n + 1] = wz * dt;
    F[0 * n + 2] = -wy * dt;
    F[1 * n + 0] = -wz * dt;
    F[1 * n + 2] = wx * dt;
    F[2 * n + 0] = wy * dt;
    F[2 * n + 1] = -wx * dt;
    F[2 * n + LIB_CHASSIS_ESKF_IDX_W] = dt;

    /* 速度块 */
    F[3 * n + 4] = wz * dt;
    F[4 * n + 3] = -wz * dt;
    F[3 * n + 0] = 0.0f;
    F[3 * n + 1] = g * up.z * dt;
    F[3 * n + 2] = -g * up.y * dt;
    F[4 * n + 0] = -g * up.z * dt;
    F[4 * n + 1] = 0.0f;
    F[4 * n + 2] = g * up.x * dt;
    F[3 * n + LIB_CHASSIS_ESKF_IDX_W] = vy_old * dt;
    F[4 * n + LIB_CHASSIS_ESKF_IDX_W] = -vx_old * dt;

    /* 置信度块 */
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        const int idx = LIB_CHASSIS_ESKF_IDX_C(i);
        F[idx * n + idx] = f_c;
    }

    /* Q */
    for (uint8_t i = 0; i < 3u; i++)
        Q[i * n + i] = cfg->q_att * dt;
    Q[3 * n + 3] = cfg->q_v * dt;
    Q[4 * n + 4] = cfg->q_v * dt;
    Q[5 * n + 5] = cfg->q_w * dt;
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        const int idx = LIB_CHASSIS_ESKF_IDX_C(i);
        Q[idx * n + idx] = cfg->q_c * dt;
    }
}

/*============================ 本拍量测/残差预计算 ============================*/
/**
 * @brief 用传播后的名义状态和 lib_chassis 的 J 行算每轮接触点速度/残差/置信度伪量测
 * @note 固定轮只有驱动行；舵轮还有侧向行。两者的 slip 残差定义不同。
 */
static void ChassisEskfPrecomputeMeasurements(LibChassisEskfInstance_s *inst)
{
    const LibChassisEskfConfig_s *cfg = &inst->cfg;
    const LibChassisConfig_s *ccfg = &inst->chassis.cfg;
    const float vx = inst->vx;
    const float vy = inst->vy;
    const float w = inst->w;

    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        inst->h_drive[i] = 0.0f;
        inst->h_lat[i] = 0.0f;
        inst->residual_long[i] = 0.0f;
        inst->residual_lat[i] = 0.0f;
        inst->slip_mag[i] = 0.0f;
        inst->z_conf[i] = 1.0f;
        inst->conf_measure_r[i] = 1.0f;
    }

    /* 每行 h = J·[vx,vy,w]；驱动行/侧向行分别落到对应轮 */
    for (uint8_t r = 0; r < inst->row_num; r++)
    {
        const uint8_t wi = inst->chassis.row_wheel[r];
        if ((wi >= inst->wheel_num) || (inst->wheel_valid[wi] == 0u))
            continue;

        const vector3_t j = inst->chassis.jacobian[r];
        const float h = j.x * vx + j.y * vy + j.z * w;
        if (inst->chassis.row_lateral[r] != 0u)
            inst->h_lat[wi] = h;
        else
            inst->h_drive[wi] = h;
    }

    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        if (inst->wheel_valid[i] == 0u)
            continue;

        const LibChassisWheel_s *wheel = &ccfg->wheel[i];
        const float z_drive = inst->chassis_state.wheel_speed[i] * wheel->radius;
        const float res_l = z_drive - inst->h_drive[i];
        const float res_t = (inst->has_lateral[i] != 0u) ? (0.0f - inst->h_lat[i]) : 0.0f;
        const float mag = (inst->has_lateral[i] != 0u) ? sqrtf(res_l * res_l + res_t * res_t) : fabsf(res_l);

        const float vcx = vx - w * wheel->y;
        const float vcy = vy + w * wheel->x;
        const float vc_n = sqrtf(vcx * vcx + vcy * vcy);
        const float speed = fmaxf(fabsf(z_drive), vc_n);

        inst->residual_long[i] = res_l;
        inst->residual_lat[i] = res_t;
        inst->slip_mag[i] = mag;

        if (speed >= cfg->slip_min_speed_mps)
        {
            const float span = cfg->slip_res_hi_mps - cfg->slip_res_lo_mps;
            if (span > 1.0e-4f)
            {
                const float u = ChassisEskfClamp((mag - cfg->slip_res_lo_mps) / span, 0.0f, 1.0f);
                inst->z_conf[i] = 1.0f - u;
            }
            else
            {
                inst->z_conf[i] = (mag <= cfg->slip_res_lo_mps) ? 1.0f : 0.0f;
            }
        }

        const float c_weight = (inst->conf[i] > cfg->conf_floor) ? inst->conf[i] : cfg->conf_floor;
        inst->conf_measure_r[i] = c_weight;
    }
}

/*============================ 量测回调 ============================*/
/**
 * @brief 统一量测：3 重力 + (n+n_rudder) 轮速约束 + 1 gyro w + n 置信度
 * @note 无效行 H=0 + R=1；不能填 1e6（与 1e-4 量级混在 float32 的 S 里会病态）。
 */
static void ChassisEskfMeasure(void *ctx, const float *z, int m_now, float *y, float *H, float *R)
{
    LibChassisEskfInstance_s *inst = (LibChassisEskfInstance_s *)ctx;
    const LibChassisEskfConfig_s *cfg = &inst->cfg;
    const int n = (int)inst->state_num;
    const int m = m_now;

    for (int i = 0; i < m * n; i++)
        H[i] = 0.0f;
    for (int i = 0; i < m * m; i++)
        R[i] = 0.0f;
    for (int i = 0; i < m; i++)
    {
        y[i] = 0.0f;
        R[i * m + i] = 1.0f;
    }

    /* ---- 0..2 重力方向 ---- */
    const uint8_t gravity_valid = (uint8_t)((inst->imu.tilt_meas_ok != 0u) && (inst->gate_on == 0u));
    if ((gravity_valid != 0u) && (m >= 3))
    {
        const vector3_t up = ChassisEskfUp(inst->quat);
        y[0] = z[0] - up.x;
        y[1] = z[1] - up.y;
        y[2] = z[2] - up.z;
        H[0 * n + 1] = -up.z;
        H[0 * n + 2] = up.y;
        H[1 * n + 0] = up.z;
        H[1 * n + 2] = -up.x;
        H[2 * n + 0] = -up.y;
        H[2 * n + 1] = up.x;

        const float r = cfg->r_acc * ((inst->imu.r_inflate > 1.0f) ? inst->imu.r_inflate : 1.0f);
        R[0 * m + 0] = r;
        R[1 * m + 1] = r;
        R[2 * m + 2] = r;
    }

    /* ---- 轮速约束行（J 行来自 lib_chassis） ---- */
    for (uint8_t r = 0; r < inst->row_num; r++)
    {
        const int row = 3 + (int)r;
        if (row >= m)
            continue;

        const uint8_t wi = inst->chassis.row_wheel[r];
        if ((wi >= inst->wheel_num) || (inst->wheel_valid[wi] == 0u))
            continue;

        const float c_i = (inst->conf_measure_r[wi] > cfg->conf_floor) ? inst->conf_measure_r[wi] : cfg->conf_floor;
        const float r_var = ((inst->chassis.row_lateral[r] != 0u) ? cfg->r_wheel_lateral : cfg->r_wheel_drive) / c_i;
        const vector3_t j = inst->chassis.jacobian[r];

        H[row * n + LIB_CHASSIS_ESKF_IDX_VX] = j.x;
        H[row * n + LIB_CHASSIS_ESKF_IDX_VY] = j.y;
        H[row * n + LIB_CHASSIS_ESKF_IDX_W] = j.z;

        y[row] = z[row] - ((inst->chassis.row_lateral[r] != 0u) ? inst->h_lat[wi] : inst->h_drive[wi]);
        R[row * m + row] = r_var;
    }

    /* ---- gyro_z → w ---- */
    const int gyro_row = 3 + (int)inst->row_num;
    if ((gyro_row < m) && (inst->imu.valid != 0u))
    {
        y[gyro_row] = z[gyro_row] - inst->w;
        H[gyro_row * n + LIB_CHASSIS_ESKF_IDX_W] = 1.0f;
        R[gyro_row * m + gyro_row] = cfg->r_gyro_w;
    }

    /* ---- 置信度伪量测 ---- */
    const int conf_row0 = gyro_row + 1;
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        const int row = conf_row0 + (int)i;
        if (row >= m)
            continue;
        if (inst->wheel_valid[i] == 0u)
            continue;

        const int ci = LIB_CHASSIS_ESKF_IDX_C(i);
        y[row] = z[row] - inst->conf[i];
        H[row * n + ci] = 1.0f;
        R[row * m + row] = cfg->r_conf;
    }
}

/*============================ 注入回调 ============================*/
static void ChassisEskfInject(void *ctx, const float *delta)
{
    LibChassisEskfInstance_s *inst = (LibChassisEskfInstance_s *)ctx;

    const quaternion_t dq = {1.0f, delta[0] * 0.5f, delta[1] * 0.5f, delta[2] * 0.5f};
    inst->quat = Lib_Math_QuatNormalize(Lib_Math_QuatMul(inst->quat, Lib_Math_QuatNormalize(dq)));
    inst->vx += delta[LIB_CHASSIS_ESKF_IDX_VX];
    inst->vy += delta[LIB_CHASSIS_ESKF_IDX_VY];
    inst->w += delta[LIB_CHASSIS_ESKF_IDX_W];
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        inst->conf[i] += delta[LIB_CHASSIS_ESKF_IDX_C(i)];
        inst->conf[i] = ChassisEskfClamp(inst->conf[i], 0.0f, 1.0f);
    }
}

/*============================ 加速度门控 ============================*/
/**
 * @brief 用有效轮正解的速度差分估计车体加速度，决定是否冻结重力更新
 * @note 前向/侧向任一超过 on 冻结；两轴都回落到 off 以下恢复（迟滞）。
 *       正解无效（有效行不足/JᵀJ 奇异）时本拍不冻结，并清 primed。
 */
static void ChassisEskfAccGateUpdate(LibChassisEskfInstance_s *inst, float dt_s)
{
    if (inst->fwd_valid == 0u)
    {
        inst->gate_on = 0u;
        inst->gate_primed = 0u;
        inst->fwd_prev_valid = 0u;
        return;
    }

    if ((inst->gate_primed == 0u) || (inst->fwd_prev_valid == 0u))
    {
        inst->fwd_prev_vx = inst->fwd_vx;
        inst->fwd_prev_vy = inst->fwd_vy;
        inst->fwd_prev_valid = 1u;
        inst->gate_primed = 1u;
        inst->gate_ax_lpf = 0.0f;
        inst->gate_ay_lpf = 0.0f;
        return;
    }

    const float dvx = (inst->fwd_vx - inst->fwd_prev_vx) / dt_s;
    const float dvy = (inst->fwd_vy - inst->fwd_prev_vy) / dt_s;
    const float wz = inst->imu.gyro[2];
    const float ax = dvx - wz * inst->fwd_vy;
    const float ay = dvy + wz * inst->fwd_vx;

    const float rc = inst->cfg.acc_lpf_rc_s;
    const float a = (rc > 1.0e-4f) ? (dt_s / (rc + dt_s)) : 1.0f;
    inst->gate_ax_lpf += (ax - inst->gate_ax_lpf) * a;
    inst->gate_ay_lpf += (ay - inst->gate_ay_lpf) * a;

    const float ax_f = fabsf(inst->gate_ax_lpf);
    const float ay_f = fabsf(inst->gate_ay_lpf);
    if (inst->gate_on == 0u)
    {
        if ((ax_f > inst->cfg.acc_gate_on_mps2) || (ay_f > inst->cfg.acc_gate_on_mps2))
            inst->gate_on = 1u;
    }
    else
    {
        if ((ax_f <= inst->cfg.acc_gate_off_mps2) && (ay_f <= inst->cfg.acc_gate_off_mps2))
            inst->gate_on = 0u;
    }

    inst->fwd_prev_vx = inst->fwd_vx;
    inst->fwd_prev_vy = inst->fwd_vy;
}

/*============================ 播种 ============================*/
static void ChassisEskfSeed(LibChassisEskfInstance_s *inst, const LibChassisEskfInput_s *in)
{
    quaternion_t q = Lib_Math_QuatIdentity();
    if ((in->has_q_seed != 0u) && (Lib_Math_QuatLength(in->q_seed) > 0.5f))
    {
        q = Lib_Math_QuatNormalize(in->q_seed);
    }
    else if (inst->imu.valid != 0u)
    {
        q = ChassisEskfSeedQuatFromAcc(inst->imu.acc);
    }
    inst->quat = q;
    inst->w = (inst->imu.valid != 0u) ? inst->imu.gyro[2] : 0.0f;
    inst->vx = (inst->fwd_valid != 0u) ? inst->fwd_vx : 0.0f;
    inst->vy = (inst->fwd_valid != 0u) ? inst->fwd_vy : 0.0f;
    for (uint8_t i = 0; i < inst->wheel_num; i++)
        inst->conf[i] = 1.0f;

    (void)EskfReset(inst->eskf);

    inst->acc_filt_primed = 0u;
    inst->gate_primed = 0u;
    inst->fwd_prev_valid = 0u;
    inst->seeded = 1u;
}

/*============================ 配置 ============================*/
void LibChassisEskfDefaultConfig(LibChassisEskfConfig_s *cfg)
{
    if (cfg == NULL)
        return;
    memset(cfg, 0, sizeof(*cfg));

    cfg->gravity_mps2 = 9.80665f;

    cfg->q_att = 1.0e-5f;
    cfg->q_v = 2.5e-3f;
    cfg->q_w = 1.0e-3f;
    cfg->q_c = 2.0e-3f;
    cfg->r_acc = 4.0e-2f;
    cfg->r_wheel_drive = 2.5e-3f;
    cfg->r_wheel_lateral = 6.4e-3f;
    cfg->r_gyro_w = 4.0e-5f;
    cfg->r_conf = 1.0e-3f;

    cfg->p0_att = 1.0e-2f;
    cfg->p0_v = 1.0e-2f;
    cfg->p0_w = 1.0e-2f;
    cfg->p0_c = 1.0e-2f;

    cfg->slip_res_lo_mps = 0.10f;
    cfg->slip_res_hi_mps = 0.30f;
    cfg->slip_min_speed_mps = 0.15f;
    cfg->conf_floor = 0.05f;
    cfg->conf_tau_recovery_s = 0.5f;

    cfg->acc_scale = 1.0f;
    cfg->acc_lpf_rc_s = 0.05f;
    cfg->acc_gate_on_mps2 = 0.8f;
    cfg->acc_gate_off_mps2 = 0.3f;
}

static void ChassisEskfSanitizeConfig(LibChassisEskfConfig_s *cfg)
{
    LibChassisEskfConfig_s def;
    LibChassisEskfDefaultConfig(&def);

    if (!(cfg->gravity_mps2 > 0.0f))
        cfg->gravity_mps2 = def.gravity_mps2;

    if (!(cfg->q_att > 0.0f))
        cfg->q_att = def.q_att;
    if (!(cfg->q_v > 0.0f))
        cfg->q_v = def.q_v;
    if (!(cfg->q_w > 0.0f))
        cfg->q_w = def.q_w;
    if (!(cfg->q_c > 0.0f))
        cfg->q_c = def.q_c;
    if (!(cfg->r_acc > 0.0f))
        cfg->r_acc = def.r_acc;
    if (!(cfg->r_wheel_drive > 0.0f))
        cfg->r_wheel_drive = def.r_wheel_drive;
    if (!(cfg->r_wheel_lateral > 0.0f))
        cfg->r_wheel_lateral = def.r_wheel_lateral;
    if (!(cfg->r_gyro_w > 0.0f))
        cfg->r_gyro_w = def.r_gyro_w;
    if (!(cfg->r_conf > 0.0f))
        cfg->r_conf = def.r_conf;

    if (!(cfg->p0_att > 0.0f))
        cfg->p0_att = def.p0_att;
    if (!(cfg->p0_v > 0.0f))
        cfg->p0_v = def.p0_v;
    if (!(cfg->p0_w > 0.0f))
        cfg->p0_w = def.p0_w;
    if (!(cfg->p0_c > 0.0f))
        cfg->p0_c = def.p0_c;

    if (!(cfg->slip_min_speed_mps >= 0.0f))
        cfg->slip_min_speed_mps = def.slip_min_speed_mps;
    if (!(cfg->slip_res_lo_mps >= 0.0f))
        cfg->slip_res_lo_mps = def.slip_res_lo_mps;
    if (!(cfg->slip_res_hi_mps > cfg->slip_res_lo_mps + 1.0e-4f))
        cfg->slip_res_hi_mps = cfg->slip_res_lo_mps + 0.2f;
    if (!(cfg->conf_floor > 1.0e-3f))
        cfg->conf_floor = def.conf_floor;
    if (cfg->conf_floor > 1.0f)
        cfg->conf_floor = 1.0f;
    if (!(cfg->conf_tau_recovery_s > 1.0e-4f))
        cfg->conf_tau_recovery_s = def.conf_tau_recovery_s;

    if (!(cfg->acc_scale > 0.0f))
        cfg->acc_scale = def.acc_scale;
    if (!(cfg->acc_lpf_rc_s >= 0.0f))
        cfg->acc_lpf_rc_s = def.acc_lpf_rc_s;
    if (!(cfg->acc_gate_on_mps2 > 0.0f))
        cfg->acc_gate_on_mps2 = def.acc_gate_on_mps2;
    if (!(cfg->acc_gate_off_mps2 >= 0.0f))
        cfg->acc_gate_off_mps2 = def.acc_gate_off_mps2;
    if (cfg->acc_gate_off_mps2 >= cfg->acc_gate_on_mps2)
        cfg->acc_gate_off_mps2 = 0.5f * cfg->acc_gate_on_mps2;
}

int8_t LibChassisEskfInit(LibChassisEskfInstance_s *inst, const LibChassisEskfConfig_s *cfg)
{
    if ((inst == NULL) || (inst->eskf == NULL))
        return -1;

    if (cfg != NULL)
        inst->cfg = *cfg;
    else
        LibChassisEskfDefaultConfig(&inst->cfg);
    ChassisEskfSanitizeConfig(&inst->cfg);

    if (LibChassisInit(&inst->chassis, &inst->cfg.chassis) != 0)
        return -1;

    inst->wheel_num = inst->chassis.cfg.num;
    inst->rudder_num = 0u;
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        inst->has_lateral[i] = (uint8_t)(inst->chassis.cfg.wheel[i].kind == LIB_CHASSIS_WHEEL_RUDDER ? 1u : 0u);
        if (inst->has_lateral[i] != 0u)
            inst->rudder_num++;
    }
    inst->row_num = (uint8_t)(inst->wheel_num + inst->rudder_num);
    inst->state_num = (uint8_t)(6u + inst->wheel_num);
    inst->meas_num = (uint8_t)(4u + 2u * inst->wheel_num + inst->rudder_num);

    if ((inst->state_num > inst->eskf->n_max) || (inst->meas_num > inst->eskf->m_max))
        return -1;

    ChassisEskfClearState(inst);
    memset(&inst->imu, 0, sizeof(inst->imu));
    memset(&inst->chassis_state, 0, sizeof(inst->chassis_state));

    float P0[LIB_CHASSIS_ESKF_MAX_STATE * LIB_CHASSIS_ESKF_MAX_STATE] = {0};
    const int n = (int)inst->state_num;
    for (uint8_t i = 0; i < 3u; i++)
        P0[i * n + i] = inst->cfg.p0_att;
    P0[LIB_CHASSIS_ESKF_IDX_VX * n + LIB_CHASSIS_ESKF_IDX_VX] = inst->cfg.p0_v;
    P0[LIB_CHASSIS_ESKF_IDX_VY * n + LIB_CHASSIS_ESKF_IDX_VY] = inst->cfg.p0_v;
    P0[LIB_CHASSIS_ESKF_IDX_W * n + LIB_CHASSIS_ESKF_IDX_W] = inst->cfg.p0_w;
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        const int idx = LIB_CHASSIS_ESKF_IDX_C(i);
        P0[idx * n + idx] = inst->cfg.p0_c;
    }

    const Eskf_Init_Config_s eskf_cfg = {
        .n = inst->state_num,
        .m = inst->meas_num,
        .l = 0u,
        .opt = (uint8_t)ESKF_OPT_JOSEPH,
        .ctx = inst,
        .propagate = ChassisEskfPropagate,
        .measure = ChassisEskfMeasure,
        .inject = ChassisEskfInject,
        .reset_jac = NULL,
        .P0 = P0,
        .Q = NULL,
        .R = NULL,
    };
    if (EskfInit(inst->eskf, &eskf_cfg) != ESKF_OK)
        return -1;

    inst->initialized = 1u;
    return 0;
}

void LibChassisEskfReset(LibChassisEskfInstance_s *inst)
{
    if ((inst == NULL) || (inst->eskf == NULL))
        return;
    ChassisEskfClearState(inst);
    (void)EskfReset(inst->eskf);
    memset(&inst->imu, 0, sizeof(inst->imu));
    memset(&inst->chassis_state, 0, sizeof(inst->chassis_state));
}

/*============================ 主更新 ============================*/
void LibChassisEskfUpdate(LibChassisEskfInstance_s *inst, const LibChassisEskfInput_s *in, float dt_s)
{
    if ((inst == NULL) || (in == NULL) || (inst->eskf == NULL) || (inst->initialized == 0u))
        return;

    LibChassisEskfData_s *d = &inst->data;
    d->dt_s = dt_s;
    d->tilt_meas_ok = (uint8_t)((in->imu != NULL) ? in->imu->tilt_meas_ok : 0u);
    d->r_inflate = ((in->imu != NULL) ? ((in->imu->r_inflate > 1.0f) ? in->imu->r_inflate : 1.0f) : 1.0f);
    d->fwd_valid = 0u;
    d->wheel_num = inst->wheel_num;
    d->row_num = inst->row_num;
    d->state_num = inst->state_num;
    d->meas_num = inst->meas_num;
    d->support_valid = 0u;
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        d->wheel_valid[i] = (uint8_t)((in->wheel_valid != NULL) ? in->wheel_valid[i] : 1u);
        d->fn_static[i] = 0.0f;
        d->fn_dynamic[i] = 0.0f;
    }

    if ((in->imu == NULL) || (in->chassis_state == NULL) ||
        (ChassisEskfFinite(dt_s) == 0u) || (dt_s <= 0.0f) || (dt_s > 0.05f) ||
        (in->imu->valid == 0u))
    {
        ChassisEskfMarkInvalid(d);
        return;
    }

    inst->imu = *in->imu;
    inst->chassis_state = *in->chassis_state;

    for (uint8_t i = 0; i < 3u; i++)
    {
        if (ChassisEskfFinite(inst->imu.gyro[i]) == 0u)
            inst->imu.gyro[i] = 0.0f;
        if (ChassisEskfFinite(inst->imu.acc[i]) == 0u)
            inst->imu.acc[i] = 0.0f;
    }
    if ((ChassisEskfFinite(inst->imu.r_inflate) == 0u) || (inst->imu.r_inflate < 1.0f))
        inst->imu.r_inflate = 1.0f;
    else if (inst->imu.r_inflate > 1.0e6f)
        inst->imu.r_inflate = 1.0e6f;
    inst->imu.acc[0] *= inst->cfg.acc_scale;
    inst->imu.acc[1] *= inst->cfg.acc_scale;
    inst->imu.acc[2] *= inst->cfg.acc_scale;
    d->r_inflate = inst->imu.r_inflate;

    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        uint8_t ok = (uint8_t)((in->wheel_valid != NULL) ? in->wheel_valid[i] : 1u);
        if ((ok != 0u) &&
            ((ChassisEskfFinite(inst->chassis_state.steer_angle[i]) == 0u) ||
             (ChassisEskfFinite(inst->chassis_state.wheel_speed[i]) == 0u)))
            ok = 0u;
        inst->wheel_valid[i] = ok;
        d->wheel_valid[i] = ok;
    }

    if ((LibChassisBuildRows(&inst->chassis, &inst->chassis_state) != 0) ||
        (inst->chassis.row_num != inst->row_num))
    {
        ChassisEskfMarkInvalid(d);
        return;
    }

    ChassisEskfForward(inst);
    d->fwd_valid = inst->fwd_valid;

    if (inst->seeded == 0u)
        ChassisEskfSeed(inst, in);

    ChassisEskfAccGateUpdate(inst, dt_s);

    if (EskfPredict(inst->eskf, NULL, dt_s) != ESKF_OK)
    {
        ChassisEskfMarkInvalid(d);
        return;
    }

    ChassisEskfPrecomputeMeasurements(inst);

    float z[LIB_CHASSIS_ESKF_MAX_MEAS] = {0};
    const float an = sqrtf(inst->imu.acc[0] * inst->imu.acc[0] +
                           inst->imu.acc[1] * inst->imu.acc[1] +
                           inst->imu.acc[2] * inst->imu.acc[2]);
    if (an > 1.0e-3f)
    {
        z[0] = inst->imu.acc[0] / an;
        z[1] = inst->imu.acc[1] / an;
        z[2] = inst->imu.acc[2] / an;
    }

    for (uint8_t r = 0; r < inst->row_num; r++)
    {
        const int row = 3 + (int)r;
        const uint8_t wi = inst->chassis.row_wheel[r];
        if ((wi < inst->wheel_num) && (inst->chassis.row_lateral[r] == 0u) && (inst->wheel_valid[wi] != 0u))
            z[row] = inst->chassis_state.wheel_speed[wi] * inst->chassis.cfg.wheel[wi].radius;
    }

    const int gyro_row = 3 + (int)inst->row_num;
    z[gyro_row] = inst->imu.gyro[2];
    const int conf_row0 = gyro_row + 1;
    for (uint8_t i = 0; i < inst->wheel_num; i++)
        z[conf_row0 + (int)i] = inst->z_conf[i];

    const Eskf_Status_e st = EskfUpdate(inst->eskf, z);
    if (st == ESKF_OK)
    {
        (void)EskfInject(inst->eskf);
        d->update_ok = 1u;
    }
    else
    {
        d->update_ok = 0u;
    }

    /* ---- 输出 ---- */
    d->quat = inst->quat;
    d->euler = Lib_Math_QuatToEuler(inst->quat);
    d->vx = inst->vx;
    d->vy = inst->vy;
    d->w = inst->w;
    for (uint8_t i = 0; i < inst->wheel_num; i++)
    {
        /* 无效轮没有观测，输出置信度强制 0（内部状态仍按过程恢复，以便恢复后连续）；
         * 下游动态支持力/摩擦圆直接用这个输出，不会把掉线轮当成满附着。 */
        d->conf[i] = (inst->wheel_valid[i] != 0u) ? inst->conf[i] : 0.0f;
        d->residual_long[i] = inst->residual_long[i];
        d->residual_lat[i] = inst->residual_lat[i];
        d->slip_mag[i] = inst->slip_mag[i];
        d->z_conf[i] = inst->z_conf[i];
    }

    const vector3_t up = ChassisEskfUp(inst->quat);
    const float a_raw[3] = {
        inst->imu.acc[0] - inst->cfg.gravity_mps2 * up.x,
        inst->imu.acc[1] - inst->cfg.gravity_mps2 * up.y,
        inst->imu.acc[2] - inst->cfg.gravity_mps2 * up.z,
    };
    if (inst->acc_filt_primed == 0u)
    {
        inst->acc_filt[0] = a_raw[0];
        inst->acc_filt[1] = a_raw[1];
        inst->acc_filt[2] = a_raw[2];
        inst->acc_filt_primed = 1u;
    }
    else
    {
        const float rc = inst->cfg.acc_lpf_rc_s;
        const float a = (rc > 1.0e-4f) ? (dt_s / (rc + dt_s)) : 1.0f;
        inst->acc_filt[0] += (a_raw[0] - inst->acc_filt[0]) * a;
        inst->acc_filt[1] += (a_raw[1] - inst->acc_filt[1]) * a;
        inst->acc_filt[2] += (a_raw[2] - inst->acc_filt[2]) * a;
    }
    d->acc_filt[0] = inst->acc_filt[0];
    d->acc_filt[1] = inst->acc_filt[1];
    d->acc_filt[2] = inst->acc_filt[2];

    for (uint8_t i = 0; i < inst->state_num; i++)
        d->p_diag[i] = inst->eskf->P[(uint16_t)i * inst->eskf->n + i];

    d->fwd_vx = inst->fwd_vx;
    d->fwd_vy = inst->fwd_vy;
    d->fwd_w = inst->fwd_w;
    d->fwd_valid = inst->fwd_valid;
    d->acc_gate_on = inst->gate_on;
    d->seeded = inst->seeded;
    d->valid = (uint8_t)(((inst->seeded != 0u) && (st == ESKF_OK)) ? 1u : 0u);
    if (st != ESKF_OK)
        d->valid = 0u;

    /* 静态支持力由调用方传入（4 个称等）；动态值只是静态 × 本拍置信度。 */
    if ((in->fn_static != NULL) && (in->fn_static_valid != 0u))
    {
        d->support_valid = 1u;
        for (uint8_t i = 0; i < inst->wheel_num; i++)
        {
            const float fn = in->fn_static[i];
            d->fn_static[i] = (ChassisEskfFinite(fn) != 0u && fn > 0.0f) ? fn : 0.0f;
            d->fn_dynamic[i] = d->fn_static[i] * d->conf[i];
        }
    }
}

LibChassisEskfData_s LibChassisEskfGetData(const LibChassisEskfInstance_s *inst)
{
    LibChassisEskfData_s d;
    memset(&d, 0, sizeof(d));
    if (inst != NULL)
        d = inst->data;
    return d;
}
