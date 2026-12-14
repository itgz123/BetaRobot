/**
 * @file lib_imu_preproc.c
 * @brief IMU 预处理实现：① 标定 → ② 安装矩阵 + 杆臂 → ③ 质量指标
 *
 * @note 设计说明、三步顺序的理由、输出契约全在 lib_imu_preproc.h 的头注释里，
 *       本文件只记实现层面的取舍（见各段注释）。
 * @note ② 的数学（R 的构造/校验、α 差分/限幅/低通、杆臂补偿）原先在
 *       lib_imu_transform，已按原实现逐条集成进来（该模块已删除）。集成只改了
 *       命名与归属，公式、校验容差、运算顺序一律未动，便于与旧输出逐位对照。
 */

#include "lib_imu_preproc.h"

#ifndef LIB_IMU_PREPROC_STANDALONE
#include "app_cfg.h"
#endif

#ifdef LIB_IMU_PREPROC_USED

#include <math.h> /* NAN / isfinite */

/*============================ 内部常量 ============================*/

#define IMU_PREPROC_AXIS_EPS 1.0e-6f     /* 轴长度下限，低于此视为零向量 */
#define IMU_PREPROC_ROT_TOL 1.0e-3f      /* 正交性/行列式校验容差 */

/*============================ 内部函数 ============================*/

static uint8_t ImuPreproc_VecFinite(vector3_t v)
{
    return (uint8_t)((isfinite(v.x) != 0) && (isfinite(v.y) != 0) && (isfinite(v.z) != 0));
}

/* 出错时的输出：全 0 + valid=0 + 温度 NAN。
 * temp_filt 用 NAN 而不是 0：0 ℃ 是合法温度，0 会让"出错"和"没读到温度"混在一起。 */
static void ImuPreproc_ZeroOutput(LibImuPreproc_Output_s *out)
{
    *out = (LibImuPreproc_Output_s){0};
    out->temp_filt = NAN;
}

/**
 * @brief 由三个轴方向构造 R_{T←I}
 * @return 0 成功；-1 配置非法（轴退化 / 不正交 / 反射）
 * @note 三轴全零 → 单位阵（仓库"全 0 = 不修正"惯例）；否则各轴归一化后严格校验。
 *       与旧 lib_imu_transform 的 BuildRot 逐条一致。
 */
static int8_t ImuPreproc_BuildRot(const LibImuPreproc_Mount_s *mount, matrix3_t *rot)
{
    const float lx = Lib_Math_Vec3Length(mount->x_axis);
    const float ly = Lib_Math_Vec3Length(mount->y_axis);
    const float lz = Lib_Math_Vec3Length(mount->z_axis);

    if ((lx <= IMU_PREPROC_AXIS_EPS) && (ly <= IMU_PREPROC_AXIS_EPS) && (lz <= IMU_PREPROC_AXIS_EPS))
    {
        *rot = Lib_Math_Mat3Identity();
        return 0;
    }
    if ((lx <= IMU_PREPROC_AXIS_EPS) || (ly <= IMU_PREPROC_AXIS_EPS) || (lz <= IMU_PREPROC_AXIS_EPS))
    {
        return -1;
    }

    const vector3_t ax = Lib_Math_Vec3Scale(mount->x_axis, 1.0f / lx);
    const vector3_t ay = Lib_Math_Vec3Scale(mount->y_axis, 1.0f / ly);
    const vector3_t az = Lib_Math_Vec3Scale(mount->z_axis, 1.0f / lz);

    if ((Lib_Math_Fabs(Lib_Math_Vec3Dot(ax, ay)) > IMU_PREPROC_ROT_TOL) || (Lib_Math_Fabs(Lib_Math_Vec3Dot(ax, az)) > IMU_PREPROC_ROT_TOL) ||
        (Lib_Math_Fabs(Lib_Math_Vec3Dot(ay, az)) > IMU_PREPROC_ROT_TOL))
    {
        return -1;
    }

    /* 列 = IMU 各轴在目标系的方向；与 4x4 安装矩阵的左上 3x3 同构 */
    rot->data[0][0] = ax.x;
    rot->data[1][0] = ax.y;
    rot->data[2][0] = ax.z;
    rot->data[0][1] = ay.x;
    rot->data[1][1] = ay.y;
    rot->data[2][1] = ay.z;
    rot->data[0][2] = az.x;
    rot->data[1][2] = az.y;
    rot->data[2][2] = az.z;

    /* 右手性：反射（det = −1）会同时反转叉乘方向，必须拒绝 */
    if (Lib_Math_Fabs(Lib_Math_Mat3Determinant(*rot) - 1.0f) > IMU_PREPROC_ROT_TOL)
    {
        return -1;
    }
    return 0;
}

/*============================ 公开接口实现 ============================*/

LibImuPreproc_Status_e LibImuPreprocInit(LibImuPreproc_Instance_s *inst, const LibImuPreproc_Config_s *cfg)
{
    if ((inst == NULL) || (cfg == NULL))
    {
        return LIB_IMU_PREPROC_ERR_ARG;
    }

    /* ---- 标量配置：先查有限性（NaN 必须报错，不能被"0 = 缺省"吞掉），再回填缺省 ----
     * 约定：0 = 未填（用 .h 的缺省值）；负数一律非法（不会静默变成缺省值）。 */
    if ((isfinite(cfg->temp_lpf_alpha) == 0) || (isfinite(cfg->acc_ref_g) == 0) || (isfinite(cfg->acc_gate_tol) == 0) ||
        (isfinite(cfg->r_inflate_max) == 0) || (isfinite(cfg->dt_max) == 0))
    {
        return LIB_IMU_PREPROC_ERR_ARG;
    }
    if ((cfg->temp_lpf_alpha < 0.0f) || (cfg->acc_ref_g < 0.0f) || (cfg->acc_gate_tol < 0.0f) || (cfg->r_inflate_max < 0.0f) || (cfg->dt_max < 0.0f) ||
        (cfg->gyro_gate < 0.0f) || (isfinite(cfg->gyro_gate) == 0))
    {
        return LIB_IMU_PREPROC_ERR_ARG;
    }

    const float temp_lpf_alpha = (cfg->temp_lpf_alpha > 0.0f) ? cfg->temp_lpf_alpha : LIB_IMU_PREPROC_DEF_TEMP_LPF_ALPHA;
    const float acc_ref_g = (cfg->acc_ref_g > 0.0f) ? cfg->acc_ref_g : LIB_IMU_PREPROC_DEF_G;
    const float acc_gate_tol = (cfg->acc_gate_tol > 0.0f) ? cfg->acc_gate_tol : LIB_IMU_PREPROC_DEF_ACC_GATE_TOL;
    const float r_inflate_max = (cfg->r_inflate_max > 0.0f) ? cfg->r_inflate_max : LIB_IMU_PREPROC_DEF_R_INFLATE_MAX;
    const float dt_max = (cfg->dt_max > 0.0f) ? cfg->dt_max : LIB_IMU_PREPROC_DEF_DT_MAX;

    /* alpha=1 是合法值（不滤波）；>1 会让低通发散 */
    if (temp_lpf_alpha > 1.0f)
    {
        return LIB_IMU_PREPROC_ERR_ARG;
    }

    /* ---- 安装矩阵：有限性 + 正交性/右手性校验 ---- */
    if ((ImuPreproc_VecFinite(cfg->mount.pos) == 0u) || (ImuPreproc_VecFinite(cfg->mount.x_axis) == 0u) || (ImuPreproc_VecFinite(cfg->mount.y_axis) == 0u) ||
        (ImuPreproc_VecFinite(cfg->mount.z_axis) == 0u) || (isfinite(cfg->mount.alpha_lpf_rc) == 0) || (isfinite(cfg->mount.alpha_limit) == 0))
    {
        return LIB_IMU_PREPROC_ERR_ARG;
    }
    if ((cfg->mount.alpha_lpf_rc < 0.0f) || (cfg->mount.alpha_limit < 0.0f))
    {
        return LIB_IMU_PREPROC_ERR_ARG;
    }

    matrix3_t rot;
    if (ImuPreproc_BuildRot(&cfg->mount, &rot) != 0)
    {
        return LIB_IMU_PREPROC_ERR_ARG;
    }

    /* ---- 标定表：整份拷贝（NULL = 完全不修正） ---- */
    LibImuCalibLoad(&inst->gyro_calib, (cfg->calib != NULL) ? &cfg->calib->gyro : NULL);
    LibImuCalibLoad(&inst->acc_calib, (cfg->calib != NULL) ? &cfg->calib->acc : NULL);
    inst->temp_ref = (cfg->calib != NULL) ? cfg->calib->temp_ref : 0.0f;

    inst->temp_lpf_alpha = temp_lpf_alpha;
    inst->acc_ref_g = acc_ref_g;
    inst->acc_gate_tol = acc_gate_tol;
    inst->r_inflate_max = r_inflate_max;
    inst->dt_max = dt_max;
    inst->gyro_gate = cfg->gyro_gate;

    inst->rot = rot;
    inst->pos = cfg->mount.pos;
    inst->alpha_lpf_rc = cfg->mount.alpha_lpf_rc;
    inst->alpha_limit = cfg->mount.alpha_limit;
    inst->inited = 1u;

    /* 温度低通、α 差分、最近输出全部重来 */
    LibImuPreprocReset(inst);
    return LIB_IMU_PREPROC_OK;
}

void LibImuPreprocReset(LibImuPreproc_Instance_s *inst)
{
    if (inst == NULL)
    {
        return;
    }
    inst->gyro_prev = (vector3_t){0.0f, 0.0f, 0.0f};
    inst->alpha_lpf = (vector3_t){0.0f, 0.0f, 0.0f};
    inst->gyro_prev_valid = 0u;
    inst->alpha_valid = 0u;
    inst->temp_filt = 0.0f;
    inst->temp_valid = 0u;
    ImuPreproc_ZeroOutput(&inst->out);
}

LibImuPreproc_Status_e LibImuPreprocUpdate(LibImuPreproc_Instance_s *inst, const LibImuPreproc_Input_s *in, LibImuPreproc_Output_s *out)
{
    if ((inst == NULL) || (in == NULL) || (out == NULL))
    {
        if (out != NULL)
        {
            ImuPreproc_ZeroOutput(out);
        }
        return LIB_IMU_PREPROC_ERR_ARG;
    }
    if (inst->inited == 0u)
    {
        ImuPreproc_ZeroOutput(out);
        return LIB_IMU_PREPROC_ERR_NOT_INIT;
    }

    /* ---- 数值合法性（器件级）：NaN/Inf 与负 dt 一律拒绝，且**不推进任何状态** ----
     * 门限（③）不在这里：|acc| 偏离 g 是"这帧好不好用"，不是"这帧是不是坏的"，
     * 它只出指标（tilt_meas_ok / r_inflate），不改变本帧的可用性。 */
    const vector3_t gyro_raw = {in->gyro_raw[0], in->gyro_raw[1], in->gyro_raw[2]};
    const vector3_t acc_raw = {in->acc_raw[0], in->acc_raw[1], in->acc_raw[2]};
    if ((ImuPreproc_VecFinite(gyro_raw) == 0u) || (ImuPreproc_VecFinite(acc_raw) == 0u) || (isfinite(in->dt) == 0))
    {
        ImuPreproc_ZeroOutput(out);
        return LIB_IMU_PREPROC_ERR_NOT_FINITE;
    }
    if (in->dt < 0.0f)
    {
        ImuPreproc_ZeroOutput(out);
        return LIB_IMU_PREPROC_ERR_ARG;
    }

    /* ---- 温度低通：原始温度不进输出（那是 VOFA/终端的事），补偿只用滤过的版本 ----
     * 首次拿到有效温度直接装载：否则滤波器从 0 冷启动会产生一段假 ΔT
     * （几十度 × 温度系数）导致零偏阶跃。NaN 自比较为假，故 isfinite 即有效。 */
    if (isfinite(in->temp) != 0)
    {
        if (inst->temp_valid == 0u)
        {
            inst->temp_filt = in->temp;
            inst->temp_valid = 1u;
        }
        else
        {
            inst->temp_filt += inst->temp_lpf_alpha * (in->temp - inst->temp_filt);
        }
    }
    const float dT = (inst->temp_valid != 0u) ? (inst->temp_filt - inst->temp_ref) : 0.0f;

    /* 本帧生效零偏：标定值 + 温漂项。逐轴、传感器系 —— 必须在旋转之前算出。 */
    float gyro_bias[LIB_IMU_AXIS_NUM];
    float acc_bias[LIB_IMU_AXIS_NUM];
    LibImuCalibBias(&inst->gyro_calib, dT, gyro_bias);
    LibImuCalibBias(&inst->acc_calib, dT, acc_bias);

    /* ---- ① 标定：传感器系内 零偏 → 非正交 → 尺度 ---- */
    float gyro_cal[LIB_IMU_AXIS_NUM];
    float acc_cal[LIB_IMU_AXIS_NUM];
    LibImuCalibCorrect(in->gyro_raw, gyro_bias, &inst->gyro_calib, gyro_cal);
    LibImuCalibCorrect(in->acc_raw, acc_bias, &inst->acc_calib, acc_cal);

    /* dt 钳位：任务被拖长/时间戳异常时宁可少积分，也不要让 α 差分爆掉。
     * 输出里给的是钳位后的值，即"本帧实际用了多少时间"。 */
    float dt = in->dt;
    if (dt > inst->dt_max)
    {
        dt = inst->dt_max;
    }

    /* ---- ② 安装矩阵 + 杆臂（顺序：先旋转 → 再差分/限幅/低通 → 最后补杆臂）---- */
    const vector3_t gyro_s = {gyro_cal[0], gyro_cal[1], gyro_cal[2]};
    const vector3_t acc_s = {acc_cal[0], acc_cal[1], acc_cal[2]};
    const vector3_t gyro_t = Lib_Math_Mat3MulVec3(inst->rot, gyro_s);
    const vector3_t acc_t = Lib_Math_Mat3MulVec3(inst->rot, acc_s);
    if ((ImuPreproc_VecFinite(gyro_t) == 0u) || (ImuPreproc_VecFinite(acc_t) == 0u))
    {
        ImuPreproc_ZeroOutput(out);
        return LIB_IMU_PREPROC_ERR_NOT_FINITE;
    }

    /* 角加速度：dt > 0 才更新；首拍只播种 gyro_prev，alpha 保持 0 */
    if (dt > 0.0f)
    {
        if (inst->gyro_prev_valid != 0u)
        {
            vector3_t alpha_raw = Lib_Math_Vec3Scale(Lib_Math_Vec3Sub(gyro_t, inst->gyro_prev), 1.0f / dt);
            if (ImuPreproc_VecFinite(alpha_raw) == 0u)
            {
                ImuPreproc_ZeroOutput(out);
                return LIB_IMU_PREPROC_ERR_NOT_FINITE;
            }
            if (inst->alpha_limit > 0.0f)
            {
                alpha_raw.x = Lib_Math_Clamp(alpha_raw.x, -inst->alpha_limit, inst->alpha_limit);
                alpha_raw.y = Lib_Math_Clamp(alpha_raw.y, -inst->alpha_limit, inst->alpha_limit);
                alpha_raw.z = Lib_Math_Clamp(alpha_raw.z, -inst->alpha_limit, inst->alpha_limit);
            }

            const float k = dt / (inst->alpha_lpf_rc + dt);
            inst->alpha_lpf.x += (alpha_raw.x - inst->alpha_lpf.x) * k;
            inst->alpha_lpf.y += (alpha_raw.y - inst->alpha_lpf.y) * k;
            inst->alpha_lpf.z += (alpha_raw.z - inst->alpha_lpf.z) * k;
            inst->alpha_valid = 1u;
        }
        inst->gyro_prev = gyro_t;
        inst->gyro_prev_valid = 1u;
    }

    /* 杆臂补偿：a_O = a_I − α×r − ω×(ω×r) */
    const vector3_t centripetal = Lib_Math_Vec3Cross(gyro_t, Lib_Math_Vec3Cross(gyro_t, inst->pos));
    const vector3_t tangential = Lib_Math_Vec3Cross(inst->alpha_lpf, inst->pos);
    const vector3_t acc_t_out = Lib_Math_Vec3Sub(Lib_Math_Vec3Sub(acc_t, tangential), centripetal);

    /* ---- ③ 质量指标：只算、不改数据 ----
     * |acc| 用**杆臂补偿之后**的模长：离心项也是真实比力的一部分，先门限后补偿
     * 会在高速偏航时把好帧误判成"被加速度污染"。 */
    const float acc_norm = Lib_Math_Vec3Length(acc_t_out);
    const float acc_dev_g = acc_norm - inst->acc_ref_g;

    /* 连续放大：偏离越大越不信。超出门限就钳在 1+max（此时 tilt_meas_ok=0，
     * 下游本来就该跳过或按上限处理，再放大没有意义）。 */
    const float q = Lib_Math_Fabs(acc_dev_g) / inst->acc_gate_tol;
    float r_inflate = 1.0f + inst->r_inflate_max * q * q;
    if (r_inflate > (1.0f + inst->r_inflate_max))
    {
        r_inflate = 1.0f + inst->r_inflate_max;
    }

    const uint8_t valid = (in->valid != 0u) ? 1u : 0u;

    /* ---- 输出快照 ---- */
    inst->out.gyro[0] = gyro_t.x;
    inst->out.gyro[1] = gyro_t.y;
    inst->out.gyro[2] = gyro_t.z;
    inst->out.acc[0] = acc_t_out.x;
    inst->out.acc[1] = acc_t_out.y;
    inst->out.acc[2] = acc_t_out.z;
    inst->out.alpha[0] = inst->alpha_lpf.x;
    inst->out.alpha[1] = inst->alpha_lpf.y;
    inst->out.alpha[2] = inst->alpha_lpf.z;
    inst->out.gyro_sensor[0] = gyro_cal[0];
    inst->out.gyro_sensor[1] = gyro_cal[1];
    inst->out.gyro_sensor[2] = gyro_cal[2];
    inst->out.acc_sensor[0] = acc_cal[0];
    inst->out.acc_sensor[1] = acc_cal[1];
    inst->out.acc_sensor[2] = acc_cal[2];
    for (uint8_t i = 0; i < LIB_IMU_AXIS_NUM; i++)
    {
        inst->out.gyro_bias[i] = gyro_bias[i];
        inst->out.acc_bias[i] = acc_bias[i];
    }

    inst->out.temp_filt = (inst->temp_valid != 0u) ? inst->temp_filt : NAN;
    inst->out.dt = dt;
    inst->out.acc_norm = acc_norm;
    inst->out.acc_dev_g = acc_dev_g;
    inst->out.r_inflate = r_inflate;
    /* 腿臂/离心门限：角速度超过门限时 acc 已经不是重力参考（见 Config.gyro_gate） */
    uint8_t tilt_ok = (uint8_t)((valid != 0u) && (Lib_Math_Fabs(acc_dev_g) < inst->acc_gate_tol));
    if ((inst->gyro_gate > 0.0f) && (Lib_Math_Vec3Length(gyro_t) > inst->gyro_gate))
    {
        tilt_ok = 0u;
    }
    inst->out.tilt_meas_ok = tilt_ok;
    inst->out.valid = valid;
    inst->out.fresh = (uint8_t)((valid != 0u) && (dt > 0.0f));

    *out = inst->out;
    return LIB_IMU_PREPROC_OK;
}

#endif /* LIB_IMU_PREPROC_USED */
