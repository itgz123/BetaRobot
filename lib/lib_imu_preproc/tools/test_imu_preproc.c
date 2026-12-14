/**
 * @file test_imu_preproc.c
 * @brief lib_imu_preproc PC 端单元测试
 *
 * 覆盖：配置校验与 Init 失败不改实例、恒等链路、标定顺序（零偏→非正交→尺度）、
 *       温补播种与保持、dt==0 保持 α / dt 钳位、杆臂向心项与切向项符号、
 *       质量指标（acc_dev_g / r_inflate / tilt_meas_ok）与"门限不改数据"、
 *       错误输入不污染状态、实车倒装安装矩阵。
 *
 * 构建/运行见同目录 test_imu_preproc.sh（退出码 0 = 全部 PASS）。
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "lib_imu_preproc.h"

#define G 9.80665f

static int s_fail;

static void check(int cond, const char *msg)
{
    if (cond != 0)
    {
        printf("ok   : %s\n", msg);
    }
    else
    {
        printf("FAIL : %s\n", msg);
        s_fail++;
    }
}

static void check_near(float got, float want, float tol, const char *msg)
{
    if (fabsf(got - want) > tol)
    {
        printf("FAIL : %s (got %.6f want %.6f)\n", msg, (double)got, (double)want);
        s_fail++;
    }
    else
    {
        printf("ok   : %s\n", msg);
    }
}

static void check_nan(float got, const char *msg)
{
    check(isnan(got) != 0, msg);
}

/*============================ 构造辅助 ============================*/

static LibImuPreproc_Mount_s MountIdentity(void)
{
    LibImuPreproc_Mount_s m = {0};
    m.x_axis = (vector3_t){1.0f, 0.0f, 0.0f};
    m.y_axis = (vector3_t){0.0f, 1.0f, 0.0f};
    m.z_axis = (vector3_t){0.0f, 0.0f, 1.0f};
    return m;
}

/* Rz90：IMU x 轴 → 目标 +y，IMU y 轴 → 目标 −x */
static LibImuPreproc_Mount_s MountRz90(void)
{
    LibImuPreproc_Mount_s m = {0};
    m.x_axis = (vector3_t){0.0f, 1.0f, 0.0f};
    m.y_axis = (vector3_t){-1.0f, 0.0f, 0.0f};
    m.z_axis = (vector3_t){0.0f, 0.0f, 1.0f};
    return m;
}

/* 实车倒装（robot_def.h 的 CHASSIS_IMU_*）：x→+x，y→−y，z→−z */
static LibImuPreproc_Mount_s MountChassisActual(void)
{
    LibImuPreproc_Mount_s m = {0};
    m.x_axis = (vector3_t){1.0f, 0.0f, 0.0f};
    m.y_axis = (vector3_t){0.0f, -1.0f, 0.0f};
    m.z_axis = (vector3_t){0.0f, 0.0f, -1.0f};
    return m;
}

static LibImuPreproc_Input_s Input(float gx, float gy, float gz, float ax, float ay, float az, float dt, float temp)
{
    LibImuPreproc_Input_s in = {0};
    in.gyro_raw[0] = gx;
    in.gyro_raw[1] = gy;
    in.gyro_raw[2] = gz;
    in.acc_raw[0] = ax;
    in.acc_raw[1] = ay;
    in.acc_raw[2] = az;
    in.dt = dt;
    in.temp = temp;
    in.valid = 1u;
    return in;
}

static LibImuPreproc_Config_s CfgIdentity(void)
{
    LibImuPreproc_Config_s c = {0};
    c.mount = MountIdentity();
    return c;
}

/*============================ [1] 配置校验 ============================*/

static void TestInitValidation(void)
{
    printf("\n[1] init / config validation\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();

    check(LibImuPreprocInit(NULL, &cfg) == LIB_IMU_PREPROC_ERR_ARG, "init NULL inst rejected");
    check(LibImuPreprocInit(&inst, NULL) == LIB_IMU_PREPROC_ERR_ARG, "init NULL cfg rejected");

    cfg.temp_lpf_alpha = 1.5f;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_ERR_ARG, "alpha > 1 rejected");

    cfg = CfgIdentity();
    cfg.temp_lpf_alpha = NAN;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_ERR_ARG, "NaN alpha rejected (不被 0=缺省 吞掉)");

    cfg = CfgIdentity();
    cfg.acc_gate_tol = -1.0f;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_ERR_ARG, "negative gate tol rejected");

    /* 非正交的安装矩阵：由本模块的 Init 拒绝 */
    cfg = CfgIdentity();
    cfg.mount.y_axis = (vector3_t){0.5f, 0.5f, 0.0f};
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_ERR_ARG, "non-orthogonal mount rejected");

    /* 反射（det = −1）：必须拒绝，否则叉乘方向会整体反掉 */
    cfg = CfgIdentity();
    cfg.mount.z_axis = (vector3_t){0.0f, 0.0f, -1.0f};
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_ERR_ARG, "reflection (det=-1) rejected");

    /* 未 Init 就 Update */
    LibImuPreproc_Instance_s raw_inst;
    memset(&raw_inst, 0, sizeof(raw_inst));
    LibImuPreproc_Output_s out;
    const LibImuPreproc_Input_s in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&raw_inst, &in, &out) == LIB_IMU_PREPROC_ERR_NOT_INIT, "update before init rejected");
    check(out.valid == 0u, "output invalid after NOT_INIT");
    check_nan(out.temp_filt, "output temp_filt NAN after NOT_INIT");
}

/*============================ [2] 恒等链路 ============================*/

static void TestIdentityPassThrough(void)
{
    printf("\n[2] identity link (no calib, identity mount)\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init ok");

    LibImuPreproc_Output_s out;
    const LibImuPreproc_Input_s in = Input(0.1f, -0.2f, 0.3f, 0.0f, 0.0f, G, 0.002f, 25.0f);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update ok");

    check_near(out.gyro[0], 0.1f, 1e-6f, "gyro.x passthrough");
    check_near(out.gyro[1], -0.2f, 1e-6f, "gyro.y passthrough");
    check_near(out.gyro[2], 0.3f, 1e-6f, "gyro.z passthrough");
    check_near(out.acc[2], G, 1e-4f, "acc.z passthrough (比力，不扣重力)");
    check_near(out.acc_norm, G, 1e-4f, "acc_norm == g");
    check_near(out.acc_dev_g, 0.0f, 1e-4f, "acc_dev_g == 0");
    check_near(out.r_inflate, 1.0f, 1e-4f, "r_inflate == 1");
    check(out.tilt_meas_ok == 1u, "tilt_meas_ok == 1");
    check(out.valid == 1u && out.fresh == 1u, "valid && fresh");
    check_near(out.dt, 0.002f, 1e-9f, "dt echoed");
    check_near(out.temp_filt, 25.0f, 1e-6f, "temp_filt == 25 (首次直接装载)");
    check_near(out.alpha[2], 0.0f, 1e-9f, "alpha == 0 on first sample (只播种)");
}

/*============================ [3] 标定顺序 ============================*/

static void TestCalibOrder(void)
{
    printf("\n[3] calibration order (bias → misalign → scale)\n");

    /* 3.1 零偏在旋转之前：先扣成 0.5，再被 Rz90 转成目标系 +y */
    static const LibImuCalib_s calib_bias = {.gyro = {.bias = {0.5f, 0.0f, 0.0f}}};
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    cfg.mount = MountRz90();
    cfg.calib = &calib_bias;
    cfg.dt_max = 0.01f;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init Rz90 + bias");

    LibImuPreproc_Output_s out;
    LibImuPreproc_Input_s in = Input(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update Rz90");
    check_near(out.gyro[0], 0.0f, 1e-6f, "bias removed then rotated: gyro.x == 0");
    check_near(out.gyro[1], 0.5f, 1e-6f, "bias removed then rotated: gyro.y == 0.5");
    check_near(out.gyro_bias[0], 0.5f, 1e-7f, "reported gyro_bias.x == 0.5");
    /* 传感器系量不换帧：与 gyro_bias 同系，给标定脚本用 */
    check_near(out.gyro_sensor[0], 0.5f, 1e-6f, "gyro_sensor.x stays in sensor frame (calibrated)");
    check_near(out.gyro_sensor[1], 0.0f, 1e-6f, "gyro_sensor.y == 0 (not rotated)");

    /* 3.2 非正交 → 尺度：raw.x=1, raw.y=1, misalign.xy=0.1 → 0.9 → /2 = 0.45
     *     若顺序颠倒（先除尺度再去非正交）会得到 0.5−0.1 = 0.40，测试锁死 0.45 */
    LibImuCalib_s calib_ms = {0};
    calib_ms.gyro.misalign[0] = 0.1f; /* xy */
    calib_ms.gyro.scale[0] = 2.0f;
    cfg = CfgIdentity();
    cfg.calib = &calib_ms;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init misalign+scale");
    in = Input(1.0f, 1.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update misalign+scale");
    check_near(out.gyro[0], 0.45f, 1e-6f, "(1 - 0.1*1)/2 == 0.45");
    check_near(out.gyro[1], 1.0f, 1e-6f, "y untouched");

    /* 3.3 acc 用同一套标定（acc 零偏必须先扣，否则 |acc| 判据被带偏） */
    LibImuCalib_s calib_acc = {0};
    calib_acc.acc.bias[2] = 1.0f; /* acc 原始 z 偏了 +1 */
    cfg = CfgIdentity();
    cfg.calib = &calib_acc;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init acc bias");
    in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G + 1.0f, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update acc bias");
    check_near(out.acc_norm, G, 1e-4f, "acc bias removed → |acc| == g");
    check_near(out.acc_dev_g, 0.0f, 1e-4f, "acc_dev_g == 0 after bias");
    check(out.tilt_meas_ok == 1u, "tilt_meas_ok after acc bias");

    /* 3.4 CalibLoad：NULL = 全 0 + scale 归一成 1 */
    LibImuCalib_Axis_s axis;
    LibImuCalibLoad(&axis, NULL);
    check(axis.bias[0] == 0.0f && axis.scale[0] == 1.0f && axis.scale[2] == 1.0f, "CalibLoad(NULL): zeros + scale 1");
}

/*============================ [4] 温补 ============================*/

static void TestTempCompensation(void)
{
    printf("\n[4] temperature compensation\n");

    LibImuCalib_s calib = {0};
    calib.temp_ref = 25.0f;
    calib.gyro.bias[0] = 0.01f;
    calib.gyro.bias_tempco[0] = 0.001f; /* +1 mrad/s per ℃ */

    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    cfg.calib = &calib;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init");

    LibImuPreproc_Output_s out;

    /* 4.1 还没有温度：ΔT=0，按标定值原样生效 */
    LibImuPreproc_Input_s in = Input(0.02f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update no temp");
    check_near(out.gyro_bias[0], 0.01f, 1e-7f, "no temp → bias == calib");
    check_nan(out.temp_filt, "no temp → temp_filt NAN");

    /* 4.2 首个有效温度 35℃：直接装载，不发生 LPF 冷启动阶梯 */
    in = Input(0.02f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, 35.0f);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update 35C");
    check_near(out.temp_filt, 35.0f, 1e-6f, "first valid temp seeded directly");
    check_near(out.gyro_bias[0], 0.02f, 1e-7f, "bias = 0.01 + 0.001*(35-25)");
    check_near(out.gyro[0], 0.0f, 1e-6f, "raw 0.02 - bias 0.02 == 0");

    /* 4.3 温度断流：保持上次滤波值，ΔT 不跳变 */
    in = Input(0.02f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update temp NAN");
    check_near(out.temp_filt, 35.0f, 1e-6f, "temp_filt held");
    check_near(out.gyro_bias[0], 0.02f, 1e-7f, "bias held");

    /* 4.4 LPF：alpha 默认 0.01，一次 45℃ 只走 1% */
    in = Input(0.02f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, 45.0f);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update 45C");
    check_near(out.temp_filt, 35.1f, 1e-3f, "LPF alpha 0.01 → 35.1");

    /* 4.5 Reset 后回到"没有温度"状态 */
    LibImuPreprocReset(&inst);
    in = Input(0.02f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update after reset");
    check_nan(out.temp_filt, "reset → temp_filt NAN");
    check_near(out.gyro_bias[0], 0.01f, 1e-7f, "reset → ΔT back to 0");
}

/*============================ [5] dt 契约 ============================*/

static void TestDtContract(void)
{
    printf("\n[5] dt contract (dt==0 / clamp)\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    cfg.dt_max = 0.01f;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init");

    LibImuPreproc_Output_s out;

    /* 播种 */
    LibImuPreproc_Input_s in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "seed");
    const float alpha_seed = out.alpha[2];

    /* 陀螺阶跃：α 出现 */
    in = Input(0.0f, 0.0f, 0.2f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "step");
    check_near(out.alpha[2], 100.0f, 1e-3f, "alpha.z = 0.2/0.002 = 100");

    /* dt==0：不积分、fresh=0、α 保持、样本照常重发 */
    in = Input(0.0f, 0.0f, 0.2f, 0.0f, 0.0f, G, 0.0f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "dt==0");
    check(out.fresh == 0u, "dt==0 → fresh == 0");
    check(out.valid == 1u, "dt==0 → valid == 1");
    check_near(out.dt, 0.0f, 1e-9f, "dt==0 → out.dt == 0");
    check_near(out.alpha[2], 100.0f, 1e-3f, "dt==0 → alpha held");
    check_near(out.gyro[2], 0.2f, 1e-6f, "dt==0 → gyro re-emitted");
    check(alpha_seed == 0.0f, "seed alpha was 0");

    /* dt 超上限：钳位到 dt_max，且 α 用钳位后的 dt 算 */
    in = Input(0.0f, 0.0f, 0.4f, 0.0f, 0.0f, G, 1.0f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "huge dt");
    check_near(out.dt, 0.01f, 1e-9f, "dt clamped to dt_max");
    check_near(out.alpha[2], (0.4f - 0.2f) / 0.01f, 1e-2f, "alpha uses clamped dt");
}

/*============================ [6] α 限幅 / 低通 ============================*/

static void TestAlphaFilter(void)
{
    printf("\n[6] alpha clamp / low-pass\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    cfg.mount.alpha_limit = 50.0f;
    cfg.mount.alpha_lpf_rc = 0.01f;
    cfg.dt_max = 0.01f;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init alpha_limit=50 rc=0.01");

    LibImuPreproc_Output_s out;
    LibImuPreproc_Input_s in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "seed");

    /* 阶跃 0.2 rad/s / 2ms → 原始 α=100 → 限幅 50 → 低通 k=dt/(rc+dt)=1/6 → 8.3333 */
    in = Input(0.0f, 0.0f, 0.2f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "step");
    check_near(out.alpha[2], 50.0f / 6.0f, 1e-4f, "alpha clamped to 50 then LPF 1/6");

    /* 稳定后 α 回 0（差分不再变化，低通逐拍衰减） */
    uint8_t steady_ok = 1u;
    for (int i = 0; i < 60; i++)
    {
        if (LibImuPreprocUpdate(&inst, &in, &out) != LIB_IMU_PREPROC_OK)
        {
            steady_ok = 0u;
        }
    }
    check(steady_ok == 1u, "steady iterations ok");
    check_near(out.alpha[2], 0.0f, 1e-2f, "alpha decays to 0 when gyro stops changing");
}

/*============================ [6.5] 角速度门限 ============================*/

static void TestGyroGate(void)
{
    printf("\n[6.5] gyro-rate gate\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    cfg.gyro_gate = 1.0f;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init gyro_gate=1.0");

    LibImuPreproc_Output_s out;
    /* 干净重力 + 慢转：放行 */
    LibImuPreproc_Input_s in = Input(0.0f, 0.0f, 0.5f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "slow spin");
    check(out.tilt_meas_ok == 1u, "|w|=0.5 < 1.0 -> tilt_meas_ok");

    /* 干净重力 + 快转：拒绝 */
    in = Input(0.0f, 0.0f, 2.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "fast spin");
    check(out.tilt_meas_ok == 0u, "|w|=2.0 > 1.0 -> tilt_meas_ok=0");
    check(out.valid == 1u, "fast spin 仍 valid（数据不丢）");

    /* 关掉门限（0 = 不启用）后快转也放行 */
    cfg.gyro_gate = 0.0f;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init gyro_gate=0");
    in = Input(0.0f, 0.0f, 2.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "gate off");
    check(out.tilt_meas_ok == 1u, "gate off -> fast spin 仍 tilt_meas_ok");
}

/*============================ [7] 杆臂 ============================*/

static void TestLeverArm(void)
{
    printf("\n[7] lever arm (centripetal / tangential)\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    cfg.mount.pos = (vector3_t){1.0f, 0.0f, 0.0f}; /* r 沿 +x，1m 便于手算 */
    cfg.dt_max = 0.01f;
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init r=(1,0,0)");

    LibImuPreproc_Output_s out;

    /* 6.1 纯偏航 ω=(0,0,2)：ω×(ω×r) = (-4,0,0) → acc 应被推出 +x 4 m/s² */
    LibImuPreproc_Input_s in = Input(0.0f, 0.0f, 2.0f, 0.0f, 0.0f, G, 0.01f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "seed omega");
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "steady omega");
    check_near(out.alpha[2], 0.0f, 1e-6f, "steady → alpha 0");
    check_near(out.acc[0], 4.0f, 1e-4f, "centripetal -ω×(ω×r) → +4");
    check_near(out.acc[2], G, 1e-3f, "z untouched");
    check_near(out.acc_norm, sqrtf(4.0f * 4.0f + G * G), 1e-3f, "acc_norm includes centripetal");

    /* 6.2 角加速度：ω 从 2 → 2.1（dt=0.01）→ α=(0,0,10)
     *     α×r = (0,10,0) → acc.y = −10；同时向心项用新 ω：(4.41,0,0) */
    in = Input(0.0f, 0.0f, 2.1f, 0.0f, 0.0f, G, 0.01f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "omega step");
    check_near(out.alpha[2], 10.0f, 1e-3f, "alpha.z = (2.1-2.0)/0.01");
    check_near(out.acc[0], 4.41f, 1e-3f, "centripetal with new omega (2.1²)");
    check_near(out.acc[1], -10.0f, 1e-3f, "tangential -α×r → -10");

    /* 6.3 r = 0（当前实车）时整步是恒等：离心/切向项都不出现 */
    cfg = CfgIdentity();
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init r=0");
    in = Input(0.0f, 0.0f, 2.0f, 0.0f, 0.0f, G, 0.01f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "r=0 seed");
    in = Input(0.0f, 0.0f, 2.1f, 0.0f, 0.0f, G, 0.01f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "r=0 step");
    check_near(out.acc[0], 0.0f, 1e-6f, "r=0 → no centripetal");
    check_near(out.acc[1], 0.0f, 1e-6f, "r=0 → no tangential");
}

/*============================ [7] 质量指标 ============================*/

static void TestQualityMetrics(void)
{
    printf("\n[8] quality metrics (gate 只出指标，不改数据)\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity(); /* 缺省 tol=3, max=10 */
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init");

    LibImuPreproc_Output_s out;

    /* 7.1 dev = 2 (< 3)：可信，r_inflate = 1 + 10*(2/3)² = 5.444 */
    LibImuPreproc_Input_s in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G + 2.0f, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "dev=2");
    check_near(out.acc_dev_g, 2.0f, 1e-4f, "acc_dev_g == 2");
    check_near(out.r_inflate, 1.0f + 10.0f * (2.0f / 3.0f) * (2.0f / 3.0f), 1e-3f, "r_inflate = 1+10*(2/3)²");
    check(out.tilt_meas_ok == 1u, "dev=2 → tilt_meas_ok");
    check_near(out.acc[2], G + 2.0f, 1e-4f, "acc 不被门限改写（仍然是比力）");
    check(out.valid == 1u, "dev=2 → valid 仍为 1");

    /* 7.2 dev = 4 (> 3)：tilt_meas_ok=0，r_inflate 钳在 11，但**数据照给** */
    in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G + 4.0f, 0.002f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "dev=4");
    check(out.tilt_meas_ok == 0u, "dev=4 → tilt_meas_ok == 0");
    check_near(out.r_inflate, 11.0f, 1e-4f, "r_inflate clamped to 1+max");
    check(out.valid == 1u, "dev=4 → valid 仍为 1（不丢帧）");
    check_near(out.acc[2], G + 4.0f, 1e-4f, "dev=4 → acc 未被清零");

    /* 7.3 acc 用杆臂补偿后的模长：离心项会让 |acc| 变大（不是误杀，是真比力） */
    cfg = CfgIdentity();
    cfg.mount.pos = (vector3_t){1.0f, 0.0f, 0.0f};
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init r=1");
    in = Input(0.0f, 0.0f, 2.0f, 0.0f, 0.0f, G, 0.01f, NAN);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "r=1 seed");
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "r=1 steady");
    check_near(out.acc_dev_g, sqrtf(4.0f * 4.0f + G * G) - G, 1e-3f, "dev 基于杆臂补偿后的 |acc|");

    /* 7.4 in.valid=0 → 不出 tilt_meas_ok（下游据此跳过，但数据仍然算出来） */
    cfg = CfgIdentity();
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init");
    in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, NAN);
    in.valid = 0u;
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "valid=0");
    check(out.valid == 0u && out.fresh == 0u, "in.valid=0 → out.valid=0, fresh=0");
    check(out.tilt_meas_ok == 0u, "in.valid=0 → tilt_meas_ok=0");
}

/*============================ [8] 错误输入 ============================*/

static void TestErrorInput(void)
{
    printf("\n[9] error input does not corrupt state\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init");

    LibImuPreproc_Output_s out;
    LibImuPreproc_Input_s in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, 30.0f);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "good sample");

    in = Input(NAN, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, 30.0f);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_ERR_NOT_FINITE, "NaN gyro rejected");
    check(out.valid == 0u, "NaN → out.valid=0");
    check_nan(out.temp_filt, "NaN → temp_filt NAN");

    in = Input(0.0f, 0.0f, 0.0f, INFINITY, 0.0f, G, 0.002f, 30.0f);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_ERR_NOT_FINITE, "Inf acc rejected");

    in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G, -0.001f, 30.0f);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_ERR_ARG, "negative dt rejected");

    /* 状态没被污染：温度低通仍在 30℃，下一帧正常出值 */
    in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, G, 0.002f, 30.0f);
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "recover after bad input");
    check(out.valid == 1u, "recover → valid");
    check_near(out.temp_filt, 30.0f, 1e-6f, "recover → temp_filt preserved");

    /* Init 失败不改动已有实例 */
    LibImuPreproc_Config_s bad = CfgIdentity();
    bad.mount.y_axis = (vector3_t){0.5f, 0.5f, 0.0f};
    check(LibImuPreprocInit(&inst, &bad) == LIB_IMU_PREPROC_ERR_ARG, "re-init with bad mount rejected");
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "old config still works");
    check_near(out.acc[2], G, 1e-4f, "old config still identity");
}

/*============================ [9] 实车倒装 ============================*/

static void TestActualMount(void)
{
    printf("\n[10] actual chassis mount (z 朝下)\n");
    LibImuPreproc_Instance_s inst;
    LibImuPreproc_Config_s cfg = CfgIdentity();
    cfg.mount = MountChassisActual();
    check(LibImuPreprocInit(&inst, &cfg) == LIB_IMU_PREPROC_OK, "init actual mount");

    /* 静止：IMU z 朝下 → 原始 acc.z 读到 −g；转完应为 +g */
    LibImuPreproc_Input_s in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -G, 0.002f, NAN);
    LibImuPreproc_Output_s out;
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update actual mount");
    check_near(out.acc[2], G, 1e-3f, "z down → acc.z == +g after mount");
    check_near(out.acc_dev_g, 0.0f, 1e-3f, "actual mount static → dev == 0");
    check(out.tilt_meas_ok == 1u, "actual mount static → tilt_meas_ok");

    /* 绕底盘 z 逆时针 1 rad/s：IMU 系里是 −z（y 也翻） */
    in = Input(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -G, 0.002f, NAN);
    in.gyro_raw[2] = -1.0f; /* IMU z 朝下 → 底盘 +z 对应 IMU −z */
    check(LibImuPreprocUpdate(&inst, &in, &out) == LIB_IMU_PREPROC_OK, "update yaw rate");
    check_near(out.gyro[2], 1.0f, 1e-6f, "yaw rate sign restored to chassis +z");
}

/*============================ main ============================*/

int main(void)
{
    printf("== lib_imu_preproc tests ==\n");
    TestInitValidation();
    TestIdentityPassThrough();
    TestCalibOrder();
    TestTempCompensation();
    TestDtContract();
    TestAlphaFilter();
    TestGyroGate();
    TestLeverArm();
    TestQualityMetrics();
    TestErrorInput();
    TestActualMount();

    printf("\n%s: %d failure(s)\n", (s_fail == 0) ? "PASS" : "FAIL", s_fail);
    return (s_fail == 0) ? 0 : 1;
}
