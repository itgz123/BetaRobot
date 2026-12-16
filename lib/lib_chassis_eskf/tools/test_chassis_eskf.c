/**
 * @file test_chassis_eskf.c
 * @brief lib_chassis_eskf 主机端测试：4 舵轮真值轨迹 + 通用轮型/无效轮/最大维度
 *
 * 覆盖：
 *   1) 4 舵轮 + 6 轴 IMU 真值轨迹（加速/转弯/LF 打滑）：ESKF 速度/姿态/置信度，
 *      A（ESKF）在打滑段 vx 应优于 B（有效轮正解）；
 *   2) 无效轮：LF 缺反馈时 fwd_valid 仍可由其余 3 舵轮求出，LF 输出 conf=0；
 *   3) 通用轮型/轮数：4 全向、4 麦轮、3 全向、8 舵轮，检查维度与正解；
 *   4) 每个静态实例的实际 n/m 与 Init 运行时配置一致。
 *
 * 输出：generic_sim.csv（t, truth, A, B, conf, fwd/gate/residual）。
 * 编译见同目录 test_chassis_eskf.sh。
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lib_chassis.h"
#include "lib_chassis_eskf.h"

#define SIM_DT 0.002f
#define SIM_T 10.0f
#define SIM_STEPS ((int)(SIM_T / SIM_DT) + 1)

#define SIM_G 9.80665f
#define SIM_HALF_LEN 0.1535f
#define SIM_HALF_WIDTH 0.1535f
#define SIM_WHEEL_R 0.05025f

/*============================ 确定性噪声 ============================*/
static uint32_t s_rng = 0x12345678u;
static float RandU(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return (float)(s_rng >> 8) * (1.0f / 16777216.0f);
}
static float RandN(void)
{
    float u1 = RandU();
    if (u1 < 1.0e-7f)
        u1 = 1.0e-7f;
    const float u2 = RandU();
    return sqrtf(-2.0f * logf(u1)) * cosf(6.28318530717958647692f * u2);
}

/*============================ 真值轨迹 ============================*/
typedef struct
{
    float vx;
    float vy;
    float w;
    float ax;
} TruthTwist_s;

static void TruthGet(float t, TruthTwist_s *tr)
{
    tr->vy = 0.0f;
    tr->w = 0.0f;

    if (t < 1.0f)
    {
        tr->vx = 0.0f;
        tr->ax = 0.0f;
    }
    else if (t < 3.0f)
    {
        tr->vx = t - 1.0f;
        tr->ax = 1.0f;
    }
    else if (t < 8.0f)
    {
        tr->vx = 2.0f;
        tr->ax = 0.0f;
    }
    else if (t < 9.0f)
    {
        tr->vx = 2.0f - 2.0f * (t - 8.0f);
        tr->ax = -2.0f;
    }
    else
    {
        tr->vx = 0.0f;
        tr->ax = 0.0f;
    }

    if (t < 3.8f)
        tr->w = 0.0f;
    else if (t < 4.0f)
        tr->w = (t - 3.8f) / 0.2f;
    else if (t < 5.8f)
        tr->w = 1.0f;
    else if (t < 6.0f)
        tr->w = (6.0f - t) / 0.2f;
    else
        tr->w = 0.0f;
}

static float TruthSlipLF(float t)
{
    return (t >= 6.5f && t < 7.5f) ? 0.6f : 0.0f;
}

/*============================ 指标 ============================*/
#define SEG_NUM 5
typedef struct
{
    int n;
    double se_avx, se_avy, se_aw;
    double se_bvx, se_bvy, se_bw;
    double se_aroll, se_apitch, se_ayaw;
    double sum_conf_lf;
    float min_conf_lf;
} SegStat_s;

static SegStat_s s_stat[SEG_NUM];

static void StatInit(void)
{
    memset(s_stat, 0, sizeof(s_stat));
    for (int i = 0; i < SEG_NUM; i++)
        s_stat[i].min_conf_lf = 1.0f;
}

static void StatAddTruth(int seg,
                         float avx, float avy, float aw,
                         float bvx, float bvy, float bw,
                         float aroll, float apitch, float ayaw,
                         float truth_vx, float truth_vy, float truth_w,
                         float conf_lf)
{
    if (seg < 0 || seg >= SEG_NUM)
        return;
    SegStat_s *s = &s_stat[seg];
    s->n++;
    s->se_avx += (double)((avx - truth_vx) * (avx - truth_vx));
    s->se_avy += (double)((avy - truth_vy) * (avy - truth_vy));
    s->se_aw += (double)((aw - truth_w) * (aw - truth_w));
    s->se_bvx += (double)((bvx - truth_vx) * (bvx - truth_vx));
    s->se_bvy += (double)((bvy - truth_vy) * (bvy - truth_vy));
    s->se_bw += (double)((bw - truth_w) * (bw - truth_w));
    s->se_aroll += (double)(aroll * aroll);
    s->se_apitch += (double)(apitch * apitch);
    s->se_ayaw += (double)(ayaw * ayaw);
    s->sum_conf_lf += (double)conf_lf;
    if (conf_lf < s->min_conf_lf)
        s->min_conf_lf = conf_lf;
}

static double Rms(double se, int n)
{
    return (n > 0) ? sqrt(se / (double)n) : 0.0;
}

/*============================ 公共几何 ============================*/
static void MakeRect4(LibChassisConfig_s *cc,
                      LibChassisWheelKind_e kind,
                      const float mount[4],
                      const float roller[4],
                      float half_len,
                      float half_width,
                      float radius)
{
    memset(cc, 0, sizeof(*cc));
    cc->num = 4u;
    const float px[4] = {half_len, -half_len, -half_len, half_len};
    const float py[4] = {half_width, half_width, -half_width, -half_width};
    for (uint8_t i = 0; i < 4u; i++)
    {
        cc->wheel[i].x = px[i];
        cc->wheel[i].y = py[i];
        cc->wheel[i].mount_angle = mount[i];
        cc->wheel[i].roller_angle = roller[i];
        cc->wheel[i].radius = radius;
        cc->wheel[i].kind = kind;
    }
}

static void MakeRudder4(LibChassisConfig_s *cc)
{
    const float mount[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float roller[4] = {1.57079632679f, 1.57079632679f, 1.57079632679f, 1.57079632679f};
    MakeRect4(cc, LIB_CHASSIS_WHEEL_RUDDER, mount, roller, SIM_HALF_LEN, SIM_HALF_WIDTH, SIM_WHEEL_R);
}

/*============================ 静态实例 ============================*/
LIB_CHASSIS_ESKF_INSTANCE_DEF(g_sim, 4, 4);
LIB_CHASSIS_ESKF_INSTANCE_DEF(g_omni4, 4, 0);
LIB_CHASSIS_ESKF_INSTANCE_DEF(g_mec4, 4, 0);
LIB_CHASSIS_ESKF_INSTANCE_DEF(g_omni3, 3, 0);
LIB_CHASSIS_ESKF_INSTANCE_DEF(g_rudder8, 8, 8);

/*============================ 通用配置/正解测试 ============================*/
/**
 * @brief 给定轮型配置，用 LibChassisInverse 生成有符号轮速，喂给观测器，
 *        检查 fwd 是否还原 twist，以及维度/有效位是否正确。
 */
static int RunTwistCase(const char *name,
                        LibChassisEskfInstance_s *e,
                        const LibChassisConfig_s *cc,
                        uint8_t expected_wheels,
                        uint8_t expected_rudders,
                        vector3_t twist,
                        int expect_fwd_valid)
{
    LibChassisInstance_s kin;
    if (LibChassisInit(&kin, cc) != 0)
    {
        printf("FAIL %-10s LibChassisInit\n", name);
        return 1;
    }

    LibChassisEskfConfig_s cfg;
    LibChassisEskfDefaultConfig(&cfg);
    cfg.chassis = *cc;
    cfg.gravity_mps2 = SIM_G;
    if (LibChassisEskfInit(e, &cfg) != 0)
    {
        printf("FAIL %-10s LibChassisEskfInit\n", name);
        return 1;
    }

    LibChassisRef_s ref;
    memset(&ref, 0, sizeof(ref));
    LibChassisInverse(&kin, twist, &ref);

    LibChassisState_s st;
    memset(&st, 0, sizeof(st));
    for (uint8_t i = 0; i < cc->num; i++)
    {
        st.steer_angle[i] = (cc->wheel[i].kind == LIB_CHASSIS_WHEEL_RUDDER) ? ref.steer_target[i] : cc->wheel[i].mount_angle;
        st.wheel_speed[i] = ref.wheel_speed[i];
    }

    LibImuPreproc_Output_s imu;
    memset(&imu, 0, sizeof(imu));
    imu.valid = 1u;
    imu.tilt_meas_ok = 1u;
    imu.r_inflate = 1.0f;
    imu.acc[2] = SIM_G;

    uint8_t valid[LIB_CHASSIS_ESKF_MAX_WHEEL];
    for (uint8_t i = 0; i < LIB_CHASSIS_ESKF_MAX_WHEEL; i++)
        valid[i] = 1u;

    const LibChassisEskfInput_s in = {.imu = &imu, .chassis_state = &st, .wheel_valid = valid};
    for (int k = 0; k < 30; k++)
        LibChassisEskfUpdate(e, &in, SIM_DT);

    const LibChassisEskfData_s d = LibChassisEskfGetData(e);
    const float err = fmaxf(fmaxf(fabsf(d.fwd_vx - twist.x), fabsf(d.fwd_vy - twist.y)), fabsf(d.fwd_w - twist.z));

    int fail = 0;
    if ((d.wheel_num != expected_wheels) || (d.row_num != expected_wheels + expected_rudders) ||
        (d.state_num != 6u + expected_wheels) || (d.meas_num != 4u + 2u * expected_wheels + expected_rudders))
    {
        printf("FAIL %-10s dims n/row/state/meas=%u/%u/%u/%u\n", name, d.wheel_num, d.row_num, d.state_num, d.meas_num);
        fail = 1;
    }
    if ((d.fwd_valid != 0u) != (expect_fwd_valid != 0))
    {
        printf("FAIL %-10s fwd_valid=%u (expected %d)\n", name, d.fwd_valid, expect_fwd_valid);
        fail = 1;
    }
    if ((expect_fwd_valid != 0) && !(err < 2.0e-3f))
    {
        printf("FAIL %-10s fwd=(%.5f,%.5f,%.5f) truth=(%.5f,%.5f,%.5f) err=%.5f\n", name, d.fwd_vx, d.fwd_vy, d.fwd_w, twist.x, twist.y, twist.z, err);
        fail = 1;
    }
    printf("%s %-10s n=%u row=%u state=%u meas=%u fwd_valid=%u fwd=(%.4f,%.4f,%.4f) truth=(%.4f,%.4f,%.4f)\n",
           fail ? "FAIL" : "PASS", name, d.wheel_num, d.row_num, d.state_num, d.meas_num, d.fwd_valid, d.fwd_vx, d.fwd_vy, d.fwd_w, twist.x, twist.y, twist.z);
    return fail;
}

/*============================ 主流程 ============================*/
int main(int argc, char **argv)
{
    const char *csv_path = (argc > 1) ? argv[1] : "generic_sim.csv";
    float wheel_scale = 1.0f;
    if (argc > 2)
    {
        wheel_scale = (float)atof(argv[2]);
        if (!(wheel_scale > 0.5f) || !(wheel_scale < 1.5f))
            wheel_scale = 1.0f;
    }

    FILE *fc = fopen(csv_path, "w");
    if (fc == NULL)
    {
        fprintf(stderr, "无法打开输出文件: %s\n", csv_path);
        return 1;
    }
    fprintf(fc, "t,truth_vx,truth_vy,truth_w,truth_yaw,A_vx,A_vy,A_w,A_roll,A_pitch,A_yaw,"
                "B_vx,B_vy,B_w,conf_LF,conf_LB,conf_RB,conf_RF,fwd_valid,acc_gate,wheel_valid\n");

    LibChassisConfig_s cc;
    MakeRudder4(&cc);
    LibChassisInstance_s kin;
    if (LibChassisInit(&kin, &cc) != 0)
    {
        fprintf(stderr, "LibChassisInit failed\n");
        return 1;
    }

    LibChassisEskfConfig_s cfg;
    LibChassisEskfDefaultConfig(&cfg);
    cfg.chassis = cc;
    cfg.gravity_mps2 = SIM_G;
    if (LibChassisEskfInit(&g_sim, &cfg) != 0)
    {
        fprintf(stderr, "LibChassisEskfInit failed\n");
        return 1;
    }

    StatInit();
    LibChassisState_s state;
    memset(&state, 0, sizeof(state));

    float yaw = 0.0f;
    float max_vx_err_a_slip = 0.0f;
    float max_vx_err_b_slip = 0.0f;
    const float fn_meas[4] = {34.0f, 34.0f, 33.0f, 35.0f};
    int fn_bad = 0;

    for (int k = 0; k < SIM_STEPS; k++)
    {
        const float t = (float)k * SIM_DT;
        TruthTwist_s tr;
        TruthGet(t, &tr);
        const float slip_lf = TruthSlipLF(t);
        const quaternion_t q_truth = Lib_Math_EulerToQuat((euler_t){.roll = 0.0f, .pitch = 0.0f, .yaw = yaw});

        LibImuPreproc_Output_s imu;
        memset(&imu, 0, sizeof(imu));
        imu.valid = 1u;
        imu.gyro[0] = 0.006f * RandN();
        imu.gyro[1] = 0.006f * RandN();
        imu.gyro[2] = tr.w + 0.006f * RandN();
        imu.acc[0] = tr.ax + 0.05f * RandN();
        imu.acc[1] = tr.w * tr.vx + 0.05f * RandN();
        imu.acc[2] = SIM_G + 0.05f * RandN();
        const float acc_n = sqrtf(imu.acc[0] * imu.acc[0] + imu.acc[1] * imu.acc[1] + imu.acc[2] * imu.acc[2]);
        imu.tilt_meas_ok = (uint8_t)(fabsf(acc_n - SIM_G) < 1.5f);
        imu.r_inflate = 1.0f;

        const vector3_t twist = {.x = tr.vx, .y = tr.vy, .z = tr.w};
        LibChassisRef_s ref;
        memset(&ref, 0, sizeof(ref));
        LibChassisInverse(&kin, twist, &ref);

        for (uint8_t i = 0; i < 4u; i++)
        {
            state.steer_angle[i] = ref.steer_target[i] + 0.0005f * RandN();
            state.wheel_speed[i] = ref.wheel_speed[i] * wheel_scale + 0.01f * RandN();
            if (i == 0u)
                state.wheel_speed[i] += slip_lf / SIM_WHEEL_R;
        }

        uint8_t valid[4] = {1, 1, 1, 1};
        LibChassisEskfInput_s in = {
            .imu = &imu,
            .chassis_state = &state,
            .wheel_valid = valid,
            .fn_static = fn_meas,
            .fn_static_valid = 1u,
            .has_q_seed = 1u,
            .q_seed = q_truth,
        };
        LibChassisEskfUpdate(&g_sim, &in, SIM_DT);
        const LibChassisEskfData_s obs = LibChassisEskfGetData(&g_sim);
        if ((obs.support_valid == 0u) || (fabsf(obs.fn_static[0] - fn_meas[0]) > 1.0e-3f) ||
            (fabsf(obs.fn_dynamic[0] - fn_meas[0] * obs.conf[0]) > 1.0e-3f))
            fn_bad = 1;

        fprintf(fc, "%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                    "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%u,%u,1\n",
                t, tr.vx, tr.vy, tr.w, yaw,
                obs.vx, obs.vy, obs.w, obs.euler.roll, obs.euler.pitch, obs.euler.yaw,
                obs.fwd_vx, obs.fwd_vy, obs.fwd_w,
                obs.conf[0], obs.conf[1], obs.conf[2], obs.conf[3],
                (unsigned)obs.fwd_valid, (unsigned)obs.acc_gate_on);

        if (t >= 1.0f)
        {
            const float yaw_err = Lib_Math_WrapAngleNegPIToPI(obs.euler.yaw - yaw);
            StatAddTruth(0, obs.vx, obs.vy, obs.w, obs.fwd_vx, obs.fwd_vy, obs.fwd_w,
                         obs.euler.roll, obs.euler.pitch, yaw_err, tr.vx, tr.vy, tr.w, obs.conf[0]);
            if (t >= 6.0f && t < 6.5f)
                StatAddTruth(1, obs.vx, obs.vy, obs.w, obs.fwd_vx, obs.fwd_vy, obs.fwd_w,
                             obs.euler.roll, obs.euler.pitch, yaw_err, tr.vx, tr.vy, tr.w, obs.conf[0]);
            if (t >= 6.6f && t < 7.4f)
            {
                StatAddTruth(2, obs.vx, obs.vy, obs.w, obs.fwd_vx, obs.fwd_vy, obs.fwd_w,
                             obs.euler.roll, obs.euler.pitch, yaw_err, tr.vx, tr.vy, tr.w, obs.conf[0]);
                const float ea = fabsf(obs.vx - tr.vx);
                const float eb = fabsf(obs.fwd_vx - tr.vx);
                if (ea > max_vx_err_a_slip)
                    max_vx_err_a_slip = ea;
                if (eb > max_vx_err_b_slip)
                    max_vx_err_b_slip = eb;
            }
            if (t >= 7.6f && t < 8.0f)
                StatAddTruth(3, obs.vx, obs.vy, obs.w, obs.fwd_vx, obs.fwd_vy, obs.fwd_w,
                             obs.euler.roll, obs.euler.pitch, yaw_err, tr.vx, tr.vy, tr.w, obs.conf[0]);
            if (t >= 4.2f && t < 5.8f)
                StatAddTruth(4, obs.vx, obs.vy, obs.w, obs.fwd_vx, obs.fwd_vy, obs.fwd_w,
                             obs.euler.roll, obs.euler.pitch, yaw_err, tr.vx, tr.vy, tr.w, obs.conf[0]);
        }

        yaw += tr.w * SIM_DT;
    }
    fclose(fc);

    static const char *seg_name[SEG_NUM] = {"ALL(t>=1s)", "PRE 6.0-6.5", "SLIP 6.6-7.4", "POST 7.6-8.0", "TURN 4.2-5.8"};
    printf("=== lib_chassis_eskf simulation (4 rudder + 6-axis IMU) ===\n");
    printf("csv: %s\n", csv_path);
    printf("seg             n     RMS(A-truth) vx/vy/w        RMS(B-truth) vx/vy/w         conf_LF min/mean\n");
    for (int s = 0; s < SEG_NUM; s++)
    {
        const SegStat_s *st = &s_stat[s];
        printf("%-13s %5d   %.4f %.4f %.4f      %.4f %.4f %.4f       %.3f / %.3f\n",
               seg_name[s], st->n,
               Rms(st->se_avx, st->n), Rms(st->se_avy, st->n), Rms(st->se_aw, st->n),
               Rms(st->se_bvx, st->n), Rms(st->se_bvy, st->n), Rms(st->se_bw, st->n),
               st->min_conf_lf, (st->n > 0) ? (float)(st->sum_conf_lf / st->n) : 0.0f);
    }
    printf("slip max |vx err|: A=%.4f m/s, B=%.4f m/s\n", max_vx_err_a_slip, max_vx_err_b_slip);
    printf("turn roll/pitch/yaw RMS: %.4f / %.4f / %.4f rad\n",
           Rms(s_stat[4].se_aroll, s_stat[4].n), Rms(s_stat[4].se_apitch, s_stat[4].n), Rms(s_stat[4].se_ayaw, s_stat[4].n));

    int fail = 0;
    if (s_stat[2].min_conf_lf > 0.5f)
    {
        printf("FAIL: slip conf_LF did not drop (min=%.3f)\n", s_stat[2].min_conf_lf);
        fail = 1;
    }
    if (fabsf(wheel_scale - 1.0f) < 1.0e-3f)
    {
        if (max_vx_err_a_slip > max_vx_err_b_slip)
        {
            printf("FAIL: ESKF slip vx error > forward-kinematics vx error\n");
            fail = 1;
        }
    }
    if (s_stat[0].se_aroll / (s_stat[0].n ? s_stat[0].n : 1) > 0.01 * 0.01)
    {
        printf("FAIL: roll RMS too large\n");
        fail = 1;
    }
    if (fn_bad != 0)
    {
        printf("FAIL: Fn_static input / Fn_dynamic=Fn_static*conf mismatch\n");
        fail = 1;
    }

    /* ---- 通用轮型/轮数 ---- */
    vector3_t tw = {.x = 0.5f, .y = -0.2f, .z = 1.0f};
    const float omni_mount[4] = {0.0f, 1.57079632679f, 3.14159265359f, -1.57079632679f};
    const float omni_roller[4] = {1.57079632679f, 1.57079632679f, 1.57079632679f, 1.57079632679f};
    LibChassisConfig_s omni4;
    MakeRect4(&omni4, LIB_CHASSIS_WHEEL_OMNI, omni_mount, omni_roller, SIM_HALF_LEN, SIM_HALF_WIDTH, SIM_WHEEL_R);
    fail |= RunTwistCase("omni4", &g_omni4, &omni4, 4, 0, tw, 1);

    const float mech_mount[4] = {0.78539816339f, 2.35619449019f, -2.35619449019f, -0.78539816339f};
    const float mech_roller[4] = {0.78539816339f, 0.78539816339f, -0.78539816339f, -0.78539816339f};
    LibChassisConfig_s mec4;
    MakeRect4(&mec4, LIB_CHASSIS_WHEEL_MECANUM, mech_mount, mech_roller, SIM_HALF_LEN, SIM_HALF_WIDTH, SIM_WHEEL_R);
    fail |= RunTwistCase("mecanum4", &g_mec4, &mec4, 4, 0, tw, 1);

    LibChassisConfig_s omni3;
    memset(&omni3, 0, sizeof(omni3));
    omni3.num = 3u;
    const float r3 = 0.15f;
    const float p3x[3] = {r3, -0.5f * r3, -0.5f * r3};
    const float p3y[3] = {0.0f, 0.86602540378f * r3, -0.86602540378f * r3};
    const float a3[3] = {1.57079632679f, 3.66519142919f, -0.52359877560f};
    for (uint8_t i = 0; i < 3u; i++)
    {
        omni3.wheel[i].x = p3x[i];
        omni3.wheel[i].y = p3y[i];
        omni3.wheel[i].mount_angle = a3[i];
        omni3.wheel[i].roller_angle = 1.57079632679f;
        omni3.wheel[i].radius = SIM_WHEEL_R;
        omni3.wheel[i].kind = LIB_CHASSIS_WHEEL_OMNI;
    }
    fail |= RunTwistCase("omni3", &g_omni3, &omni3, 3, 0, tw, 1);

    LibChassisConfig_s rudder8;
    memset(&rudder8, 0, sizeof(rudder8));
    rudder8.num = 8u;
    for (uint8_t i = 0; i < 8u; i++)
    {
        const float a = (float)i * 0.78539816339f;
        rudder8.wheel[i].x = 0.22f * cosf(a);
        rudder8.wheel[i].y = 0.22f * sinf(a);
        rudder8.wheel[i].mount_angle = 0.0f;
        rudder8.wheel[i].roller_angle = 1.57079632679f;
        rudder8.wheel[i].radius = SIM_WHEEL_R;
        rudder8.wheel[i].kind = LIB_CHASSIS_WHEEL_RUDDER;
    }
    fail |= RunTwistCase("rudder8", &g_rudder8, &rudder8, 8, 8, tw, 1);

    /* ---- 无效轮：LF 缺反馈时其余 3 舵轮仍能正解，LF 输出 conf=0 ---- */
    LibChassisEskfConfig_s cfg4;
    LibChassisEskfDefaultConfig(&cfg4);
    cfg4.chassis = cc;
    cfg4.gravity_mps2 = SIM_G;
    if (LibChassisEskfInit(&g_sim, &cfg4) != 0)
    {
        printf("FAIL invalid-wheel init\n");
        fail = 1;
    }
    else
    {
        LibImuPreproc_Output_s imu;
        memset(&imu, 0, sizeof(imu));
        imu.valid = 1u;
        imu.tilt_meas_ok = 1u;
        imu.r_inflate = 1.0f;
        imu.acc[2] = SIM_G;
        LibChassisState_s st;
        memset(&st, 0, sizeof(st));
        uint8_t valid[4] = {1, 1, 1, 1};
        float fn_inv[4] = {34.0f, 34.0f, 34.0f, 34.0f};
        LibChassisEskfInput_s in = {.imu = &imu, .chassis_state = &st, .wheel_valid = valid,
                                    .fn_static = fn_inv, .fn_static_valid = 1u};
        for (int k = 0; k < 20; k++)
            LibChassisEskfUpdate(&g_sim, &in, SIM_DT);
        valid[0] = 0u;
        for (int k = 0; k < 5; k++)
            LibChassisEskfUpdate(&g_sim, &in, SIM_DT);
        const LibChassisEskfData_s d = LibChassisEskfGetData(&g_sim);
        const int ok = (d.wheel_valid[0] == 0u) && (d.fwd_valid != 0u) && (d.conf[0] == 0.0f) &&
                       (d.wheel_valid[1] != 0u) && (d.wheel_valid[2] != 0u) && (d.wheel_valid[3] != 0u) &&
                       (d.support_valid != 0u) && (d.fn_static[0] > 33.9f) && (d.fn_dynamic[0] == 0.0f);
        printf("%s invalid-LF: fwd_valid=%u wheel_valid=%u%u%u%u conf=%.3f %.3f %.3f %.3f fn_static=%.2f fn_dyn=%.2f\n",
               ok ? "PASS" : "FAIL", d.fwd_valid, d.wheel_valid[0], d.wheel_valid[1], d.wheel_valid[2], d.wheel_valid[3],
               d.conf[0], d.conf[1], d.conf[2], d.conf[3], d.fn_static[0], d.fn_dynamic[0]);
        if (!ok)
            fail = 1;
    }

    if (fail == 0)
    {
        printf("PASS\n");
        return 0;
    }
    printf("FAIL\n");
    return 1;
}
