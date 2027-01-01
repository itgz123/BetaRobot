#include "lib_motor.h"
#include "drv_vofa.h"
#include <assert.h>
#include <math.h>

void VofaSetChannel(uint8_t channel, float value)
{
    (void)channel;
    (void)value;
}

void VofaSend(void) {}

static void Near(float value, float expected)
{
    assert(fabsf(value - expected) < 1.0e-5f);
}

static LibMotor_Config_s Config(void)
{
    return (LibMotor_Config_s){.loop_type = LIB_MOTOR_LOOP_ALL,
                              .pid = {{.kp = 2}, {.kp = 3}, {.kp = 4}}};
}

static void TestMasks(void)
{
    LibMotorInstance m;
    assert(LibMotorRegister(&m) == 0);
    LibMotorEnable(&m);
    LibMotor_Config_s cfg = Config();
    const LibMotorFeedback_s fb = {.position = 1, .speed = 2, .current = 3, .timestamp_us = 1};
    /* ref=5. 位置输出 8，串级速度输出 18，电流环输出 60。 */
    const float expected[8] = {5, 8, 9, 18, 8, 20, 24, 60};
    for (unsigned mask = 0; mask < 8; ++mask)
    {
        cfg.loop_type = (LibMotorLoop_e)mask;
        cfg.loop_mode = LIB_MOTOR_CASCADE;
        assert(!LibMotorConfig(&m, &cfg));
        Near(LibMotorSetRef(&m, 5, &fb, 0.001f), expected[mask]);
        cfg.loop_mode = LIB_MOTOR_PARALLEL;
        const int ret = LibMotorConfig(&m, &cfg);
        if (mask == 3 || mask == 7)
        {
            assert(ret == 0);
            Near(LibMotorSetRefWithSpeed(&m, 5, 4, &fb, 0.001f), mask == 3 ? 14 : 44);
            Near(LibMotorSetRef(&m, 5, &fb, 0.001f), mask == 3 ? 2 : -4);
        }
        else
        {
            assert(ret < 0);
            Near(LibMotorSetRef(&m, 5, &fb, 0.001f), expected[mask]);
        }
    }
    cfg.loop_type = (LibMotorLoop_e)8;
    cfg.loop_mode = LIB_MOTOR_CASCADE;
    assert(LibMotorConfig(&m, &cfg) < 0);
    cfg = Config();
    cfg.loop_mode = LIB_MOTOR_PARALLEL;
    cfg.parallel_current_limit = NAN;
    assert(LibMotorConfig(&m, &cfg) < 0);
    cfg.parallel_current_limit = 6;
    assert(!LibMotorConfig(&m, &cfg));
    Near(LibMotorSetRefWithSpeed(&m, 5, 4, &fb, 0.001f), 12); /* 4 * (6 - 3) */
    Near(LibMotorSetRefWithSpeed(&m, -5, -4, &fb, 0.001f), -36);
}

static void TestClocks(LibMotorLoopMode_e mode)
{
    LibMotorInstance m = {0};
    LibMotor_Config_s cfg = Config();
    cfg.loop_mode = mode;
    cfg.angle_div = 4;
    cfg.speed_div = 2;
    cfg.dt_max = 0.002f;
    cfg.stale_gap = 0.01f;
    const bool parallel = mode == LIB_MOTOR_PARALLEL;
    LibMotorFeedback_s fb = {.timestamp_us = 1000};
    assert(!LibMotorConfig(&m, &cfg));
    LibMotorEnable(&m);
    /* 连续调用 Enable 不重启分频。对同一反馈帧，控制时钟仍前进。 */
    Near(LibMotorSetRefWithSpeed(&m, 1, 2, &fb, 0.001f), parallel ? 32 : 48);
    LibMotorEnable(&m);
    Near(LibMotorSetRefWithSpeed(&m, 3, 4, &fb, 0.0015f), parallel ? 32 : 48);
    fb.current = 1;
    fb.timestamp_us += 2000;
    Near(LibMotorSetRefWithSpeed(&m, 3, 4, &fb, 0.001f), parallel ? 52 : 44);
    Near(m.pid[LIB_MOTOR_STAGE_SPEED].dt, 0.0025f);
    Near(m.pid[LIB_MOTOR_STAGE_ANGLE].dt, 0.001f);
    fb.current = 2;
    fb.timestamp_us += 1000;
    Near(LibMotorSetRefWithSpeed(&m, 3, 4, &fb, 0.003f), parallel ? 48 : 40);
    Near(m.pid[LIB_MOTOR_STAGE_CURRENT].dt, 0.002f);
    Near(LibMotorSetRefWithSpeed(&m, 3, 4, &fb, 0.001f), parallel ? 64 : 112);
    Near(m.pid[LIB_MOTOR_STAGE_ANGLE].dt, 0.0055f);
    Near(m.pid[LIB_MOTOR_STAGE_SPEED].dt, 0.003f);

    fb.timestamp_us += 20000;
    fb.current = 0;
    Near(LibMotorSetRef(&m, 1, &fb, 0.001f), parallel ? 8 : 24);
    Near(m.pid[LIB_MOTOR_STAGE_ANGLE].dt, 0.001f);
    Near(LibMotorSetRef(&m, 3, NULL, 0.001f), 0);
    Near(LibMotorSetRef(&m, 3, &fb, 0.001f), parallel ? 24 : 72);
    LibMotorDisable(&m);
    Near(LibMotorSetRef(&m, 1, &fb, 0.001f), 0);
    LibMotorEnable(&m);
    Near(LibMotorSetRef(&m, 1, &fb, 0.001f), parallel ? 8 : 24);
}

static void TestParallelIntegral(void)
{
    LibMotorInstance m = {0};
    LibMotor_Config_s cfg = {.loop_type = LIB_MOTOR_LOOP_ANGLE | LIB_MOTOR_LOOP_SPEED,
                            .loop_mode = LIB_MOTOR_PARALLEL, .angle_div = 3, .speed_div = 2,
                            .parallel_current_limit = 2, .pid = {{.ki = 100}, {.kp = 1, .ki = 100}}};
    const LibMotorFeedback_s fb = {.timestamp_us = 1};
    assert(!LibMotorConfig(&m, &cfg));
    LibMotorEnable(&m);
    Near(LibMotorSetRef(&m, 1, &fb, 0.001f), 0.1f);
    Near(LibMotorSetRefWithSpeed(&m, 1, 5, &fb, 0.001f), 0.1f);
    Near(LibMotorSetRefWithSpeed(&m, 1, 5, &fb, 0.001f), 2);
    Near(m.pid[0].i_out, 0.1f); /* 未更新的慢环不能撤回旧积分。 */
    Near(m.pid[1].i_out, 0);
    Near(LibMotorSetRefWithSpeed(&m, 1, 5, &fb, 0.001f), 2);
    Near(m.pid[0].i_out, 0.1f);
    Near(m.pid[1].i_out, 0);
}

static void TestWrapAndFeedforward(void)
{
    LibMotorInstance m = {0};
    float ff = 1;
    LibMotor_Config_s cfg = {.loop_type = LIB_MOTOR_LOOP_ANGLE | LIB_MOTOR_LOOP_SPEED,
                            .loop_mode = LIB_MOTOR_PARALLEL, .angle_div = 2,
                            .position_mode = LIB_MOTOR_POS_WRAP, .position_span = 6,
                            .angle_limit_min = -3, .angle_limit_max = 3,
                            .angle_feedforward_src = LIB_MOTOR_FF_EXTERNAL, .angle_feedforward_ptr = &ff,
                            .pid = {{.kp = 1, .kd = 0.01f, .config_mask = PID_ENABLE_DERIVATIVE_ON_MEAS}, {.kp = 1}}};
    LibMotorFeedback_s fb = {.timestamp_us = 1000, .position = 2.9f};
    assert(!LibMotorConfig(&m, &cfg));
    LibMotorEnable(&m);
    Near(LibMotorSetRef(&m, -2.9f, &fb, 0.001f), 1.2f);
    ff = 2;
    fb.timestamp_us += 1000;
    fb.position = -2.9f;
    Near(LibMotorSetRef(&m, -2.9f, &fb, 0.001f), 1.2f);
    Near((float)m.position_continuous, 3.1f);
    Near(LibMotorSetRef(&m, -2.9f, &fb, 0.001f), 1.0f);
    Near(m.pid[0].d_out, -1.0f);
}

int main(void)
{
    TestMasks();
    TestClocks(LIB_MOTOR_CASCADE);
    TestClocks(LIB_MOTOR_PARALLEL);
    TestParallelIntegral();
    TestWrapAndFeedforward();
}
