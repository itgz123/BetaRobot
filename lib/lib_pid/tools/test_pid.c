#include "lib_pid.h"
#include <assert.h>
#include <math.h>

static void TestProportionalOnMeasurement(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {.kp = 3.0f, .config_mask = PID_ENABLE_PROPORTIONAL_ON_MEAS};
    LibPIDInit(&pid, &config);
    assert(LibPIDCalculate(&pid, 2.0f, 2.0f, 0.0f, 0.0f) == -6.0f);
    assert(LibPIDCalculate(&pid, 20.0f, 2.0f, 0.0f, 0.002f) == -6.0f);
    assert(LibPIDCalculate(&pid, 20.0f, -1.0f, 0.0f, 0.001f) == 3.0f);
    assert(LibPIDCalculate(&pid, 20.0f, -1.0f, 0.0f, 0.1f) == 3.0f);
}

static void TestIPD(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {.kp = 3.0f, .ki = 2.0f, .kd = 0.5f, .config_mask = PID_ENABLE_PROPORTIONAL_ON_MEAS | PID_ENABLE_DERIVATIVE_ON_MEAS};
    LibPIDInit(&pid, &config);
    LibPIDCalculate(&pid, 2.0f, 2.0f, 0.0f, 0.0f);
    float output = LibPIDCalculate(&pid, 6.0f, 2.0f, 0.0f, 0.125f);
    assert(pid.p_out == -6.0f && pid.i_out == 1.0f && pid.d_out == 0.0f && output == -5.0f);
    output = LibPIDCalculate(&pid, 6.0f, 3.0f, 0.0f, 0.25f);
    assert(pid.p_out == -9.0f && pid.i_out == 2.5f && pid.d_out == -2.0f && output == -8.5f);
}

static void TestIndependentMasks(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {.kp = 3.0f, .kd = 0.5f};
    LibPIDInit(&pid, &config);
    LibPIDCalculate(&pid, 2.0f, 2.0f, 0.0f, 0.0f);
    assert(LibPIDCalculate(&pid, 6.0f, 2.0f, 0.0f, 0.25f) == 20.0f);
    config.config_mask = PID_ENABLE_PROPORTIONAL_ON_MEAS;
    LibPIDInit(&pid, &config);
    LibPIDCalculate(&pid, 2.0f, 2.0f, 0.0f, 0.0f);
    assert(LibPIDCalculate(&pid, 6.0f, 2.0f, 0.0f, 0.25f) == 2.0f);
}

static void TestIntegralLimit(float direction)
{
    PIDInstance pid;
    const PID_Init_Config_s config = {.ki = 1.0f, .integral_limit = 0.2f, .config_mask = PID_ENABLE_INTEGRAL_LIMIT};
    LibPIDInit(&pid, &config);
    pid.i_out = direction * 0.18f;
    LibPIDCalculate(&pid, direction, 0.0f, 0.0f, 0.015f);
    assert(fabsf(pid.i_out - direction * 0.195f) < 1e-6f);
    LibPIDCalculate(&pid, direction, 0.0f, 0.0f, 0.015f);
    assert(pid.i_out == direction * 0.2f);
    assert(fabsf(pid.i_term - direction * 0.005f) < 1e-6f);
    LibPIDCalculate(&pid, direction, 0.0f, 0.0f, 0.015f);
    assert(pid.i_out == direction * 0.2f && pid.i_term == 0.0f);
    LibPIDCalculate(&pid, -direction, 0.0f, 0.0f, 0.015f);
    assert(fabsf(pid.i_out - direction * 0.185f) < 1e-6f);
}

static void TestIntegralFreeze(float direction)
{
    PIDInstance pid;
    const PID_Init_Config_s config = {
        .ki = 1.0f, .integral_limit = 1.0f, .out_min = -2.0f, .out_max = 2.0f, .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_OUTPUT_LIMIT};
    LibPIDInit(&pid, &config);
    const float feedforward = direction * 3.0f;
    assert(LibPIDCalculate(&pid, direction, 0.0f, feedforward, 0.25f) == direction * 2.0f);
    assert(pid.i_out == 0.0f && pid.i_term == 0.0f);
    LibPIDCalculate(&pid, -direction, 0.0f, feedforward, 0.25f);
    assert(pid.i_out == -direction * 0.25f);
    LibPIDCalculate(&pid, direction, 0.0f, feedforward, 0.25f);
    assert(pid.i_out == -direction * 0.25f && pid.i_term == 0.0f);
    LibPIDCalculate(&pid, direction, 0.0f, 0.0f, 0.25f);
    assert(pid.i_out == 0.0f);
}

static void TestFinalSaturation(float direction)
{
    PIDInstance pid;
    const PID_Init_Config_s config = {.ki = 1.0f, .integral_limit = 0.5f, .config_mask = PID_ENABLE_INTEGRAL_LIMIT};
    LibPIDInit(&pid, &config);
    pid.i_out = direction * 0.25f;
    LibPIDCalculate(&pid, direction, 0.0f, 0.0f, 0.125f);
    LibPIDTrackSaturation(&pid, direction * 1.125f, direction, 0.0f);
    assert(pid.i_out == direction * 0.25f && pid.i_term == 0.0f);

    LibPIDCalculate(&pid, direction, 0.0f, 0.0f, 0.125f);
    LibPIDTrackSaturation(&pid, direction * 1.0625f, direction, 2.0f);
    assert(pid.i_out == direction * 0.25f && pid.i_term == 0.0f);

    LibPIDCalculate(&pid, direction, 0.0f, 0.0f, 0.125f);
    LibPIDTrackSaturation(&pid, direction * 1.625f, direction, 2.0f);
    assert(pid.i_out == direction * 0.125f && pid.i_term == -direction * 0.125f);
    LibPIDCalculate(&pid, -direction, 0.0f, 0.0f, 0.125f);
    LibPIDTrackSaturation(&pid, direction * 1.5f, direction, 0.0f);
    assert(pid.i_out == 0.0f && pid.i_term == -direction * 0.125f);

    LibPIDCalculate(&pid, direction, 0.0f, 0.0f, 0.125f);
    LibPIDTrackSaturation(&pid, direction, direction, 2.0f);
    assert(pid.i_out == direction * 0.125f);
    LibPIDCalculate(&pid, 0.0f, 0.0f, 0.0f, 0.0f);
    LibPIDTrackSaturation(&pid, direction * 10.0f, direction, 2.0f);
    assert(pid.i_out == direction * 0.125f);
    LibPIDCalculate(&pid, 0.0f, 0.0f, 0.0f, 0.125f);
    LibPIDTrackSaturation(&pid, direction * 10.0f, direction, 2.0f);
    assert(pid.i_out == -direction * config.integral_limit);
}

static void TestCurrentDerivativeSaturation(void)
{
    PIDInstance pid;
    const PID_Init_Config_s config = {.ki = 1.0f,
                                      .kd = 1.0f,
                                      .integral_limit = 1.0f,
                                      .out_min = -2.0f,
                                      .out_max = 2.0f,
                                      .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_OUTPUT_LIMIT | PID_ENABLE_TRAPEZOID_INTEGRAL};
    LibPIDInit(&pid, &config);
    assert(LibPIDCalculate(&pid, 1.0f, 0.0f, 0.0f, 0.25f) == 2.0f);
    assert(pid.i_out == 0.0f);
    assert(LibPIDCalculate(&pid, 1.0f, 0.0f, 0.0f, 0.25f) == 0.25f);
    assert(pid.i_out == 0.25f);
}

int main(void)
{
    TestProportionalOnMeasurement();
    TestIPD();
    TestIndependentMasks();
    TestIntegralLimit(1.0f);
    TestIntegralLimit(-1.0f);
    TestIntegralFreeze(1.0f);
    TestIntegralFreeze(-1.0f);
    TestFinalSaturation(1.0f);
    TestFinalSaturation(-1.0f);
    TestCurrentDerivativeSaturation();
}
