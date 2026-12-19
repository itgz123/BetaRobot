#include "lib_pid.h"
#include <assert.h>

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

int main(void)
{
    TestProportionalOnMeasurement();
    TestIPD();
    TestIndependentMasks();
}
