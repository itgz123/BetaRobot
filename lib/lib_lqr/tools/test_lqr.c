#include "lib_lqr.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define COUNT(array) (sizeof(array) / sizeof((array)[0]))

static void TestScalar(void)
{
    const LibLqrConfig_s cfg = {.state_dim = 1, .input_dim = 1};
    const float unit = 1.0f;
    LibLqrDesign_s design = {&unit, &unit, &unit, &unit, 100, 1e-12};
    double workspace[LIB_LQR_SOLVER_SIZE(1, 1)];
    uint32_t iterations;
    float gain = -1.0f;
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), &gain, &iterations) == LIB_LQR_OK);
    assert(iterations > 1 && iterations < design.max_iterations);
    assert(fabsf(gain - (sqrtf(5.0f) - 1.0f) / 2.0f) < 1e-6f);

    LibLqrInstance_s controller = {0};
    float storage[LIB_LQR_RUNTIME_SIZE(1, 0)], output;
    assert(LibLqrInit(&controller, &cfg, &gain, storage, COUNT(storage)) == LIB_LQR_OK);
    assert(LibLqrCalculate(&controller, &unit, NULL, NULL, &output) == LIB_LQR_OK);
    assert(output == -gain);

    const float previous = gain;
    design.max_iterations = 1;
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), &gain, &iterations) == LIB_LQR_ERR_CONVERGENCE);
    assert(iterations == 1 && gain == previous);
    design.max_iterations = 100;
    const float zero = 0.0f;
    design.input_weight = &zero;
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), &gain, NULL) == LIB_LQR_ERR_WEIGHT);
    design.input_weight = &unit;
    design.state_weight = &zero;
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), &gain, NULL) == LIB_LQR_ERR_UNSTABLE);
    assert(gain == previous);
}

static void TestCoupledInputs(void)
{
    const LibLqrConfig_s cfg = {.state_dim = 2, .input_dim = 2};
    const float transition[] = {1, 0.1f, 0.05f, 0.9f}, input[] = {1, 0.1f, 0, 0.5f};
    const float weight[] = {3, 0.2f, 0.2f, 1}, effort[] = {2, 0.3f, 0.3f, 1};
    LibLqrDesign_s design = {transition, input, weight, effort, 500, 1e-12};
    double workspace[LIB_LQR_SOLVER_SIZE(2, 2)];
    float gain[4];
    const float expected[] = {0.68411313f, 0.04434395f, 0.04621966f, 0.63707248f};
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), gain, NULL) == LIB_LQR_OK);
    for (size_t index = 0; index < COUNT(gain); ++index)
        assert(fabsf(gain[index] - expected[index]) < 1e-6f);
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace) - 1, gain, NULL) == LIB_LQR_ERR_SIZE);
    design.state_weight = (float[]){1, 2, 2, 1};
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), gain, NULL) == LIB_LQR_ERR_WEIGHT);
    design.state_weight = (float[]){1, 0, 1, 1};
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), gain, NULL) == LIB_LQR_ERR_WEIGHT);
    design.state_weight = (float[]){1, 0, 0, 0};
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), gain, NULL) == LIB_LQR_OK);
    design.input_matrix = (float[]){1, 2, 3, NAN};
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), gain, NULL) == LIB_LQR_ERR_NUMERIC);
}

static void TestLqiTracking(void)
{
    const float map[] = {1, 0};
    const LibLqrConfig_s cfg = {.state_dim = 2, .input_dim = 1, .integral_dim = 1, .dt = 0.002f, .integral_map = map};
    const float transition[] = {1, 0.002f, 0, 1}, input[] = {0.0001f, 0.1f};
    const float weight[] = {4, 0, 0, 0, 1, 0, 0, 0, 2}, effort = 0.5f;
    const LibLqrDesign_s design = {transition, input, weight, &effort, 20000, 1e-11};
    double workspace[LIB_LQR_SOLVER_SIZE(3, 1)];
    uint32_t iterations;
    float gain[3];
    assert(LibLqrSolveGain(&cfg, &design, workspace, COUNT(workspace), gain, &iterations) == LIB_LQR_OK);
    printf("500 Hz LQI: %u iterations, K = [%.7f %.7f %.7f]\n", (unsigned)iterations, gain[0], gain[1], gain[2]);
    assert(fabsf(gain[0] - 3.46423688f) < 1e-5f);
    assert(fabsf(gain[1] - 1.36598529f) < 1e-5f);
    assert(fabsf(gain[2] - 1.85876036f) < 1e-5f);

    LibLqrInstance_s controller;
    float storage[LIB_LQR_RUNTIME_SIZE(1, 1)], output;
    const float reference[] = {1, 0};
    float state[] = {0, 0};
    assert(LibLqrInit(&controller, &cfg, gain, storage, COUNT(storage)) == LIB_LQR_OK);
    for (unsigned step = 0; step < 10000; ++step)
    {
        assert(LibLqrCalculate(&controller, state, reference, NULL, &output) == LIB_LQR_OK);
        const float torque = output + 0.15f;
        state[0] += cfg.dt * state[1] + input[0] * torque;
        state[1] += input[1] * torque;
    }
    assert(fabsf(state[0] - reference[0]) < 1e-4f && fabsf(state[1]) < 1e-4f);
    assert(fabsf(output + 0.15f) < 1e-4f);
}

static void TestRuntime(void)
{
    const float map[] = {1, 0, 1, -1}, integral_limit[] = {0.25f, 1}, output_limit[] = {3, 10};
    LibLqrConfig_s cfg = {2, 2, 2, 0.5f, map, integral_limit, output_limit};
    const float gain[] = {2, 0, 1, 0, 0, 1, 0, 2};
    const float state[] = {3, 2}, reference[] = {1, 1}, ff[] = {0.5f, 1};
    float storage[LIB_LQR_RUNTIME_SIZE(2, 2)], output[2];
    LibLqrInstance_s controller = {0};
    assert(LibLqrCalculate(&controller, state, reference, ff, output) == LIB_LQR_ERR_ARG);
    assert(LibLqrInit(&controller, &cfg, gain, storage, COUNT(storage) - 1) == LIB_LQR_ERR_SIZE);
    assert(LibLqrInit(&controller, &cfg, gain, storage, COUNT(storage)) == LIB_LQR_OK);
    assert(LibLqrCalculate(&controller, state, reference, ff, output) == LIB_LQR_OK);
    assert(output[0] == -3 && output[1] == 0);
    assert(storage[0] == 0.25f && storage[1] == 0.5f);
    assert(LibLqrCalculate(&controller, state, reference, (float[]){1, NAN}, output) == LIB_LQR_ERR_NUMERIC);
    assert(output[0] == -3 && output[1] == 0 && storage[1] == 0.5f);
    assert(LibLqrCalculate(&controller, reference, reference, NULL, output) == LIB_LQR_OK);
    assert(output[0] == -0.25f && output[1] == -1);
    LibLqrReset(&controller);
    assert(storage[0] == 0 && storage[1] == 0);
    cfg.dt = 0;
    assert(LibLqrInit(&controller, &cfg, gain, storage, COUNT(storage)) == LIB_LQR_ERR_ARG);
}

int main(void)
{
    TestScalar();
    TestCoupledInputs();
    TestLqiTracking();
    TestRuntime();
    return 0;
}
