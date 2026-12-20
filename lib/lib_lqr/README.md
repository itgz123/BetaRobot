# 离散 LQR / LQI

`LIB_LQR_USED` 开启实现。纯 C，无堆分配、硬件依赖和全局运行状态。每个控制器单独持有运行区；只用预计算增益时不需要求解工作区。

## 约定

- 离散模型 `x[k+1] = A x[k] + B u[k]`。传入的是离散矩阵，不是连续模型的 `A、B`；`dt` 只用于积分增广。
- `n` 个状态、`m` 个输入、`p` 个积分误差，`d = n + p`。所有矩阵按行连续存储。`p = 0` 为 LQR，`p > 0` 为 LQI。
- `e = x - ref`，先算 `u[k] = ff - K [e[k]; z[k]]`，再算 `z[k+1] = z[k] + dt C e[k]`。`C` 每行选取一个积分误差，可以是状态的线性组合。
- `ref` 是完整状态参考，`ff` 是输入侧前馈，均可为 `NULL`。非零目标所需的平衡输入、轨迹前馈、角度包络和传感器有效性由调用方处理。
- `output_limit` 作用于叠加前馈后的输出，`integral_limit` 限制积分状态而不是积分力矩。两者均为可选的逐通道幅值；未实现基于执行器实际饱和的积分回算。

## 实时路径：直接使用已有 K

下面的参数只对应单元测试中的示例模型，不能当作实车整定值。LQR 只需省略积分相关字段，改用 `m × n` 的 K 和 `LIB_LQR_RUNTIME_SIZE(m, 0)`。

```c
#include "lib_lqr.h"

static const float position_map[] = {1, 0};
static const LibLqrConfig_s config = {
    .state_dim = 2, .input_dim = 1, .integral_dim = 1,
    .dt = 0.002f, .integral_map = position_map,
};
static const float gain[] = {3.4642370f, 1.3659853f, 1.8587604f};
static float storage[LIB_LQR_RUNTIME_SIZE(1, 1)];
static LibLqrInstance_s controller;

LibLqrStatus_e ExampleInit(void)
{
    return LibLqrInit(&controller, &config, gain, storage, LIB_LQR_RUNTIME_SIZE(1, 1));
}

LibLqrStatus_e ExampleStep(float position, float speed, float target, float *command)
{
    const float state[] = {position, speed};
    const float reference[] = {target, 0};
    return LibLqrCalculate(&controller, state, reference, NULL, command);
}
```

初始化成功后才可调用 `ExampleStep`。失能时调用 `LibLqrReset(&controller)` 清空积分。计算失败时输出保持调用前的值，调用者应走安全分支，不要继续发送旧命令。配置中的数组和增益按指针引用，不能使用已经退出作用域的局部数组。

## 非实时路径：从 A、B、Q、R 求 K

`LibLqrSolveGain` 对 LQI 自动构造 `A_aug = [A, 0; dt C, I]`、`B_aug = [B; 0]`。只传原始 `A[n×n]`、`B[n×m]`，但要给完整的 `Q[d×d]` 和 `R[m×m]`。`Q` 对称半正定，`R` 对称正定，增广系统应可稳定且代价能检测不稳定模态。

```c
static const float transition[] = {1, 0.002f, 0, 1};
static const float input[] = {0.0001f, 0.1f};
static const float weight[] = {4, 0, 0, 0, 1, 0, 0, 0, 2};
static const float effort[] = {0.5f};
static const LibLqrDesign_s design = {
    .state_matrix = transition, .input_matrix = input,
    .state_weight = weight, .input_weight = effort,
    .max_iterations = 20000, .tolerance = 1e-11,
};
static double workspace[LIB_LQR_SOLVER_SIZE(3, 1)];

LibLqrStatus_e ExampleDesign(float candidate[3], uint32_t *iterations)
{
    return LibLqrSolveGain(&config, &design, workspace, LIB_LQR_SOLVER_SIZE(3, 1), candidate, iterations);
}
```

**不要在中断或实时控制周期内求 K。** 本例在主机上迭代 6835 轮，不能据此推断 MCU 耗时。工作区大小宏返回元素个数：本例求解用 37 个 `double`，运行只用 3 个 `float`。求解器用 Cholesky 解线性方程，不显式求逆。收敛后对量化为 `float` 的 K 检查线性闭环 `A_aug - B_aug K`；这不保证有延迟、饱和或模型误差的实际系统稳定。

仅 `LIB_LQR_OK` 会写入候选 K。若迭代超限，检查模型、量纲和容差；若稳定性检查未通过，不应使用候选结果。不要并发写入实时控制器引用的增益数组。

在云台工程根目录执行 `bash lib/tools/test_control.sh lqr` 运行示例和回归测试。主机独立编译时定义 `LIB_LQR_USED`、`LIB_LQR_STANDALONE` 并链接 `-lm`。
