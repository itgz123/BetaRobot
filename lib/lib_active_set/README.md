# lib_active_set：小规模 SOCP 主动集求解器

纯 C、单精度、无堆、无全局可变状态。模块独立于 `lib_ipm` 和底盘代码，加入构建不改变现有分配器选择。

## 问题格式

```text
min  0.5 * sum(diagonal[j] * x[j]^2) + linear^T x
s.t. eq[i](x) = 0
     ineq[i](x) <= 0
     ||rows[k](x)||₂ <= axis[k](x)
```

`LibActiveSetAffine_s` 始终表示 `coeff^T x + offset`。每个锥的 `rows` 是 `dim` 个仿射式组成的向量，`axis` 是一个仿射式，右端非负性由锥约束本身保证。纯线性目标把 `diagonal` 置零，凸对角二次目标要求所有对角元非负。非对角二次目标需要自行变换或引入上图变量。

- `1 <= n <= 16`，每个锥 `1 <= dim <= 16`；等式、线性不等式和锥数组由调用者持有，对应数量为零时指针可为 `NULL`。
- 输入结构体建议零初始化。`LibActiveSetWorkspace_s` 不需要预清零，每个并发调用独占一个，当前大小 3852 B，建议静态分配，避免占用底盘任务栈。
- `solution` 是长度为 `n` 的独立输出数组，不需要初值。**只有返回 `LIB_ACTIVE_SET_OK` 时才写入**；失败时旧值不代表本次可行。`result` 可为 `NULL`。

## 示例：轮端摩擦圆与力矩上限

求最接近 `(3, 4)` 的二维力，要求 `hypot(Fr, Ft) <= 1`、`Fr <= 0.5`。最优解约为 `(0.5, 0.8660)`。

```c
#include "lib_active_set.h"

LibActiveSetStatus_e SolveWheel(float force[2])
{
    static LibActiveSetWorkspace_s workspace;
    static const LibActiveSetAffine_s components[] = {
        {.coeff = {1.0f, 0.0f}}, {.coeff = {0.0f, 1.0f}}
    };
    static const LibActiveSetCone_s circle = {
        .dim = 2, .rows = components, .axis = {.offset = 1.0f}
    };
    static const LibActiveSetAffine_s limit = {.coeff = {1.0f}, .offset = -0.5f};
    static const LibActiveSetProblem_s problem = {
        .n = 2, .diagonal = {1.0f, 1.0f}, .linear = {-3.0f, -4.0f},
        .ncones = 1, .cones = &circle, .mineq = 1, .ineq = &limit
    };
    LibActiveSetConfig_s config;
    LibActiveSetResult_s result;
    LibActiveSetDefaultConfig(&config);
    return LibActiveSetSolve(&workspace, &config, &problem, force, &result);
}
```

四轮模型可使用 10 个变量 `[Fr0..3, Ft0..3, k_xy, k_z]`，将整车广义力平衡写成三行等式；正负力矩限幅分别写成线性不等式，四个摩擦圆分别写成二维锥。对功率约束 `sum(p_i * Fr_i² + q_i * Fr_i) <= P`，要求 `p_i >= 0`，令 `budget = P - sum(q_i * Fr_i)`。取正的尺度 `scale`，使用下面的五维向量和右端：

```text
rows = [2 * sqrt(scale * p_i) * Fr_i  (i = 0..3), budget - scale]
axis = budget + scale
```

两边平方并约去公共项即可得到原不等式。`scale` 可选接近归一化后的功率量级。锥残差的容差不等于以瓦为单位的功率误差，接入电机之前需按物理单位复核。完整的十变量测试见 `tools/test_lib_active_set.c` 的 `TestChassis`。

## 方法与边界

1. 将对角二次项缩放成单位阵，用两遍修改 Gram-Schmidt 将工作集分解为 `A = L Q`，其中 `Q` 的行正交归一。等式始终留在工作集中，相关等式通过原始残差检查一致性。
2. 在当前工作集上投影求解等式子问题。对违反的锥 `||v|| <= t`，取 `u = v/||v||`，生成全局有效的支撑平面 `u^T v <= t`；若 `v=0` 且 `t<0`，使用 `t>=0`。每次选择违反量最大的约束，不预先将圆离散为多边形。
3. 按对偶步长做比值检验。若某条活动不等式的乘子先降至零，移除该行，保留新约束已走的对偶步长，再继续换基。只保存至多 `n` 条线性无关的活动行；已移除的约束可以再次进入。
4. 零曲率变量使用近端子问题，首次中心为零，之后用上次可行候选更新中心。停止时检查的是原目标的驻点残差，不把近端项当作原目标。线性目标、退化锥或病态约束可能需要更多迭代。
5. 成功要求原始等式、线性不等式及真实锥的最大违反量、支撑平面乘子互补残差和原目标驻点残差均在容差内。`tol` 为绝对容差，默认 `1e-4`；建议先将变量、行和目标缩放至相近量级。残差容差不是解向量的误差上界。

`max_iter` 默认 64，按工作集投影轮数计，包括移除约束和近端更新，不等价于 IPM 的 Newton 步数。`proximal` 默认 `0.1`，必须为正。可以设置 `should_cancel(ctx)`，在每轮投影之前检查是否要中止；输入校验、等式初始化和单轮计算不能抢占。**这不是 2 ms 硬时限保证**，仍需目标板测量。

| 状态 | 含义 |
|---|---|
| `LIB_ACTIVE_SET_OK` | 得到容差内的解 |
| `LIB_ACTIVE_SET_ERR_ARG` | 非法维度、缺失输入、非有限参数或负对角元 |
| `LIB_ACTIVE_SET_MAX_ITER` | 超出迭代预算；也可能遇到无界或收敛缓慢的问题 |
| `LIB_ACTIVE_SET_NUMERIC` | 非有限中间量、分解失效或数值精度不足 |
| `LIB_ACTIVE_SET_CANCELLED` | 调用方要求中止 |
| `LIB_ACTIVE_SET_CONFLICT` | 等式不一致或工作集没有可行换基方向；近相关行也可能触发，不是严格不可行证明 |

`iterations`、`cuts`、`drops` 分别统计投影轮数、加入的不等式行数和移除次数。`active` 是最近一次投影时的活动不等式行数，不含等式。`objective`、`max_violation`、`stationarity` 只在成功时作为最终解指标使用。

## 主机自检

在主仓库根目录运行 `bash lib/lib_active_set/tools/test_lib_active_set.sh`。覆盖线性目标、对角二次目标、相关等式、活动行替换、锥顶、四轮联合约束、3000 组按已知最优解构造的随机椭圆，以及冲突、取消、超限和非法输入。
