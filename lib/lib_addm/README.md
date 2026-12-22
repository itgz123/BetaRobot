# lib_addm：单精度 ADMM 锥求解器

目录和 API 保留项目命名 `addm`，算法是 ADMM（交替方向乘子法）。独立 C 库，工作区由调用者提供，不使用堆。与 `lib_active_set` 共用 `lib/lib_socp.h` 问题格式，不需要链接主动集库。

```text
min  0.5 * sum(diagonal[j] * x[j]^2) + linear^T x
s.t. eq[i](x) = 0,  ineq[i](x) <= 0
     ||cones[k].rows(x)||₂ <= cones[k].axis(x)
```

仿射式为 `coeff^T x + offset`，`diagonal` 非负。变量 1–16 个，单锥向量维度 1–16；`meq + mineq + sum(dim + 1)` 不超过 48。数组由调用者持有，整个求解期间不可修改。建议将变量、目标与约束归一化后使用。

```c
#include "lib_addm.h"

LibAddmStatus_e SolveCircle(float force[2])
{
    static LibAddmWorkspace_s workspace;
    static const LibSocpAffine_s rows[2] = {{.coeff = {1.0f}}, {.coeff = {0.0f, 1.0f}}};
    static const LibSocpCone_s circle = {.dim = 2, .rows = rows, .axis.offset = 1.0f};
    static const LibSocpProblem_s problem = {
        .n = 2, .diagonal = {1.0f, 1.0f}, .linear = {-3.0f, -4.0f}, .ncones = 1, .cones = &circle
    };
    LibAddmConfig_s config;
    LibAddmResult_s result;
    LibAddmDefaultConfig(&config);
    return LibAddmSolve(&workspace, &config, &problem, 0, force, &result);
}
```

结果约为 `(0.6, 0.8)`。`initial` 可传长度为 `n` 的原始变量初值，空指针表示从零开始；不跨次复用对偶量和矩阵分解。工作区无需预清零，每个并发调用独占一个，建议静态分配。结果结构可传空指针。**仅返回 `LIB_ADDM_OK` 时写入 `solution`**。其余状态为参数非法、达到迭代上限、数值失败和取消；不提供不可行或无界证明。

## 计算与停止条件

将所有仿射式堆叠为 `A x + b = z`，令 `z` 属于零集合、负半轴和二阶锥的直积。每个块使用相同的行权重，按该块最大行范数平方（下限 1）缩放 `rho`，等式另乘 4。每次调用仅对 `diag(diagonal) + Aᵀ W A + σI` 做一次 Cholesky 分解，`σ=1e-4` 的近端项在右端同时加入 `σ x_old`，不改变目标。随后交替做三角求解、松弛投影与对偶更新；固定非负轴的锥直接投影到球内。

默认 `rho=1`、`relaxation=1.6`、`max_iter=256`、`tol=1e-4`。每 4 轮及最后一轮检查原始一致性 `||A x + b - z||∞`、原目标驻点残差和原始约束最大违反量，三者都不超过绝对容差才成功。容差不是解向量误差上界。`should_cancel(ctx)` 在每轮开始前调用，不能中断初始化或单轮计算；取消后的残差可能来自上一次检查。迭代上限不等于实时截止时间。

在主仓库根目录执行 `bash lib/lib_addm/tools/test_lib_addm.sh`。底盘三算法对比见 `app/all_rudder_chassis/lib/lib_chassis_torque_alloc.md`。
