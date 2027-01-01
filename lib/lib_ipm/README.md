# lib_ipm — 通用原对偶内点法（IPM）

纯数学/算法模块，无硬件、RTOS、日志、动态内存依赖。求解紧凑光滑凸问题：

```text
min  f(x)
s.t. h(x) = 0          (meq 条)
     g(x) <= 0         (mineq 条)
```

IPM 只负责 KKT/步长/残差/收敛；目标、等式、不等式及导数由调用方回调提供。
工作区由调用方静态或栈上分配并传入，支持多实例（无全局状态）。

## 与底盘分配器的关系

- 本模块是通用内核，不含任何底盘几何/轮序/功率模型；
- [底盘力分配器](../lib_chassis_torque_alloc/README.md) 在初始化时根据轮型消元。四舵轮保留全部 8 个接地力分量和 2 个比例。四全向轮、四麦轮各需 4 个独立力和 2 个比例。
- 底盘模块的公共接口/输出/模型系数为 `float`；本模块的标量类型由
  `LIB_IPM_USE_DOUBLE` 控制，默认 `float`。底盘模块内部 IPM 也随该宏切换。

## 建模时先消元

`LibIpmDefaultConfig` 只接收数值参数。求解器拿到的是回调函数，某一点的零导数无法证明变量间存在恒等关系。已知几何和固定比例适合在初始化或离线阶段处理。每拍变化的摩擦、前馈、功率限额仍由应用逐拍代入。

[reduce_qcqp.py](tools/reduce_qcqp.py) 使用 Python 标准库做有理数运算。可处理仿射等式、二次目标和二次不等式，包括已写成平方形式的摩擦圆。在本目录执行

```bash
python3 tools/reduce_qcqp.py tools/roller_example.json
python3 -B tools/test_reduce_qcqp.py
```

输入 JSON 用 `variables` 列出变量名，`eliminate` 指定消元顺序。`objective` 是要最小化的多项式，`eq` 和 `le` 各行分别表示等于零和小于等于零。键 `1`、`x`、`x*y` 代表常数、线性项和二次项，系数直接乘对应单项式，可写成 `"1/5"`。工具优先选含目标变量的最短等式，回代目标及全部约束，保留独立等式，合并同变量上下界。输出 `recover` 将保留变量映射回被消去的变量。

[单个 45° 麦轮示例](tools/roller_example.json) 中 `Ft=-Fr`、`drive=Fr+5`，消元后目标为 `2 Fr²`，摩擦与电机上下限合成 `-20 ≤ Fr ≤ 13`，功率为 `Fr²/5 + 4 Fr - 55 ≤ 0`。结果用于核对和编写回调，固件无需运行 Python。纯平方约束的端点若非有理数，工具保留原二次式。工具只检查消元时可确定的矛盾，不验证整体可行性或凸性，也不自动将一般锥约束平方。改变工况时必须保留有效的参数依赖。

## 通用优化清单

以下按一次 Newton 步的执行顺序列出。**内核**不假设轮数、约束排列或 Hessian 的特殊结构；
**可选回调**只提供接口，具体的分块、约束裁剪和稀疏模式由调用方证明并实现。
令 `n` 为变量数、`p` 为独立等式数、`m` 为不等式数，`J`、`G` 分别为等式和不等式雅可比。

| 环节 | 已实现的优化 | 适用范围和边界 |
|---|---|---|
| 工作区 | 调用方持有定长数组，复用因子、残差和多右端缓冲区；只遍历有效维度 | 无堆分配、无全局求解状态；跨次只复用存储，不复用上次乘子 |
| 初始化 | 使用调用方给出的原变量初值；首轮 `g` 同时用于初始化 `s` 和计算残差 | `y=0`、`λ=1`，初值不必严格可行；不重复调用 `ineq` |
| 求值 | 每个迭代点只走一套残差和收敛检查；可用 `evaluate` 合并求值，缓存常量导数 | 默认走通用稠密回调。最后一步后仍复核一次，不多执行 Newton 步 |
| 提前返回 | 先检查收敛和可选的 `early_stop`，再检查步数及 `should_cancel` | 收敛时不构造 Hessian；取消不算成功，不能中断正在执行的一步 |
| 消元 | 用对角松弛系统消去 `ds,dλ`，每行只算一次 `1/s` 并复用 `λ/s` | 不显式构造或分解 `n+p+2m` 阶完整 KKT 矩阵 |
| 稠密装配 | 只更新 `H` 的下三角；约束梯度分量为零时跳过该分量的右端和外积更新 | `hess` 回调仍须写满有效矩阵供有限性检查；没有近似截断小量 |
| 多右端求解 | 对同一 `H` 一次 Cholesky 分解，批量原地前代、回代 `p+1` 列 | 成功时复用同一因子，跳过精确为零的因子项；不显式求逆 |
| 结构化替代 | `solve` 可直接给出相同的多右端结果；`recover` 可复用消元系数恢复乘子步长 | `solve` 拒绝时仅本步退回稠密路径，不从初值重跑；检查自定义恢复结果是否有限 |
| 等式处理 | 只构造 `p×p` Schur 补的下三角，`p=3` 时按变量一次累加下三角与右端，求出 `dy` 后用已有列回代 `dx` | `p=0` 时跳过整个 Schur 系统；等式独立性由调用方保证 |
| 数值保护 | 原变量和 Schur 补分别正则化；分解失败才按对角尺度逐级平移并重试 | 每个矩阵至多追加 5 次平移；仍失败返回数值错误，不放宽收敛阈值 |
| 步长 | 固定中心参数，原始与对偶分别计算到边界的步长，只有会越界时才求比值 | 步长乘 `0.99`，`s,λ` 下限 `1e-12`；不做反复求值的回溯线搜索 |
| 精度和编译 | 默认单精度，可编译双精度对照；固件 Release 对 `lib_ipm.c` 追加 `-O2 -fno-math-errno` | 便于 Cortex-M7 使用硬件开方，不依赖 `-ffast-math`；维度宏可按目标缩小 |

### 消元与复用的计算式

令 `h` 为等式残差、`rineq=g+s`、`rdual=∇f+Jᵀy+Gᵀλ`、`μ=λᵀs/m`（无不等式时取零）。
下式中的向量乘除均按分量执行，`ρ` 和 `δ` 分别为原变量和等式正则项：

```text
D = diag(λ/s)                           rcomp = λ·s − σμ
H = ∇²L + GᵀDG + ρI                    b = −rdual + Gᵀ(rcomp/s − D rineq)
[u, V] = solve(H, [b, Jᵀ])             存在 h_solve 的第 0 列和第 1..p 列
(JV + δI) dy = h + Ju                  dx = u − V dy
ds = −rineq − G dx                     dλ = −rcomp/s − D ds
```

因此 `H` 的解算可单独替换，不必改动等式消元、收敛和取消逻辑。`max_iter`、时间预算及问题特有的
早停条件由上层决定，不是通用算法固定的加速倍数。改变工作区或回调结构后需重新编译调用方。

## 可选的结构化线性求解

`LibIpmSolveWithBlock` 的最后一个参数是可选的 `LibIpmBlockSolver_s`。传 `NULL` 等价于 `LibIpmSolve`。
自定义求解器必须与当前模型的导数一致，不能改变步长、正则项或停止条件。通用 `hess` 回调仍需提供。

- 可选 `evaluate(ctx, point, ws, first)` 替代本轮的目标梯度、等式、不等式及对偶残差求值。按当前 `point`、
  `ws->y` 和 `ws->lam` 写入 `grad,h,J,g,Jg,rdual`，其中 `rdual=grad+Jᵀy+Jgᵀλ`。每次求解首次调用
  `first=1`，此时松弛变量尚未初始化；须写全有效矩阵（含结构零），以后可复用本次求解内不变的项。
  最后一步后的收敛检查也走同一回调。即使 `solve` 拒绝当前步，矩阵仍须能直接用于稠密回退。
- `solve(ctx, ws, cfg)` 在 `sinv=1/s`、`dvec=λ/s`、`rcomp=λs-σμ` 准备好后调用。令 `H` 为加上
  `Jgᵀ diag(dvec) Jg` 和 `hess_reg I` 的拉格朗日 Hessian，`b=-rdual+Jgᵀ(sinv*rcomp-dvec*rineq)`。
  成功时把 `H⁻¹ [b, Jᵀ]` 写入 `ws->h_solve` 并返回 1；返回 0 则本轮重走通用稠密分解。
  只可修改该输出矩阵及自己的上下文，不能破坏回退需要的数据。
- 等式 Schur 补及 `dx,dy` 仍由内核计算。可选的 `recover(ctx, ws)` 仅在本轮 `solve` 成功后调用，
  负责写满 `ws->ds` 和 `ws->dlam`。若未提供，内核使用通用公式；非有限的自定义恢复结果会触发数值失败。

## 标量类型 / 维数开关

全部在 [`lib_ipm_config.h`](lib_ipm_config.h)：

| 宏 | 默认 | 说明 |
|---|---:|---|
| `LIB_IPM_USE_DOUBLE` | `0` | `0`=float；`1`=double。所有包含本头的翻译单元必须一致 |
| `LIB_IPM_MAX_VAR` | `16` | 变量数上限 |
| `LIB_IPM_MAX_EQ` | `16` | 等式数上限 |
| `LIB_IPM_MAX_INEQ` | `32` | 不等式数上限 |

- `lib_ipm_real_t` 是实际标量类型；`LIB_IPM_SQRT/FABS/ISFINITE` 对应单/双精度数学函数；
- 超限时 `LibIpmSolve` 返回 `LIB_IPM_ERR_ARG`；
- 编译示例：`-DLIB_IPM_USE_DOUBLE=1`；主机自检脚本会分别编译并运行 float/double 两版。

## 接口

```c
typedef struct {
    uint16_t n, meq, mineq;
    void *ctx;
    void (*grad)(void *, const real_t *x, real_t *grad);
    void (*hess)(void *, const real_t *x, const real_t *y,
                 const real_t *lambda, real_t (*hess)[LIB_IPM_MAX_VAR]);
    void (*eq)(void *, const real_t *x, real_t *h,
               real_t (*J)[LIB_IPM_MAX_VAR]);
    void (*ineq)(void *, const real_t *x, real_t *g,
                 real_t (*Jg)[LIB_IPM_MAX_VAR]);
    uint8_t (*early_stop)(void *, const real_t *x, real_t primal_res, real_t tol);
    uint8_t (*should_cancel)(void *);
} LibIpmProblem_s;

typedef struct {
    real_t tol;
    uint16_t max_iter;
    real_t hess_reg;
    real_t chol_eps;
    real_t sigma;
    real_t schur_reg;
} LibIpmConfig_s;

int8_t LibIpmSolve(LibIpmWorkspace_s *ws, const LibIpmConfig_s *cfg,
                   const LibIpmProblem_s *problem, real_t *x,
                   LibIpmResult_s *result);
```

约定：

- `grad`：目标梯度 `∇f(x)`；
- `hess`：拉格朗日 Hessian
  `Hess f + Σ y_i Hess h_i + Σ λ_j Hess g_j`；
  **不要**包含 `Jgᵀ diag(λ/s) Jg` 和 `hess_reg`，求解器会加；
- `eq`：等式 `h(x)` 与 `J=∂h/∂x`；`h=0`；
- `ineq`：不等式 `g(x)` 与 `Jg=∂g/∂x`；`g<=0`；
- `J/Jg/hess` 是带 `LIB_IPM_MAX_VAR` 行步长的矩阵，回调里写
  `J[j][i]`、`Jg[j][i]`、`hess[i][j]`；只使用前 `meq/mineq/n` 行/列；
- 等式雅可比必须行满秩（线性等式由调用方降秩/一致性检查）；
- `early_stop` 可选，在每轮原始残差算完后调用；返回 1 即视为成功早停；
- `should_cancel` 可选，未使用时设为 `NULL`。收敛和成功早停检查均未通过时，在下一步 Newton 计算前调用；返回非零则取消，不把当前迭代点当作解；
- `LibIpmSolve` 每次调用会重置 `y/lam/s`，`x` 由调用方给初值并被覆盖为解；
- `hess_reg` 用于原变量 Newton 矩阵的对角正则。`schur_reg` 单独控制等式 Schur 补的对角正则；默认 `0` 表示沿用 `hess_reg`，负值或非有限值非法。两者都不改变目标函数和收敛阈值；
- 无 line search，固定 `sigma`，分数步长到边界；默认参数见
  `LibIpmDefaultConfig`（`tol=1e-4`, `max_iter=40`, `hess_reg=3e-5`,
  `chol_eps=1e-9`, `sigma=0.1`）；
- `LibIpmWorkspace_s` 不需要清零；一次求解完成后可复用于下一次/下一阶段；
- Cholesky 失败时先做对角自适应平移；仍失败返回 `LIB_IPM_NUMERIC`。

## 状态/结果

`LibIpmStatus_e`：

- `LIB_IPM_OK`：收敛，或 `early_stop` 成功；
- `LIB_IPM_MAX_ITER`：达到最大迭代；
- `LIB_IPM_NUMERIC`：H/S Cholesky 数值失败；
- `LIB_IPM_CANCELLED`：调用方取消，`iterations` 仅计已完成的 Newton 步，`converged=early_stopped=0`；
- `LIB_IPM_ERR_ARG`：空指针/维数/回调/配置非法。

`LibIpmResult_s` 返回实际迭代次数、是否收敛、是否早停。

## 主机自检

```bash
cd lib/lib_ipm/tools
./test_lib_ipm.sh
```

小例子 `min 0.5(x0²+x1²)`，`x0+x1=1`，`x0<=0.3`，解析解 `(0.3,0.7)`；
脚本分别用 float/double 编译运行，覆盖多右端求解、无约束单右端、工作区复用、独立正则化、
首步取消、结构化解算拒绝后的稠密回退，以及融合求值在最后一步后的收敛检查。

## 限制

- 假设问题光滑、凸，回调提供的导数正确；不检查非凸性；
- 不做等式秩判定（调用方保证行满秩/一致）；
- 无 line search；极端病态问题靠正则/自适应平移和状态返回处理；
- 不提供目标函数值计算；需要的话调用方自己算；
- 单次求解一个 `n`/`meq`/`mineq` 问题，工作区为静态上限。
