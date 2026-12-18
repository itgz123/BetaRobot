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
- 四轮底盘专用模型在 `app/all_rudder_chassis/lib/lib_chassis_torque_alloc.c`，
  它构造 10 变量、三级字典序、摩擦圆/轮端力矩/功率约束，并调用本模块；
- 底盘模块的公共接口/输出/模型系数为 `float`；本模块的标量类型由
  `LIB_IPM_USE_DOUBLE` 控制，默认 `float`。底盘模块内部 IPM 也随该宏切换。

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

## 计算路径

- `H` 的不等式更新与 Schur 矩阵只计算 Cholesky 读取的下三角；`hess` 回调仍需填满有效矩阵，供有限性检查。
- `h_solve` 第 0 列是 `rhs_x`，后续列是 `Jᵀ`。对同一 `H` 批量前代、回代，跳过因子中的零元素，原地得到 `H⁻¹[rhs_x, Jᵀ]`。工作区布局已变，调用方需重新编译。
- 初始化松弛变量与首轮迭代共用同一次 `ineq` 求值，回调不应依赖调用次数。
- 固件 Release 仅对 `lib_ipm.c` 追加 `-O2 -fno-math-errno`，让 Cortex-M7 使用硬件开方，不启用 `-ffast-math`。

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
脚本分别用 float/double 编译运行，另用耦合二次型验证两条等式的批量求解，以及复用工作区后无约束的单右端求解。

## 限制

- 假设问题光滑、凸，回调提供的导数正确；不检查非凸性；
- 不做等式秩判定（调用方保证行满秩/一致）；
- 无 line search；极端病态问题靠正则/自适应平移和状态返回处理；
- 不提供目标函数值计算；需要的话调用方自己算；
- 单次求解一个 `n`/`meq`/`mineq` 问题，工作区为静态上限。
