# lib_chassis_eskf — 通用底盘 6+n 维 ESKF 观测器

把原来 `app/all_rudder_chassis/appdrvlib/appdrvlib_chassis_eskf` 里的 10 维 ESKF
提取成轮数、轮型无关的 lib。输入直接是 `lib/lib_imu_preproc` 的输出；底盘几何/轮型
复用 `lib_chassis` 的类型；每个轮子有独立置信度。

```
drv（任意 6 轴 IMU）
  → lib_imu_preproc（标定 + 安装 + 杆臂 + 质量指标）
  → lib_chassis_eskf（本 lib，6+n 维观测器）
       ↑ LibChassisConfig_s / LibChassisState_s（n 轮、轮型、舵角/轮速）
  → app/控制/摩擦圆
```

## 1. 状态 / 量测

名义状态（n = 轮数）：

- `q`：机体系→世界系四元数
- `vx, vy`：机体系速度
- `w`：机体系 z 轴角速度（yaw_v）
- `c[0..n-1]`：每轮打滑置信度

误差状态 `n_state = 6 + n`：

```
δx = [δθ(3), δvx, δvy, δw, δc(0..n-1)]
q_true = q_nom ⊗ Exp(δθ)
```

传播与 10 维版本相同：`q ← q⊗Δq((gyro_x, gyro_y, w)dt)`，`v ← v+(acc-g·u-ω×v)dt`，
`w` 随机游走，`c` 向 1 按 `τ_rec` 恢复；`gyro_z` 作为 `w` 的量测。

量测行（`m = 4 + 2n + n_rudder`）：

| 行 | 内容 |
| --- | --- |
| 0..2 | 归一化重力方向（`tilt_meas_ok` 且加速度门控关闭） |
| 3..3+row_num-1 | 轮速约束行，`row_num=n+n_rudder`；每轮先驱动行，舵轮再侧向行 |
| 3+row_num | `gyro_z → w` |
| 4+row_num.. | n 个置信度伪量测 |

- 固定轮（全向/麦轮）只有驱动行；舵轮有驱动行+“轮面不侧滑”侧向行。
- 轮速行直接用 `lib_chassis` 的 J 行，轮型/安装角/舵角/轮半径都从
  `LibChassisConfig_s` 来；轮速 `s = wheel_speed * radius`（带符号）。
- 无效轮的行用 `H=0, R=1` 屏蔽；置信度伪量测也屏蔽。不能用 `1e6` 填无效行——
  会与有效行的 `1e-4` 量级在 float32 的 S 里病态。
- 置信度残差：固定轮用驱动残差；舵轮用 `hypot(驱动,侧向)`。低速（`slip_min_speed`）
  不判滑。轮速行用传播后的 `c` 加权 `R=R0/max(c,conf_floor)`。

## 2. 有效轮正解 / 加速度门控

每拍用**有效轮**的 J 行做最小二乘：

```
(JᵀJ)ξ = Jᵀs,   s = 驱动行 R·ω，侧向行 0
```

某个轮缺反馈时跳过该轮所有行，而不是像“四轮等权正解”那样把该轮当 0；有效行不足或
`JᵀJ` 奇异时 `fwd_valid=0`，门控关闭。输出里的 `fwd_vx/vy/w` 就是这个有效轮正解，
用于：

- 加速度门控（对有效轮正解的速度差分算 ax/ay，迟滞冻结重力行）；
- 诊断/对照，不等于 app 控制自己的 `LibChassisForward`（后者仍是等权全轮正解）。

## 3. 无效轮

- `wheel_valid[i]=0`（或该轮 steer/speed 非有限）时，该轮所有量测行、正解行、
  置信度伪量测都屏蔽。
- 内部 `c_i` 仍按过程恢复（用于恢复有效后的连续性），但**输出 `conf[i]` 强制为 0**。
  所以下游做 `Fn_dynamic = Fn_static × conf` 时，掉线轮不会变成满附着；`wheel_valid[]`
  同时输出，便于诊断。
- 这修复了上一轮 `data/2` 里 LF 掉线时“c=1”的问题；本 lib 的
  `Fn_dynamic = Fn_static × conf` 对无效轮输出 0。

## 4. 使用（直接使用本 lib）

```c
#include "lib_chassis_eskf.h"

/* 1) 轮子配置：n 轮、每轮几何/轮型/半径（示例：4 舵轮） */
LibChassisConfig_s chassis = {0};
chassis.num = 4;
const float px[4] = {CHASSIS_HALF_LEN, -CHASSIS_HALF_LEN,
                     -CHASSIS_HALF_LEN, CHASSIS_HALF_LEN};
const float py[4] = {CHASSIS_HALF_WIDTH, CHASSIS_HALF_WIDTH,
                     -CHASSIS_HALF_WIDTH, -CHASSIS_HALF_WIDTH};
for (int i = 0; i < 4; i++) {
    chassis.wheel[i].x = px[i];
    chassis.wheel[i].y = py[i];
    chassis.wheel[i].mount_angle = 0.0f;       /* 舵轮忽略，只用 steer_angle */
    chassis.wheel[i].roller_angle = M_PI_2;    /* 全向/舵轮 π/2，麦轮 ±π/4 */
    chassis.wheel[i].radius = CHASSIS_WHEEL_RADIUS;
    chassis.wheel[i].kind = LIB_CHASSIS_WHEEL_RUDDER;
}

/* 2) 观测器配置 */
LibChassisEskfConfig_s cfg;
LibChassisEskfDefaultConfig(&cfg);
cfg.chassis = chassis;
cfg.gravity_mps2 = APP_CHASSIS_GRAVITY;
/* 噪声/门限按 app_parameter 覆盖 */

/* 3) 静态实例：4 轮、4 舵轮 */
LIB_CHASSIS_ESKF_INSTANCE_DEF(g_chassis_eskf, 4, 4);
LibChassisEskfInit(&g_chassis_eskf, &cfg);

/* 4) 每拍：raw IMU → preproc → 本 lib */
LibImuPreproc_Output_s imu;
LibImuPreprocUpdate(&imu_pre, &raw, &imu);
LibChassisState_s wheel = {
    .steer_angle = {...},
    .wheel_speed = {...},     /* 轮侧带符号 rad/s */
};
uint8_t valid[4] = {1, 1, 1, 1};
float fn_static[4] = {34.0f, 34.0f, 33.0f, 35.0f}; /* 4 个称重实测值 (N) */
LibChassisEskfInput_s in = {
    .imu = &imu,
    .chassis_state = &wheel,
    .wheel_valid = valid,     /* NULL = 全有效 */
    .fn_static = fn_static,
    .fn_static_valid = 1,     /* 0/NULL = 本拍没有测量值 */
    .has_q_seed = 1, .q_seed = current_q,
};
LibChassisEskfUpdate(&g_chassis_eskf, &in, dt_s);
LibChassisEskfData_s out = LibChassisEskfGetData(&g_chassis_eskf);
```

- `LibChassisEskfInput_s.imu` 是 preproc 输出；本 lib 只读 `gyro/acc/valid/
  tilt_meas_ok/r_inflate`（`fresh`/`dt` 不参与门控；调用者按自己的融合频率调）。
- `wheel_speed` 是轮侧带符号角速度；每个轮的半径从 `chassis.wheel[i].radius` 取。
- `fn_static` 是调用方实测的静态支持力（n 个，本车 4 个称）；本 lib 不算载荷模型，
  只输出 `fn_dynamic[i] = fn_static[i] * conf[i]`。`conf` 对无效轮为 0，动态也为 0。
- 使用 `LIB_CHASSIS_ESKF_INSTANCE_DEF(name, n, n_rudder)` 按实际维度静态分配；
  不关心轮数时可用 `LIB_CHASSIS_ESKF_INSTANCE_DEF_MAX(name)`（8 轮全舵，14/28）。
  `Init` 会检查 `eskf->n_max/m_max` 是否够。
- 轮型支持 `LIB_CHASSIS_WHEEL_OMNI / MECANUM / RUDDER`，n=1..8；没有舵轮时
  `n_rudder=0`。3 轮、8 轮等只要 `lib_chassis` 的 J 可解即可。

## 5. 与 app 适配层的关系

`app/all_rudder_chassis/appdrvlib/appdrvlib_chassis_eskf` 现在是本 lib 的 **4 舵轮
app 适配层**：

- 保留原 `AppDrvLibChassisEskf*` 字段/API，`app_chassis` 调用方式不变；
- 装 4 舵轮几何 → `LibChassisConfig_s`；
- 调 `LibChassisEskfUpdate/GetData`；
- 把 4 个称重实测的 `fn_static` 透传给本 lib；`fn_dynamic = fn_static × conf`
  由本 lib 直接输出，appdrvlib 不再计算法向力模型；
- appdrvlib 现在内部封装 BMI088→lib_imu_preproc→IMU 姿态 ESKF，并向本 lib 提供
  预处理后的 IMU；app_chassis 不再直接触碰 IMU。未来通用 6 轴姿态 lib 完成后，
  替换的是 appdrvlib 内部独立观测实现，本 lib 的 6+n 核心和 app_chassis 接口不变。
- 适配层的 `fwd_est_*` 是有效轮正解；`fwd_valid` 仍是 app 传入的控制正解 flag，
  为了 VOFA 方案 B 兼容。

## 6. 主机测试

```bash
cd lib/lib_chassis_eskf/tools
./test_chassis_eskf.sh /tmp/chassis_eskf_generic
```

当前结果（2026-12-16，4 舵轮 10s 真值轨迹 + 6 轴 IMU，LF 在 6.5~7.5s 注入 0.6m/s 打滑）：

| 段 | A(ESKF) vx/vy/w RMS | B(有效轮正解) vx/vy/w RMS |
| --- | --- | --- |
| 全段 | 0.0075 / 0.0004 / 0.0084 | 0.0500 / 0.0004 / 0.1628 |
| 打滑段 | 0.0140 / 0.0003 / 0.0020 | 0.1500 / 0.0005 / 0.4885 |

- 打滑段 LF 置信度最低 0.061；
- 转弯段 roll/pitch/yaw RMS 0.0008/0.0012/0.0006 rad；
- 4 全向、4 麦轮、3 全向、8 舵轮的维度与正解测试全通过；
- 无效 LF 测试：`fwd_valid=1`（其余 3 舵轮可解），`wheel_valid=0111`，`conf=0,1,1,1`；
  `fn_static=34N` 输入时 `fn_dynamic=0`。

## 7. 已知限制

1. **支持力不做载荷/摩擦圆模型**：`Fn_static` 由 4 个称重传感器直接输入；本 lib 只做
   `Fn_dynamic = Fn_static × conf`，不含 WFC/摩擦圆。
2. **不含陀螺/加速度计零偏状态**：沿用 `lib_imu_preproc` 的离线标定；若以后要在线估计，
   需要扩展误差态（当前 6+n 不包含 bias）。
3. **`w` 仍跟陀螺**：`w_eskf on w_imu` 约 1.0；轮速对 w 的修正权重受 `r_gyro_w` 控制。
   当前实车全四轮尺度差约 2%，不是本 lib 的误差，需要标定轮径/减速比/陀螺 z 尺度。
4. **轮速行需要舵角/轮速有效**：舵角/轮速非有限或 `wheel_valid=0` 会被屏蔽；无效轮的
   输出 conf=0，但内部状态仍会恢复。
5. **加速度门控用有效轮正解**：有效行不足时门控关闭；剧烈滑移时正解本身会被污染，
   门控只是减少重力行误用，不能把滑移轮速当真值。
6. **yaw 不可观测**：六轴无磁/无绝对航向；本 lib 的 yaw 只积分/量测 w，不能当绝对航向。
7. **航向/姿态的绝对验证**：本 lib 的 roll/pitch 与 gyro-only 参考对比在 app 的
   `data/2` 分析里已做；当前门控启用后 A 的 roll/pitch 高频优于 drvlib B，但 gyro-only
   不是绝对真值，接入姿态控制前仍需水平地面/外部姿态验证。

## 8. 文件

- `lib_chassis_eskf.h/.c`：通用 6+n 观测器
- `tools/test_chassis_eskf.c/sh`：主机测试（4 舵轮真值 + 通用轮型/无效轮/最大维度）
- `lib/lib_chassis`：新增公开 `LibChassisBuildRows()`（只组 J 行，不求逆），供本 lib 复用
  轮型/舵角几何；`LibChassisForward/AllocateTorque` 行为不变。
