# Axis Lite：按实验目的组合控制器

16 项是调试配方，不是固件状态机。没有阶段编号、自动跳转或完成条件。每次在 `app/all_rudder_gimbal/app_parameter.h` 选择被测轴的三项配置，重新编译并用原来的 launch 运行。下 Pitch 不走本库。

```c
#define PITCHUP_AXIS_FF_MASK AXIS_LITE_FF_GRAVITY
#define PITCHUP_AXIS_EXCITATION AXIS_LITE_EXC_CV
#define PITCHUP_AXIS_LOOP AXIS_PID_LITE_VELOCITY
```

这是上 Pitch 匀速辨识的配置。Yaw 独立使用 `YAW_AXIS_FF_MASK`、`YAW_AXIS_EXCITATION`、`YAW_AXIS_LOOP`。三项在 `AxisPidLiteInit` 时读取，不是运行中直接改实例字段的接口。

## 三个配置项

- `ff_mask`：`0` 不补偿；`G` = `AXIS_LITE_FF_GRAVITY`（含相位和偏置），`F` = `AXIS_LITE_FF_FRICTION`，`J` = `AXIS_LITE_FF_INERTIA`，`D` = `AXIS_LITE_FF_DELAY`。表中 `+` 表示按位或 `|`，`ALL` = `AXIS_LITE_FF_ALL`。水平 Yaw 无重力且无偏置时可把表中 G 去掉，跳过 3、6。
- `excitation`：表中省去 `AXIS_LITE_EXC_`。运动激励生成参考，力矩激励叠加在前馈与反馈之和上、陷波之前。力矩激励和 `NONE` 的速度参考为零，位置参考为延时结束时的实测角。
- `loop`：表中省去 `AXIS_PID_LITE_`。`OPEN` 不运行闭环，**不是电机失能**；`VELOCITY` 只运行速度 PID；`CASCADE` 位置 PID 输出速度，速度 PID 输出力矩；`PARALLEL` 两支路分别输出力矩；`LQR` 反馈位置和速度，`LQI` 另加位置误差积分。

**只有 `EXTERNAL` 不等待，使能首拍直接跟随 Cmd。** 其他模式（含 `NONE`）每次使能先等待 `GIMBAL_AXIS_DELAY_MS`（当前 5000 ms），期间只按掩码输出 G，没选 G 就是零。等待结束后启动所选闭环和激励，持续循环到失能。每轮之间不重复启动等待；`interval` 期间只撤掉注入力矩，不关前馈和闭环。App 失能时调用 `AxisPidLiteResetFeedback`，下次使能从首轮、首档重新开始。

非被测轴可用 `0 / NONE / OPEN`，需要承重则用 `G / NONE / OPEN`，要求固定姿态则用已调好的位置环保持。`NONE + OPEN` 在等待结束前后输出不变。

## 16 项推荐配置

| 编号与目的 | 前馈 | 激励 | 闭环 | 怎么做、看什么 |
|---|---|---|---|---|
| 1 检查反馈 | 0 | `NONE` | `OPEN` | 电机保持使能，托住上 Pitch，手动正反转；核对零点、角度与速度方向、量纲、Yaw 跨圈。 |
| 2 核对力矩方向 | 0 | `TORQUE_PULSE` | `OPEN` | 同一姿态分别做正、负短脉冲，对比相对无脉冲时的速度增量，不能只看是否抬头。 |
| 3 粗重力 | G | `NONE` | `OPEN` | 先固定相位和偏置，手动换角度调幅值，直到各处松手漂移明显减小。 |
| 4 粗惯量 | G | `TORQUE_PULSE` | `OPEN` | 同方向分两档幅值，比较运动中实测力矩变化与速度斜率变化。 |
| 5 粗调双环 | G → G+J | `CV` → `JERK` | `VELOCITY` → `CASCADE` | 先让实际速度形成稳定平台，再小行程往返调外环；粗 J 不可信时保持只开 G。 |
| 6 精确重力 | G | `CV` | `VELOCITY` | 低速、长行程双向扫，按相同实测角和相近速度绝对值配对，拟合幅值、相位和偏置。 |
| 7 精确摩擦 | G | `CV` | `VELOCITY` | 多档正反匀速，低速密集取点，中高速拉开跨度；拟合双向库仑、黏性和共用 tanh 尺度。 |
| 8 精确惯量 | G+F | `SINE` | `CASCADE` | 分别跑多档频率、幅值，取明显正负加速度；用另一条 `JERK` 轨迹复核。 |
| 9 找机械共振 | G | `TORQUE_CHIRP` | `CASCADE` | 弱位置保持，先旁路陷波，连续扫频找峰，再用 `TORQUE_SINE_SWEEP` 逐点确认。 |
| 10 测执行器响应 | G | `TORQUE_SINE_SWEEP` | `CASCADE` | 弱位置保持，逐频点比较限幅后命令和电机力矩反馈，分辨增益、惯性滞后和延迟。 |
| 11 验证纯前馈 | G+F+J → ALL | `JERK` | `OPEN` | 从静止开始，比较有无 D 的首个短行程及回程的实际速度、终点漂移。轨迹会循环，手动结束。 |
| 12 正式速度环 | G → ALL | `CV`、`SINE` | `VELOCITY` | 先看换向、稳态误差，再分频率检查速度幅相；对比前馈开关及剩余反馈力矩。 |
| 13 正式位置环 | ALL | `SINE`、`JERK` | `CASCADE` | 固定内环，调位置跟踪和停稳；对比 `PARALLEL` 时独立整定两支路。 |
| 14 验证运动能力 | ALL | `JERK` | `CASCADE` | 分别提高 `vmax`、`amax`、`jmax`，检查实际峰值、跟踪误差、饱和与振动，行程不足时参考也达不到上限。 |
| 15 标准性能对比 | ALL | `JERK` | 被比较的闭环 | 固定起点、行程、三上限、停留、负载和往返次数；同一批指标对比不同配置。 |
| 16 正常运行 | ALL | `EXTERNAL` | `CASCADE` | 使用 Cmd 的位置、速度、加速度和 jerk；也可换成已验证的 `PARALLEL`、`LQR` 或 `LQI`。 |

当前 App 两轴默认是第 16 项。内部激励参数是**未实车验证的示例**，不会自动随起点、装车角度或负载缩放。内置参考不经过 Cmd 的轨迹限位。上 Pitch 先确认实际可用行程；开环不保证回到起点，零力矩也不会托住重力负载。

## 激励和参数

上 Pitch 参数前缀 `PITCHUP_`，Yaw 参数前缀 `YAW_`。力矩单位 Nm，位置 rad，频率 Hz，时间 s（启动延时单独用 ms）。

| 激励 | App 参数后缀 | 时序与作用 |
|---|---|---|
| `TORQUE_PULSE` | `PULSE` | 重复输出同一有符号 `amplitude`，每次持续 `duration`，停 `interval`。周期为两者之和；`interval = 0` 时为恒定力矩，不会自动反向。 |
| `TORQUE_CHIRP` | `CHIRP` | 每轮用 `duration` 从 `start_freq` 线性扫到 `end_freq`，暂停 `interval` 后从零相位重扫。`amplitude_end` 不填或非正时恒用 `amplitude_start`。 |
| `TORQUE_MULTISINE` | `MULTISINE` | 同时叠加 `num_freqs` 个正弦，频率为 `1/duration` 到 `num_freqs/duration` 的整数倍频点，按 `duration` 重复。单项振幅不是合力矩峰值。 |
| `TORQUE_SINE_SWEEP` | `SINE_SWEEP` | 每次一个频率 `start_freq + i × freq_step`，每点持续 `duration`，然后停 `interval`。最后一个频点同样停 `interval`，再回到第一点。 |
| `CV` | `CV` | `speeds` 填正速度列表，`num_speeds` 填有效档数（1～16）。每档先正后负，负向结束切到下一档，末档后回首档。Pitch 按实测世界角 `limit_min/max` 换向，Yaw 按单向累计 `turns` 圈换向。速度直接反号，加速度参考置零，位置参考按速度积分。 |
| `SINE` | `TUNE_FREQ_HZ`、`TUNE_AMP_RAD` | 每次等待结束首拍取 `t=0`、实测角 `p0`，参考为 `p0 + A(1 − cos(ωt))`。首拍速度为零，加速度为 `Aω²`，另一端点是 `p0 + 2A`，不是 `p0 + A`。 |
| `JERK` | `JERK` | `position_min`、`position_max` 是与反馈同坐标系的绝对参考端点。等待结束后用首档从实测位置走到上端点，再按档位往返。每端停留 `hold_s`，末档完成后回首档，直到失能。两个端点不限制开环下的实际位置。 |

`JERK` 的 `num_levels` 填 1～8，单档也用 `levels[0]`。每档独立填 `vmax`、`amax`、`jmax` 和 `cycles`（省略或 0 按一次）。上端→下端→上端算一次，进场不计数。各档单程在初始化时规划，换档不重新规划；延迟预览可以跨档，不改变本拍 `jerk_level_index`（从 0 开始）。例如：

```c
.jerk_params = {
    .position_min = 0.0f, .position_max = 0.15f, .hold_s = 0.5f,
    .num_levels = 2,
    .levels = {
        {.vmax = 0.10f, .amax = 1.0f, .jmax = 12.0f, .cycles = 2},
        {.vmax = 0.25f, .amax = 1.0f, .jmax = 12.0f, .cycles = 3},
    },
},
```

`MULTISINE` 和 `SINE_SWEEP` 的振幅按频点序号从 `amplitude_start` 线性插值到 `amplitude_end`。例如 3 个频点，首末分别填 0.03、0.01 Nm，中间为 0.02 Nm。等幅时两者填相同值；末值为 0 表示衰减到零，只有一个频点时只用首值。

## LQR / LQI 闭环

每轴只改原来的 `*_AXIS_LOOP`，不用改前馈、激励或下发接口。例如对照试验可设 `PITCHUP_AXIS_LOOP` 为 `AXIS_PID_LITE_LQI`，Yaw 保持 `AXIS_PID_LITE_CASCADE`。两轴默认仍为串级 PID。第 13～15 项可在同一份 `JERK` 或 `SINE` 参考下比较这几种闭环。

**K 只在 `AxisPidLiteInit()` 中求解一次。** 仅选择 `LQR` 或 `LQI` 时调用 `LibLqrSolveGain()`。更换惯量、采样周期、Q/R 或闭环类型后要重新初始化。失能、再次使能、激励换向和每拍计算都不会重算 K。可在调试器查看 `pitchup_axis.lqr.gain`、`yaw_axis.lqr.gain` 和各自的 `lqr.iterations`。求解可能迭代数千轮，实际启动耗时需上板测量；设计参数非法或未收敛时初始化返回 `-1`，不退回 PID。

两轴独立使用输出侧模型 `J·θ'' = τ`。`J` 取 `params.inertia`，即使关闭惯量前馈也必须为正。`T = GIMBAL_FREQ_MS / 1000`，零阶保持离散模型为 `A = [[1,T],[0,1]]`、`B = [T²/(2J),T/J]ᵀ`。LQR 使用 `Q = diag(q_position,q_speed)`；LQI 再追加 `q_integral`，两者均使用 `R = [r_torque]`。位置或速度权重增大时更重视对应误差，R 增大时更重视减少反馈力矩。App 中的权重是按当前惯量给出的试调起点，不是实车最优值。

```text
eθ = θ实测 − θ参考             Yaw 先按 ±π 取最短角差
eω = ω实测 − ω参考
τ反馈[k] = −Kθ·eθ − Kω·eω − Ki·z[k]
z[k+1] = z[k] + T·eθ        仅 LQI，LQR 不含积分状态和 Ki 项
τ合计 = τ反馈 + τ模型前馈 + τ激励
```

沿用 `qc_open/gimbal` 实际非零的单轴反馈项，不对速度差分做加速度反馈，不引入 LESO。参考加速度只通过原来的惯量前馈生效。LQI 等待期和每次闭环首拍不积分、不反算，失能清空积分。`integral_limit_nm` 直接限制积分项力矩，0 表示不单独限制。

最终电机力矩饱和时，先撤回使饱和加深的积分增量，保留反向退积分。`*_VEL_KAW > 0` 时，再把电机侧残差换算到轴侧，按 `z += min(Kaw·T, 1) · (applied − requested) · gear_ratio / (−Ki)` 修正下拍积分并重新限幅。即使位置误差已经为零，也可以释放过量积分。`Kaw = 0` 时只做条件积分。刚体模型不含延迟和机械共振，切换前应先用小行程闭环验证。

## 力矩陷波器

`AxisNotchConfig_s` 是用户配置：调用频率 `sample_hz`、共振中心 `frequency_hz`、品质因数 `quality` 和中心衰减 `depth_db`。`depth_db = 0` 时原样通过。`AxisNotch_s` 是库内部保存的二阶滤波器系数和两级历史状态，每轴独立，不需要手填。滤波对象是前馈、反馈与注入力矩之和，不是位置或速度反馈。首次辨识共振时先旁路，确认频点后再配置并复测。

## 辨识时如何选数据

1. **先确认力矩口径。** 固定底盘和另一轴，用同一坐标系、时间轴和输出侧单位。动力学拟合用电机反馈的总力矩估计，而非单个 PID 输出或注入力矩。可用已知力臂和负载校验力矩比例；比例未知时辨识结果只在当前反馈标度下有效。按时间戳检查缺帧，跳过跨缺口差分、饱和段和外力干预段。
2. **重力与摩擦一起迭代。** 匀速时 `τ ≈ G(θ) + F(v)`。选实际加速度小、双向速度绝对值接近的同角度样本。只有摩擦近似奇对称时 `(τ正 + τ负)/2` 才能直接估重力。本库允许正负不对称，先用均值粗估，再扣除已拟合的双向摩擦重估重力；也可多档联合拟合。用 `a cosθ + b sinθ + c` 得 `gravity = hypot(a,b)`、`gravity_offset = atan2(b,a)`、`torque_bias = c`。角度范围窄时相位和偏置可能不可靠；只有中高速数据时，偏置和双向库仑差也很难分开，必要时固定一项。
3. **摩擦按实际速度拟合。** 对 `τ − G(θ)` 拟合 `Tc± tanh(v/vs) + B± v`。`Tc±` 均为正幅值，`vs` 对应 `friction_speed_deadband`。低速档用来分辨 `vs`，中高速档分开库仑与黏性；静止点不是匀速摩擦样本。没有实际匀速平台就先回 5，或降低速度、增加可用行程，不按参考平台硬截数据。
4. **惯量需要独立的加速度变化。** 粗估 `J ≈ Δτ/Δα` 时比较相近角度、相近同向速度的两段，避开起步静摩擦与电机建立力矩的瞬间。精估用多档周期运动，改变频率时可相应减小幅值。单频下加速度与位置偏差成比例，容易把重力残差拟合成惯量。用实测运动拟合 `τ − G(θ) − F(v) ≈ Jα`，也可分窗积分成 `∫(τ−G−F)dt ≈ JΔv`，避免直接微分速度。避开共振频带，必要时做完 9、10 再回 8。
5. **机械与执行器分开看。** 9 看实际力矩到角速度的幅相；10 看命令到力矩反馈的幅相。闭环下仅看注入到速度会把控制器也算进去。可用注入 `d` 作共同参考，对同频复响应取比值：机械看 `H(v,d)/H(τ,d)`，执行器看 `H(τ,d)/H(u,d)`。剔除信噪比低或分母太小的频点；逐点去掉起始瞬态再拟合。对照反馈滤波、采样及 CAN 时间，测得的是整条链路的等效延迟，不直接把位置相位或全部通信延迟写入 `FF_DELAY_S`。
6. **验证而非重新拟合。** `D` 只提前 F、J，不提前重力或 PID 目标。`SINE`、`JERK` 直接采样未来参考，`EXTERNAL` 按恒 jerk 外推；`FF_DELAY_S = 0` 时无提前。陷波作用于合力矩，不是前馈位，`NOTCH.depth_db = 0` 旁路。先在独立轨迹上比较前馈开关、陷波前后的误差和力矩，再决定是否保留。第 15 项至少报告位置/速度 RMSE、绝对误差 P95 和峰值、超调、同一误差带内的停稳时间、力矩 RMS、饱和占比及各趟离散程度。

## 当前 App 的 VOFA 通道

`VOFA_GIMBAL_AXIS` 选 1 为上 Pitch、2 为 Yaw。CH1～3 是实测位置、速度、反馈力矩；CH4～6 是当前参考位置、速度、加速度；CH7～9 是 G、J、F；CH12 是陷波后、App 限幅前的电机侧请求；CH13 是单独注入力矩；CH14 是限幅后、方向修正前命令；CH15 是交给电机驱动的值。只取轴控运行段，失能时库不会刷新基础块。

- PID：CH10、CH11 分别是位置和速度 PID 输出。串级和纯速度环的 CH11 已经包含模型前馈。
- LQR/LQI：CH10 是本拍积分力矩（LQR 为 0），CH11 是总反馈力矩，已含 CH10、不含模型前馈和力矩激励。

建议迭代：已有可用参数就从 5 开始，`5 ↔ 6 ↔ 7 ↔ 8` 获取模型，`9 ↔ 10` 排查频响，`11 ↔ 12 ↔ 13` 调整补偿与闭环。每轮都可重跑 15 留下对照，不必从头走流程。
