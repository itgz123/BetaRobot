# lib_motor 电机多环 PID

每台电机持有独立的 `LibMotorInstance`。`loop_type` 选择参与的环，`loop_mode` 选择位置与速度的连接方式，`angle_div`、`speed_div` 分别指定相对基础调用的分频。保留零初始化时，控制器每拍按原串级顺序运行。应用和库需要一起重新编译。

## 环路组合

掩码低三位从低到高依次为 `ANGLE`、`SPEED`、`CURRENT`。配置时用 `LIB_MOTOR_LOOP_ANGLE | LIB_MOTOR_LOOP_SPEED` 等具名常量组合。

| 掩码 | `LIB_MOTOR_CASCADE` | `LIB_MOTOR_PARALLEL` | `ref` 单位 |
|---|---|---|---|
| 0 | 开环 | — | 驱动指令单位 |
| 1 | 位置 | — | rad |
| 2 | 速度 | — | rad/s |
| 3 | 位置 → 速度 | 位置 + 速度 | rad |
| 4 | 电流 | — | A |
| 5 | 位置 → 电流 | — | rad |
| 6 | 速度 → 电流 | — | rad/s |
| 7 | 位置 → 速度 → 电流 | (位置 + 速度) → 电流 | rad |

`LibMotorConfig` 对无效组合返回 `-1`，保留原配置。上层应检查返回值。启用电流环时反馈和目标均为 A，输出按实际驱动协议配置，例如 GM6020_V 用 V。电流环关断时，非开环模式直接给出电流指令。

## 位置与速度参考

`LibMotorSetRefWithSpeed(&motor, ref, speed_ref, &fb, dt_s)` 每次执行一个基础控制周期。原接口 `LibMotorSetRef` 等价于附加速度为零。仅当位置、速度同时启用时使用附加速度，单速度环仍用 `ref` 给速度。每拍只调一次，避免重复计时。

```text
串级    ω_cmd = PID_angle(θ_ref, θ, ω_ref + ff_angle)
        I_cmd = PID_speed(ω_cmd, ω, ff_speed)

并联    I_θ   = PID_angle(θ_ref, θ, ff_angle)
        I_ω   = PID_speed(ω_ref, ω, ff_speed)
        I_cmd = clamp(I_θ + I_ω, −I_max, I_max)

可选    out   = PID_current(I_cmd, I, ff_current)
```

位置环在串级中输出 rad/s，在并联中输出 A。切换时重新整定增益、支路限幅和前馈。并联只开两支路的 P 项时，位置支路相当于弹簧，速度支路相当于阻尼。使用原接口给固定目标位置时，速度支路跟踪零速度。串级使用轨迹速度前馈时，`speed_ref` 与 `angle_feedforward_ptr` 只需选一处传入该速度。

两路 PID 各自保留本环限幅。`parallel_current_limit` 为合成电流的对称限幅，正值启用，0 关闭。合成电流饱和时，仅对本拍更新且加深饱和的支路撤回积分增量。末级电压限幅仍由电流 PID 的 `out_min/out_max` 配置。

## 分频示例

以下片段假定 `cfg` 已按并联模式填写好 PID、方向、滤波和反馈参数。`motor` 已注册并由应用负责使能和失能。

```c
cfg.loop_type = LIB_MOTOR_LOOP_ALL;
cfg.loop_mode = LIB_MOTOR_PARALLEL;
cfg.angle_div = 4;
cfg.speed_div = 2;
cfg.parallel_current_limit = motor_current_limit_a;
// 初始化时调用 LibMotorConfig(&motor, &cfg) 并检查返回值。
// 基础任务内每拍执行一次。
float out = LibMotorSetRefWithSpeed(&motor, theta_ref, omega_ref, &fb, dt_s);
```

若基础调用为 1 kHz，电流环为 1 kHz，速度环为 500 Hz，位置环为 250 Hz。

| 控制拍 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| 位置 | 算 | 保持 | 保持 | 保持 | 算 | 保持 | 保持 | 保持 |
| 速度 | 算 | 保持 | 算 | 保持 | 算 | 保持 | 算 | 保持 |
| 电流 | 算 | 算 | 算 | 算 | 算 | 算 | 算 | 算 |

- 0 和 1 均表示每拍执行。两个分频独立，串级建议位置分频取速度分频的整数倍，使位置更新时速度能立即跟进。
- 首拍采用本次 `dt_s`。之后每环累加各拍经 `dt_max` 保护后的时长。保持期间该环的 PID 状态、输出和前馈均保持，更新时读取最新目标和反馈。
- 时间戳相同的反馈只处理一次。重复调用仍会推进控制时钟，不能增加真实反馈带宽。上层须结合反馈频率和驱动发送频率决定基础任务周期，并处理通信超时。
- 复位、失能、闭环反馈缺失或检测到反馈帧间隔过长后，恢复首拍同步计算。重复调用 `LibMotorEnable` 不重置分频。

在 BetaRobot 根目录执行 `bash lib/tools/test_control.sh motor` 运行主机自检。
