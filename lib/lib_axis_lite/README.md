# axis_lite v1

`AxisLiteStep` 负责单轴一拍的计算，不读硬件、不发 CAN、不决定是否允许动作。反馈转换、前馈、注入、陷波、最终限幅与采样共用一条路径；控制器只提供 `calculate/reset/track`。机构耦合、软限位、反馈时效和急停仍归 app。

## 正常调用

1. PID 用 `AxisPidLiteInit`（成功返回 0），LQR/LQI 用 `AxisLqrLiteInit`（成功返回 true）。检查返回值，失败禁止下发。初始化后实例含内部指针，**不可按值复制或移动**。自定义 `AxisLiteInit` 的参数与回调上下文须比实例长寿。
2. 通过 `&pid.axis` 或 `&lqr.axis` 调同一入口。`state` 为电机侧 rad、rad/s、Nm，参考为输出侧 rad、rad/s、rad/s²，`dt_s` 是本拍间隔，单位秒。带符号减速比 `r`：反馈位置和速度除以 `r`，力矩乘 `r`；已经换算则填 1，兼容旧配置的 0 视作 1。
3. `AxisLiteStep` 成功且 `sample.valid` 时，`sample.requested` 为电机侧未限幅力矩。叠加机构项后**每拍只调一次** `AxisLiteLimitTorque`，传电机侧总请求、对称上限和反算增益（1/s，0 仍做条件积分）。此后 `requested` 为总请求，`applied` 为限幅结果，不等于电机反馈。没有待处理请求时返回零并复位。
4. 失能调 `AxisLiteReset` 或传 `AXIS_CONTROL_DISABLED`；后者返回成功但样本无效。模式变化清状态，首拍 `dt=0`，之后 PID 用 `dt_max` 钳位。超时、机械边界和失联不能只靠钳位处理。失败时由 app 执行安全策略，不沿用上拍输出。

```c
AxisLiteCommand_s command = {.mode = AXIS_CONTROL_POSITION, .ref = reference};
if (!AxisLiteStep(axis, &state, &command, dt_s) || !axis->sample.valid)
    return 0.0f;
return AxisLiteLimitTorque(axis, axis->sample.requested + extra_motor_torque, motor_limit, kaw);
```

## 可重复的单轴 Stage

启用 `LIB_TRAJ_USED`。PID 配置显式指定 `stage`，01～03、06～18 有效；04、05 停用，其他 VOFA 编号不变。每个轴各有一份运行状态。软件使能期间每拍调用 `AxisPidLiteStep`，随后用 `AxisPidLiteLimitTorque` 合并实验与电机两层上限。软件失能时立即下发零，调用 `AxisPidLiteResetFeedback`；下一次使能从头计时。`AxisPidLiteCalculate` 仍支持 DWT 和原版 VOFA，实验时内部执行限幅，不要再次限幅。

只有 `NORMAL` 读取外部 `ref`，无启动等待。实验时 `ref` 可为 NULL；混合调试时 `NORMAL` 若收到 NULL，只补重力，不开闭环。`AxisStageStep` 也可直接驱动 `AxisLiteInstance`，与 `AxisStageReset`、`AxisStageAbort`、`AxisLiteLimitTorque` 配套。`AxisLqrLiteBind` 只替换既有轴的闭环回调，保留模型、轨迹、限幅和陷波；LQR 实例必须持续有效。速度阶段需使用 PID。

定时实验走 `IDLE → DELAY → RUNNING → DONE`。首次调用不消耗延迟；延迟结束按当时实测位置确定起点。一轮完成停在 `DONE`，不自动切换或重放。01 用 `duration`，02 用脉宽，其他定时实验按波形和档数自然结束，不再设整轮超时。

03 是持续补偿模式，直接 `IDLE → RUNNING`。Yaw 通过 `wrap_range` 跨圈展开。轴库不再按实测速度、位置跟踪误差或相对行程中止实验。反馈无效、单拍间隔超限或配置错误仍可触发 `ABORTED`，给零并锁存，复位后才能重新开始。App 另有原始电机速度、绝对机械位置和通信检查。

上 Pitch 进入端点余量区或越界时，App 在本拍 `Step` 前调用 `AxisStageLimitMotion`。01 仍给零；02 中止脉冲并给零；03 保持 `RUNNING`，按实测角持续补重力；06–17 在等待或运行时转入 `LIMITED`（I19 状态 5），立即停闭环和激励，只补重力。回到行程内不会自动重启实验，需失能后再使能。已完成的实验仍保持 `DONE`，故障中止仍给零。

### 每个阶段输出什么力矩、何时输出

下表列的是**输出侧合力矩**（Nm，陷波、减速比换算和最终限幅前）。`D` 为该轴每次软件使能后的 `delay_ms`，本车上 Pitch 和 Yaw 当前均为 **5 s**；设为 0 则首拍运行。`t` 从进入 `RUNNING` 算起。表中各项在同一控制拍相加，除明确写出的脉冲、扫频间隔外，**没有分项启动延迟**。这里的延迟不是串口、CAN 或电机响应时间。

- **G 重力**（I7）：每拍按实测角 `gravity × cos(θ − gravity_offset) + torque_bias` 计算，不用起点或目标角。
- **F 摩擦**（I9）由参考速度决定，零速或 `NONE` 时为零；**J 惯量**（I8）为 `inertia × 参考加速度`，匀速时为零。10、16、17 可用 `preview` 提前采样运动参考，不提前 G 或闭环；当前为 0。上 Pitch 和 Yaw 当前均关闭摩擦，Yaw 的 G 也为零。
- **速度环、位置闭环、阻尼**（I10）均指反馈力矩。串级 PID 的位置环输出是速度，不是另加一份位置力矩。**注入**（I14）独立于模型和反馈；I13 是最终电机侧命令，不是实测力矩。
- **重力时序**：01、02 全程不补重力或偏置；03、06–18 使能首拍就补 G。06–17 的延迟只推迟激励和闭环，等待及完成后只给 G。失能或 `ABORTED` 一律给零。

| ID | `AXIS_LITE_STAGE_` 后缀 | 使能后延迟 / 等待输出 | 运行时力矩组成 | 各项生效时机和运行时长 | 完成后 |
| --- | --- | --- | --- | --- | --- |
| 01 | `FEEDBACK_CHECK` | D / 零 | 零 | 使能首拍起始终为零；等待后记录 `duration`，可手动检查反馈 | 零 |
| 02 | `TORQUE_CHECK` | D / 零 | 仅单脉冲 | `0 ≤ t < W` 给 `pulse_first`；脉宽结束立即进入 `DONE` | 零 |
| 03 | `GRAVITY_COARSE` | **无** | **仅 G** | **使能首拍即开始，持续至失能或保护中止，不闭环、不注入** | 不自动结束 |
| 06 | `VELOCITY_COARSE` | D / 仅 G | G + 基础速度环 | Jerk 往复全程；端点停留时速度环仍跟踪零速 | 仅 G |
| 07 | `POSITION_COARSE` | D / 仅 G | G + 基础位置闭环 | 小行程 Jerk 往复全程，停留时保持端点 | 仅 G |
| 08 | `GRAVITY_FINE` | D / 仅 G | G + 基础速度环 | 低速双向往复全程，停留仍控零速；匹配同角度、同速率的往返样本 | 仅 G |
| 09 | `FRICTION_FINE` | D / 仅 G | G + 基础速度环 | 每档往复全程；逐档提高 `vmax`，不加 F，换档不重新等待 | 仅 G |
| 10 | `INERTIA_FINE` | D / 仅 G | G + F + 基础位置闭环 | Jerk 往复全程保持 G 和闭环；按参考速度补 F，加减速也不加 J | 仅 G |
| 11 | `RESONANCE` | D / 仅 G | G + 基础位置闭环 + Chirp 注入 | 全程保持起点，同时从零相位连续扫频 `chirp.duration`；参考速度、加速度为零，F、J 为零 | 仅 G |
| 12 | `ACTUATOR` | D / 仅 G | G + 基础位置闭环 + 逐频单音注入 | 全程保持起点，F、J 为零；每频点发 `sweep.duration`，随后的 `interval` 只停注入，含末档间隔 | 仅 G |
| 13 | `FEEDFORWARD_CHECK` | D / 仅 G | G + F + J | 正弦全程按实测角和参考速度、加速度补偿；首拍速度为零但加速度非零，无反馈纠偏 | 仅 G |
| 14 | `VELOCITY_TUNE` | D / 仅 G | G + F + J + 正式速度环 | Jerk 往复或 `velocity_sine=true` 正弦全程；停留时 G 和速度环仍工作 | 仅 G |
| 15 | `POSITION_TUNE` | D / 仅 G | G + F + J + 正式位置闭环 | 正弦全程，首拍即计算惯量补偿，闭环同时跟踪 | 仅 G |
| 16 | `MOTION_LIMIT` | D / 仅 G | G + F + J + 正式位置闭环 | 每档 Jerk 往复全程；逐档放大 V/A/J，换档不重新等待，停留仍保持位置 | 仅 G |
| 17 | `BENCHMARK` | D / 仅 G | G + F + J + 正式位置闭环 | 固定 V/A/J 的标准往复全程，停留仍保持位置 | 仅 G |
| 18 | `NORMAL` | **无** | G + F + J + 正式位置闭环 | 上 Pitch、Yaw 使能首拍即按外部参考计算，持续到失能 | 不自动结束 |

**当前上 Pitch 的 03 时序**：使能首拍开始给 `0.52 × cos(I1)` Nm，不读取 `delay_ms` 或 `duration`。`I14` 始终为零，应看 `I7` 和 `I13`。`I4` 记录使能起点，不是闭环目标。

**波形时长**：`W = pulse_width`（当前 0.10 s）。正弦持续 `cycles / sine.freq`，每档 Jerk 往复持续 `2 × (单程规划时间 + dwell) × cycles`。按控制拍切换，保护可提前结束。

**本车下 Pitch 不属于轴控**。App 的 `GimbalPitchdownTorque()` 独立计算下连杆重力、起落速度环、顶端偏置和限幅，不使用 Axis 模型、Stage 或上 Pitch 力矩。调试上 Pitch 或 Yaw 时下 Pitch 仍会按遥控档位起落；倒下到位或失能时卸力。

`bootstrap.enabled` 为真时 06–12 使用独立基础增益，临时位置 P 不再另设速度限幅，默认从无积分开始。01–09 均不使用摩擦和惯量前馈。03 运行期间仅输出 `gravity × cos(实测角 − gravity_offset) + torque_bias`，起点只用于录波，不是重力计算角或闭环目标。各阶段只生成实验和遥测，不自动把测量值写回参数。

`distance` 为带符号单程位移；按 `cycles` 去回，端点停 `dwell`。09 与 16 才使用 `levels`，档位比例从 `1/levels` 到 1，每档从实际位置重新规划，需自行确认各档行程足够。正弦采用 `q₀ + A(1−cos(2πft))`，起止速度为零，需要正向 `2A` 的空间。

实验只配置一个电机侧上限 `motor_limit`。每档启动前，Stage 将它乘以 `|gear_ratio|` 得到输出侧可用力矩；脉冲或扫频峰值超出时进入 `ABORTED`，不发送削顶后的激励。运行时，模型、闭环和激励合成后的电机力矩仍受 `motor_limit` 和电机硬上限中较小者限制，饱和时 `sample.saturated` 置位。

## 离线检查

在主仓运行 `python3 lib/lib_axis_lite/scripts/main.py`（Python 3.10+，仅标准库）。输入固件阶段号 `02` 或 `TORQUE_CHECK`，再输入 VOFA CSV 或目录的绝对路径。目录优先匹配 `AXIS_LITE_STAGE_TORQUE_CHECK.csv`，否则只接受唯一的 CSV。也可将阶段和路径依次作为命令行参数传入。

- 公共预处理检查 `I0`～`I19`、实验协议、轴号、阶段、序号和 CAN 年龄。坏行与序号缺帧可能重叠，不要相加。无线少量丢帧允许继续分析。
- 目前只实现 **02 力矩判向**；01 是手动零力矩反馈检查。使用脉冲前最近 100 ms 的静止零力矩基线，比较 `I13` 命令与脉冲末段 `I1` 角度变化、后半段 `I2` 速度变化的方向。`I3` 力矩反馈独立报告，不能代替机械运动。响应弱、角速度与角度矛盾、不同脉冲判向冲突时不下结论。
- `ABORTED` 不等于没有输出：中止前证据充分时仍可判向，但不代表实验完整通过。脚本不使用断力后的回落来判向，不修改固件参数。

## 控制与模型

- `POSITION`：PID 支持串级和并联，串级的速度前馈进入位置环，力矩前馈进入速度环；并联两支独立相加再加前馈。最终饱和跟踪作用于速度 PID。`VELOCITY` 只运行速度 PID。`TORQUE` 无反馈控制，只输出前馈与注入，并非失能。
- LQR 只做位置跟踪，`u = ff - K · [q-qr, v-vr, z]`，`wrap_range` 为角度周期。`gain[2] != 0` 启用位置误差积分，须设正的 `integral_limit`。积分按 `design_dt` 更新而非可变周期重设计；首拍不累积，饱和时撤销加深饱和的积分，可另做反算。先确定模型与采样周期，用 `lib_lqr` 离线求 K，不在周期任务求解。没有默认实机增益。
- `gravity * cos(angle - gravity_offset) + torque_bias`；`gravity_angle` 可独立传物理角（输出侧 rad），默认使用当前输出位置。惯量项为 `inertia * ref.acceleration`。摩擦仅取参考速度，正反向各有库仑幅值和粘性系数。`LINEAR` 在过渡带内按比例缩放库仑项，`TANH` 用 `tanh(abs(v)/带宽)`，两者都保留完整粘性项；`NONE` 关闭。`gravity_only` 只保留重力及偏置，不关闭反馈。
- 可选 `preview` 只替换惯量和摩擦的参考，不提前位置闭环或重力角。两个可选指针只需在当拍有效。预览不等于已辨识出执行器延迟，未知未来输入不用预览。
- 输出侧 `injection` 在合力矩上相加，再经过可选陷波、除以减速比。`depth_db=0` 旁路；启用需给实际采样率、低于 Nyquist 的中心频率、正 Q 和正衰减量。app 后加项不经过陷波。默认无新补偿。

## 有限实验

启用 `LIB_TRAJ_USED`，用零初始化的 `AxisExperiment_s`。在机构支撑、方向/时基/力矩上限已确认且合适闭环稳定后才能显式 `AxisExperimentStart`。传**输出侧连续坐标**（跨圈先展开）、单调微秒时间戳和保护参数。起点固定为当前静止位置，速度与加速度边界为零。规划在开始时执行，不在实时循环反复规划。

- `TRACK`：`move.target` 与起点之间执行 `cycles` 次去回，单程使用 `lib_traj_jerk`，回程时间反演，两端各停 `dwell` 秒。用相同的起点、载荷、V/A/J、停留和次数做 A/B。`preview` 是秒，默认零。
- `VELOCITY`：同一轨迹仅给速度环，底层默认关闭惯量与摩擦前馈，正式速度整定阶段由 Stage 恢复。应检查行程是否足以形成匀速平台，不能把短行程峰值当匀速段。
- `CHIRP`、`MULTI_SINE`、`SWEEP`：位置闭环保持起点，叠加一次有限扫频、多正弦或逐频力矩。多正弦按各分量幅值之和检查，最高频率按 `max_dt` 检查。直接调用 `AxisExperimentStart` 时，`joint_torque_limit` 填电机上限换算到输出侧的值；通过 Stage 使用时自动换算。
- 逐拍 `AxisExperimentNext(test, joint, now_us, allowed, &command)`。`allowed` 必须来自 app 的实时授权、反馈有效性、机构保护和取消信号。首拍可与启动同一时间；随后时间必须严格递增。无效反馈、时基异常、单拍间隔过大或撤权均进入 `ABORTED`。
- 仅返回 true 时把命令送给 `AxisLiteStep`，若控制失败应立即撤权。返回 false 会清空命令，检查 `DONE`/`ABORTED`，由 app 明确切回安全状态，不能直接复用旧请求。实验不会自行重启。回调本身若停摆还需独立看门狗。

主仓运行 `bash lib/tools/test_control.sh axis_lite axis_pid_lite lqr`。测试含理想单位惯量模型回放、同增益并联 PD/LQR 对照、LQI 饱和、陷波中心衰减、预览和实验中止。它们不能替代硬件验证。
