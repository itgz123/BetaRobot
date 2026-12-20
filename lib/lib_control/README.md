# 控制库接入约定

`lib_control.h` 是总入口，也可继续按需包含各模块头文件。模块仍独立编译，无需同时开启。输入处理包括 `signal/input/input_map`，授权与保护包括 `arbiter/interlock/rearm/constraint/fault`，行为控制包括 `sequence/behavior`。单轴参考轨迹由 `lib_traj/lib_traj_jerk` 生成。

固件中在车型 `app_cfg.h` 打开 `LIB_<大写模块名>_USED`。PC 单独编译时包含 `lib/lib_control` 和 `lib/lib_math` 两个头文件目录，并定义相应的 `LIB_*_STANDALONE`。`lib_input`、`lib_fault` 同时编入 `lib_signal.c`，无需额外开启其宏。

在仓库根目录执行 `bash lib/tools/test_control.sh` 可运行全部控制模块和单轴 PID 测试，也可追加模块名（例如 `input fault` 或 `axis_pid_lite`）。每个 `tools/test_*.c` 都包含完整调用示例。

外部限幅时，每次 `LibPIDCalculate` 后最多调用一次 `LibPIDTrackSaturation(pid, requested, applied, backcalc_gain)`，传入同一坐标系、与积分项同单位的限幅前后总指令。该函数只修正后续周期的积分状态，不改写本拍已算出的输出。它撤销加深饱和的积分增量，保留有助退出饱和的增量，再按 `min(Kaw × dt, 1)` 回算剩余限幅差，并保持原积分限幅。`Kaw` 单位 s⁻¹，设为 0 只做条件积分。

单轴闭环在叠加全部力矩后调用 `AxisPidLiteLimitTorque`，其返回值为限幅后的电机侧指令，内部按减速比换算后仅校正速度 PID。不要再对同一限幅重复调用 `LibPIDTrackSaturation`。失能时调用 `AxisPidLiteResetFeedback` 清除两环历史和时间基准。

所有时间均为同一单调时基的 `uint64_t` 微秒；无堆、无任务、无内部时钟。每个对象先清零，有 `Init` 的对象还要检查初始化结果。表、回调上下文和阈值数组由应用持有且生命周期覆盖实例，表初始化后不修改。回调不得重入同一实例，跨任务同步由调用方负责。无效结果不得当作控制指令；全局失能、超时和本地保护独立于行为逻辑。

| 模块 | 使用约定 |
| --- | --- |
| `lib_signal` | 每种信号独占实例。延时达到阈值即生效，脉冲由上升沿触发且可重触发，锁存复位优先。仅在收到新有效数据时 Mark，首次前和超时边界均不新鲜。 |
| `lib_input` | 轴左右独立归一化，死区外重新缩放，expo 从线性到立方，单位增益填 1。旋钮分段从 0 开始，阈值递增且迟滞区不能重叠，首次采样不报换挡。按钮长按只报一次，双击按两次短按释放间隔判定，第二次仍同时报短按；时长 0 禁用对应手势。 |
| `lib_input_map` | 输入和输出缓冲区独立；每次先清零，按规则累加 `value * gain`，不隐式限幅。增量和边沿只在新输入帧传入一次。 |
| `lib_arbiter` | 表顺序优先，详见[仲裁说明](arbiter.md)。失能与无人命中不同。 |
| `lib_interlock` | 每条规则独占一个原因位，回调 true 表示禁止。全部检查，`entered/cleared` 与前一有效快照比较。无效输入时 `valid` 和 `allowed` 均为 false。 |
| `lib_rearm` | 每个独立请求使用一个实例。无效、失权或 reset 立即撤销授权；恢复后要求释放、回中或重新确认。确认必须先看到有效低电平，再收到高电平。 |
| `lib_constraint` | 每拍 Begin 后求闭区间交集，来源 0 表示原始上下界，同值保留先到者。空集或非有限约束在本拍不可恢复。Clamp 失败写零并返回 false，调用方必须处理。 |
| `lib_fault` | 每个故障一个实例。`active` 是滤波值，`blocked` 包含锁存，进入/退出按 blocked 计算。ACK 要求故障消失后看到低再看到高；LATCH 只可显式重新初始化。 |
| `lib_sequence` | Start 后第一拍 enter，每拍最多完成一步；超时（非零且达到期限）优先于 update，再判失败、完成。正常完成调用 exit，异常仅对已进入步骤调用 cancel。终态需 Reset 后再 Start。 |
| `lib_behavior` | 无递归记忆型行为树。先序数组，parent 为父下标，根填 0，span 为含自身的子树长度。每拍只 tick 一个叶子；顺序节点成功继续，选择节点失败继续。RUNNING 下拍续跑，Reset 取消运行叶子，终态下次从根开始。安全条件每拍在树外判断。 |
