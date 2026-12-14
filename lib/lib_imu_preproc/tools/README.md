# BMI088 标定工具（ESKF）

app 本身不再发 CH1~CH30 VOFA；这些脚本吃的是 **ESKF 模块自己的标定 VOFA**。
标定前在 `app/all_rudder_gimbal/app_parameter.h` 的 IMU 段打开：

```c
#define GIMBAL_IMU_VOFA_ENABLE 1
```

打开后 ESKF 自己发 CH1~CH19（传感器系 gyro/acc、温度、本帧生效零偏、四元数）；
其它模块的 `vofa_enable` 必须保持 0。标定完成后改回 0 并重新编译烧录。

## 1. 零偏 / 温漂标定（bmi088_calib.py）

数据要求：

- 云台失能/不使能，IMU 静止放在水平台面（底座水平，不要用手扶着）。
- 零偏：静止 90~120 s 足够（脚本会按 1/√T 报精度）。
- 温漂：自热扫温 30~60 min，让温度跨过 >3℃；只标常温零偏就录 90~120 s。
- VOFA+ 选 JustFloat，记录 CSV；录制期间不要碰 IMU/线缆。

命令：

```bash
python3 bmi088_calib.py static.csv --skip 20 --tail 100
```

- 输出 `LibImuCalib_s s_bmi088_calib_eskf`，粘到 `app_gimbal.c`，重新编译烧录。
- 温度跨度 ≥3℃ 会自动拟合 `bias_tempco`；否则 tempco=0，只更新参考温度下的零偏。
  自热扫温段建议加 `--no-allan`（温度趋势会干扰 Allan 噪声分析）。
- `--csv-resid out.csv` 可导出残差，便于在 VOFA+ 再看一眼。
- 当前标定若已有 `bias_tempco`，新数据温差不足 3℃ 时脚本会用 tempco=0 并在输出里警告；
  此时不要直接覆盖，需录够温差或手工保留旧系数。

## 2. 安装矩阵标定（bmi088_mount_calib.py）

只在重新安装 IMU 后需要。IMU 静止、底座水平，录 30 s 以上：

```bash
python3 bmi088_mount_calib.py static.csv
```

脚本用静态重力方向辨识 roll/pitch，yaw 沿用当前 `robot_def.h` 的值（重力不可观测）。
输出 `GIMBAL_IMU_AXIS_X/Y/Z`，粘回 `robot_def.h`。地面不水平会整段算进倾角。

## 3. 注意

- 同一个 VOFA 通道同一时刻只能有一个发送者：`GIMBAL_IMU_VOFA_ENABLE=1` 时由 ESKF
  自己发 CH1~CH19；其它模块的 `vofa_enable` 必须为 0（它们也会写 CH 通道）。
- 标定的是**传感器系**的零偏；`LibImuCalib_s` 里 `scale`/`misalign` 留 0（=不修正），
  `acc` 的 bias/scale/misalign 还需六位置标定，当前先留 0；安装矩阵由 `robot_def.h` 提供。
- 温度列是模块的原始温度；模块内部对温度有 0.01 低通，慢速扫温下差异可忽略。
- 脚本会丢弃 VOFA+ 记录损坏的行（缺时间戳/字段数不对/1e30 量级垃圾），并在布局不对时拒绝输出。
- CSV 必须是 ESKF 的 CH1~CH19 标定 VOFA 布局；旧固件/其它发送者的日志会被自检拒绝。

## 4. 当前固件

- BMI088 驱动/采样配置、ESKF 噪声/门限/杆臂、`GIMBAL_IMU_VOFA_ENABLE` 都在
  `app_parameter.h` 的 IMU 段；安装轴向 `GIMBAL_IMU_AXIS_*` 仍在 `robot_def.h`；
  标定表 `s_bmi088_calib_eskf` 仍在 `app_gimbal.c`。
- 控制姿态已统一走 ESKF；旧 LKF、`drvlib_bmi088_calib`、`lib_imu_transform` 已删除。
- 上电初始 yaw 原点由 ESKF 播种决定；cmd 会在停止/失能档从 `gimbal2cmd` 的
  `yaw_position` 重新播种。ESKF 播种条件含 `|ω|<1.5`，上电时基座保持静止，
  否则播种时刻不同会让 yaw 原点发生变化。
- 控制不再有在线零偏估计（旧 LKF 的在线 bias 估计随其删除）；当前校准表
  只含 25.38℃ 的陀螺零偏、`bias_tempco=0`。温度变化大时会有残余 tilt/yaw 漂移，
  长期使用需要补温漂标定。
- 控制用 yaw 速度仍是 app 里按 ESKF euler + base gyro 算的 Euler ψ̇，不是
  `eskf_data.yaw_rate`（`(R·ω)_z`）。
- 验证：临时把 `GIMBAL_IMU_VOFA_ENABLE` 置 1，录 ESKF 的 CH1~CH19 静置段看 euler；
  或直接用 Live Watch 看 app 变量。app 本身不再发 VOFA。
