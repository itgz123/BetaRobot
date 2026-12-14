# BMI088 标定工具（ESKF，底盘）

底盘控制已经接入 ESKF。VOFA 用 axis 风格：ESKF 模块只写通道，app 的 active VOFA 函数统一发帧。

**当前固件（2026-12-14 IMU 安装位置标定）**

- app 的 CH1~CH25 当前由 `ChassisVofaImuMountCalibSend` 发 IMU 安装位置（杆臂）标定帧：
  CH1~CH15 数据，CH16~CH25 置 0，常发
- yaw 诊断 static 函数 `ChassisVofaYawDiagSend` 保留在 app_chassis.c，当前未调用；
  复现 w 异常时把 `AppChassisRun` 的调用切回它
- ESKF 标定块关闭：`APP_IMU_VOFA_ENABLE=0`、`VOFA_CHANNELS=25`
- `APP_STEER_VOFA_ENABLE` 仍默认 0；app 帧常发时不要开
- 当前杆臂标定帧不是 bmi088_calib/mount_calib 的输入

**切回零偏/温漂/安装角标定**：把 `VOFA_CHANNELS` 改 44、`APP_IMU_VOFA_ENABLE=1`；
app 帧（当前是杆臂标定帧 CH1~15 + 0）仍在，ESKF 标定块写 CH26~CH44
（`APP_IMU_VOFA_BASE_CH=26`，base+0~18），下面的标定工具解析 CH26~CH44；控制不受影响。
标定工具默认 `--base 26`。

```c
#define VOFA_CHANNELS        44
#define APP_IMU_VOFA_BASE_CH 26u
#define APP_IMU_VOFA_ENABLE  1u
```

`APP_IMU_VOFA_ENABLE=1` 时 `base+18` 不能超过 `VOFA_CHANNELS`；`app_chassis.c` 有编译期检查。

当前 IMU 安装位置（杆臂）标定帧（`ChassisVofaImuMountCalibSend`）：

- CH1~3 IMU 机体系 acc x/y/z = `R_mount * acc_sensor`，**未做杆臂补偿** (m/s²)
- CH4~6 IMU 机体系 gyro x/y/z (rad/s)
- CH7~9 ESKF euler roll/pitch/yaw (rad)
- CH10~12 轮速正解 vx / vy / w（车体系，m/s、m/s、rad/s）
- CH13 IMU valid
- CH14 `force_block` 位掩码（bit0 comm 离线 / bit1 θ 无效 / bit2 STOP）
- CH15 θ valid
- CH16~25 置 0（帧长仍 25，留给保留的 yaw 诊断函数）

采集时 `CHASSIS_IMU_POS_*` 保持 0；该函数直接用 `acc_sensor` 乘安装矩阵，不依赖当前杆臂值。
纯 yaw 转动只能辨识 x/y 杆臂，z 需要俯仰/横滚激励。

保留的 yaw 诊断帧（`ChassisVofaYawDiagSend`，static，当前未调用）：

- CH1 ESKF euler yaw (rad)；CH2 roll；CH3 pitch
- CH4 IMU 基座 z 角速度 = `g_chassis_w_fb`（控制 w 反馈，rad/s）
- CH5 ESKF `data.yaw_rate=(R·ω)_z` (rad/s)
- CH6 ESKF valid
- CH7 云台 yaw 电机反馈 → θ (rad)；CH8 θ valid
- CH9 yaw 角度误差 (rad)
- CH10 w_cmd (rad/s)；CH11 w_cmd − w_fb；CH12 w_ff（云台 w 前馈）
- CH13 yaw 速度环输出 Mz (N·m)
- CH14 轮速正解 w (rad/s，仅对照)
- CH15 `force_block` 位掩码（bit0 comm 离线 / bit1 θ 无效 / bit2 STOP）
- CH16~19 云台 yaw DM4310：position / speed / torque / error
- CH20~22 w 速度环 PID P/I/D (N·m)
- CH23~25 yaw 角度环 PID P/I/D (rad/s)

## 1. 零偏 / 温漂标定（bmi088_calib.py）

数据要求：

- 上电后底盘保持静止/失能（不要驱动电机），IMU 放在水平台面。
- 零偏：静止 90~120 s 足够（脚本会按 1/√T 报精度）。
- 温漂：自热扫温 30~60 min，让温度跨过 >3℃；只标常温零偏就录 90~120 s。
- VOFA+ 选 JustFloat，记录 CSV；录制期间不要碰底盘/线缆。

命令：

```bash
python3 bmi088_calib.py static.csv --skip 20 --tail 100
```

- 默认按 `base=26` 解析；旧的 25 通道标定数据用 `--base 1`。
- 输出 `CHASSIS_IMU_GYRO_BIAS_X/Y/Z` 三个宏，粘到 `robot_def.h` 的 IMU 标定段；
  `app_chassis.c` 的 `s_bmi088_calib_eskf.gyro.bias` 直接引用这三个宏。
- 温度跨度 ≥3℃ 会自动拟合 `bias_tempco`；此时脚本会额外打印要填到
  `app_chassis.c` 的 `.gyro.bias_tempco` 和 `.temp_ref`。否则 tempco=0，只更新
  参考温度下的零偏。自热扫温段建议加 `--no-allan`。
- `--csv-resid out.csv` 可导出残差，便于在 VOFA+ 再看一眼。
- 当前标定若已有 `bias_tempco`，新数据温差不足 3℃ 时脚本会用 tempco=0 并在输出里警告；
  此时不要直接覆盖，需录够温差或手工保留旧系数。

## 2. 安装矩阵标定（bmi088_mount_calib.py）

只在重新安装 IMU 后需要。IMU 静止、底盘水平，录 30 s 以上：

```bash
python3 bmi088_mount_calib.py static.csv
```

脚本用静态重力方向辨识 roll/pitch，yaw 沿用当前 `robot_def.h` 的值（重力不可观测）。
默认当前矩阵是底盘的 `X=+x, Y=-y, Z=-z`（IMU z 朝下）。输出 9 个
`CHASSIS_IMU_*_AXIS_*` 宏，粘回 `robot_def.h`。地面不水平会整段算进倾角。
默认 `base=26`；旧的 25 通道数据加 `--base 1`。

## 3. 注意

- ESKF 标定块和 app 帧在**同一帧**里：ESKF 模块只写通道（base+0~base+18），
  app 的 `ChassisVofaSend` 调 `VofaSend`。app 只需要开 `APP_IMU_VOFA_ENABLE`。
- 如果开舵向 LibMotor 自己的 VOFA（`APP_STEER_VOFA_ENABLE=1`），它自己会 `VofaSend`，
  会和控制帧抢发送者；用控制帧时保持 0。
- 标定的是**传感器系**的零偏；`LibImuCalib_s` 里 `scale`/`misalign` 留 0（=不修正），
  `acc` 的 bias/scale/misalign 还需六位置标定，当前先留 0；安装矩阵由 `robot_def.h` 提供。
- 温度列是模块的原始温度；模块内部对温度有 0.01 低通，慢速扫温下差异可忽略。
- 脚本会丢弃 VOFA+ 记录损坏的行（缺时间戳/字段数不对/1e30 量级垃圾），并在布局不对时拒绝输出。
- 新帧：CH1~CH25 是 app 帧（当前 yaw 诊断；标定时保留），CH26~CH44 是 ESKF 块；
  只有 app 帧（没开 ESKF 块）会被布局自检拒绝。

## 4. 当前固件

- 控制已接入 ESKF：`yaw_rate = gyro.z - bg.z`（基座 z 轴）、
  `pitch = -euler.pitch`（ESKF 标准 ZYX 正=低头，底盘按注释取抬头为正）、
  `roll = euler.roll`（左侧抬高为正）。旧 LKF、`drvlib_bmi088_calib`、
  `lib_imu_transform` 已删除。
- 上电/复位时保持底盘静止：ESKF 播种条件含 `|ω|<1.5`；未播种时
  `g_chassis_imu_valid=0`，控制侧 yaw rate/坡度前馈为 0。
- 注意：旧的 acc 公式 `atan2(-acc.x, acc.z)` 实际算出来是低头为正，和原注释
  “抬头为正”相反；现在按注释/坡度前馈的约定接，实车若发现坡度前馈方向反了，
  先核对这一点。
- `APP_IMU_BIAS_EST_DISABLE=1`：零偏残差冻结，使用 `robot_def.h` 的离线零偏；
  后续若要在线估零偏再改 0。
- `APP_IMU_GYRO_GATE=1.5`：小陀螺模式 `APP_CHASSIS_GYRO_W=3 rad/s` 时 acc 会被门掉，
  靠陀螺维持姿态，停转后 acc 恢复，属预期行为。
- ESKF 的 CH26~CH44 块包含：块内 CH4~6 传感器系 gyro、CH7~9 传感器系 acc、
  CH10 dt、CH12 温度、CH13~15 本帧生效零偏、CH16~19 四元数（绝对通道 =
  base + 偏移 -1）；标定工具就是按这个布局解析的。
- 标定记录见 `data/1/analysis/chassis_calibration_2026-12-14.md`。
