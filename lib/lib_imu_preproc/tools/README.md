# BMI088 标定工具（云台与底盘）

`lib_imu_eskf` 不访问硬件和 VOFA。应用读取 BMI088 样本与温度并更新滤波器，
再从 `LibImuEskfData_s` 取数，写入连续 19 个通道并统一发帧。

- 云台：选择 `VOFA_MODE_IMU`，用 `--base 1` 解析 CH1~CH19。
- 底盘：关闭互斥的辨识模式，启用 `APP_IMU_VOFA_ENABLE`，将 `APP_IMU_VOFA_BASE_CH`
  放在底盘观测帧之后，确保 `VOFA_CHANNELS >= APP_IMU_VOFA_BASE_CH + 18`。
  解析时传 `--base` 指定实际起始通道。脚本默认 26 仅用于兼容历史记录。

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
  `appdrvlib_chassis_eskf.c` 的 `s_bmi088_calib.gyro.bias` 直接引用这三个宏。
- 温度跨度 ≥3℃ 会自动拟合 `bias_tempco`；此时脚本会额外打印要填到
  `s_bmi088_calib` 的 `.gyro.bias_tempco` 和 `.temp_ref`。否则 tempco=0，只更新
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

- 如果开舵向 LibMotor 自己的 VOFA（`APP_STEER_VOFA_ENABLE=1`），它自己会 `VofaSend`，
  会和控制帧抢发送者；用控制帧时保持 0。
- 标定的是**传感器系**的零偏；`LibImuCalib_s` 里 `scale`/`misalign` 留 0（=不修正），
  `acc` 的 bias/scale/misalign 还需六位置标定，当前先留 0；安装矩阵由 `robot_def.h` 提供。
- 温度列是模块的原始温度；模块内部对温度有 0.01 低通，慢速扫温下差异可忽略。
- 脚本会丢弃 VOFA+ 记录损坏的行（缺时间戳/字段数不对/1e30 量级垃圾），并在布局不对时拒绝输出。

## 4. 底盘固件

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
- ESKF 的标定块包含：块内 CH4~6 传感器系 gyro、CH7~9 传感器系 acc、
  CH10 dt、CH12 温度、CH13~15 本帧生效零偏、CH16~19 四元数（绝对通道 =
  base + 偏移 -1）；标定工具就是按这个布局解析的。
- 标定记录见 `data/1/analysis/chassis_calibration_2026-12-14.md`。
