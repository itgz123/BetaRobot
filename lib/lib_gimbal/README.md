# lib_gimbal：双轴云台附加前馈

只处理外 Yaw、内 Pitch，不持有电机、反馈控制器或轨迹状态。两轴各保留一个 `AxisPidLiteInstance`。下 Pitch 固定时按两轴使用，起落过程不属于本模型。

## 接入

在 `app_cfg.h` 启用 `LIB_GIMBAL_USED` 和原有 Axis Lite 依赖。每拍用同一份观测算一次增量，再交给两个单轴实例：

```c
const LibGimbalFF_s extra = LibGimbalFeedforward(&model, &observation);
yaw_request = AxisPidLiteCalculateWithFF(&yaw_axis, &yaw_state, &yaw_ref, extra.yaw);
pitch_request = AxisPidLiteCalculateWithFF(&pitch_axis, &pitch_state, &pitch_ref, extra.pitch);
```

仍按原流程调用 `AxisPidLiteLimitTorque` 和下发接口。增量是轴侧量，Axis Lite 统一处理闭环、陷波、减速比和最终限幅。`AxisPidLiteCalculate` 等价于本拍传全零增量。模型不写回标称惯量，不重算 K。

## 输入与约定

- 基座坐标前 X、左 Y、上 Z。IMU 在 Yaw 之后、Pitch 之前，`base_to_world` 为该基座到世界的单位四元数，世界 +Z 向上。
- `θ = pitch_angle` 是相对基座的机械角，水平为零，抬头为正（绕负 Y 转）；`v = pitch_rate` 是它的相对角速度。不要用末端世界俯仰角代替。
- `w = yaw_axis_rate` 是去零偏的基座陀螺 Z 分量，不是 Yaw 编码器相对底盘的速度，也不是欧拉航向角导数。底盘自转而云台在世界中静止时，`w = 0`。
- 惯性项假设两轴正交相交、零位主轴对齐，只取绕 Yaw 轴的运动。基座倾斜时重力按实际姿态投影；变惯量仍乘既有 Yaw 参考加速度，世界航向加速度只在近水平时近似轴向加速度。未建模底盘平动、横滚/俯仰动态、惯性积或下 Pitch 动力学。

## 四项补偿

`ΔJ = inertia_delta = Ix − Iz`，两个惯量均为 Pitch 总成折算到两轴交点的值。`J0` 仍是单轴 Yaw 水平惯量。`s = ΔJ sin(2θ)`。

| 增量 | 表达式 | 归属 |
| --- | --- | --- |
| Yaw 变惯量 | `ΔJ sin²θ`，与 `J0` 相加后乘预览参考加速度 | Yaw J |
| Yaw 科氏力矩 | `s v w` | Yaw J |
| Pitch 离心力矩 | `−s w² / 2` | Pitch J |
| Yaw 倾斜重力补偿 | `Hx up.y − Hy up.x` | Yaw G |

`up` 为世界向上单位向量在基座系的表示。各重力参数是已乘 g 的带符号质量一阶矩（N·m）：

```text
Hx = yaw_gravity_x + pitch_gravity_x cosθ − pitch_gravity_z sinθ
Hy = yaw_gravity_y
```

`yaw_gravity_x` 只含不随俯仰变化的部分，`yaw_gravity_y` 含所有随 Yaw 旋转的质量。`pitch_gravity_x/z` 是内框零位相对俯仰轴的分量，只参与 Yaw 投影，不会再次给 Pitch 补重力。基座水平时 Yaw 重力矩为零，不必再按航向角拟合余弦。

App 初始五个系数全为零。先只填 `GIMBAL_INERTIA_DELTA` 即可验证三项惯性耦合；四个重力系数可独立辨识。G/J 沿用各轴掩码，内部激励等待期间只补 G；速度耦合用实时观测，不对它做轨迹预览。VOFA 的 `gravity_ff` 和 `inertia_ff` 已包含对应增量。

主机验证：在主仓库执行 `bash lib/tools/test_control.sh gimbal axis_pid_lite`。
