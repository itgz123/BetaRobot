# ig/qqq.csv 诊断（yaw TUNE，PID 全 0）

## 1. 数据概况

| 项目 | 值 |
|---|---|
| 行数 | 16745 |
| 时长 | 33.56 s |
| 0 ~ 2.47 s | 全 0（日志开始时 yaw 轴还没被调用） |
| 2.47 ~ 7.47 s | yaw 轴使能后的 5 s 延时，setref 恒 0 |
| 7.47 ~ 30.37 s | TUNE 正弦 + 前馈，反馈增益全 0 |
| 30.37 ~ 33.56 s | **残值**：yaw_axis 已不再计算，VOFA 每拍重发上一拍通道 |

TUNE 参考：`sine_params.amplitude=0.2 rad, freq=2 Hz`
→ ref_vel 幅值 2.513 rad/s，ref_acc 幅值 31.58 rad/s²（数据 I5/I6 完全对上）。

## 2. 实际结果

| 量 | 值 |
|---|---|
| 实际速度均值 / 最小 | -7.03 / -14.20 rad/s |
| ref_vel 均值 | +0.219 rad/s（正弦） |
| 速度误差 I13 均值 / 最大 | 7.25 / 13.61 rad/s |
| 累计角度 | **-22.95 圈**（unwrap 后 -144.2 rad） |
| setref 均值 / 实测力矩均值 | -0.229 / -0.194 Nm |

**反馈项全为 0**：I14（P）=0、I15（I）=0、I16（D）=0，且
`I12 = I8(inertia_ff) + I9(friction_ff)` 精确成立（误差 <1e-6）。

## 3. 根因

当前 `yaw_axis_cfg` 把两个环都关死了：

```c
.pos_pid = { .kp = 0.0f },
.vel_pid = { .kp = 0.0f, .ki = 0.0f, ... },
```

所以 TUNE 阶段不是“位置跟踪”，而是**纯前馈开环**：
`setref = J·ref_acc + friction(actual_speed)`。

- 轴一开始被微小扰动带到负速；
- 摩擦前馈按**实际速度**给负向补偿，负速越大补偿越负；
- 没有 P/I 去纠正，残余力矩（约 -0.006 Nm）在 26 s 内积分成 -10 rad/s；
- 速度误差随之涨到 13.6 rad/s，角度累计 -23 圈。

这不是传感器/摩擦模型突然坏了，而是**开环**的必然结果。

## 4. 前馈模型其实基本对

用 TUNE 段均值估算：

- 平均 |ω| ≈ 7.03 rad/s；
- 实测力矩均值 -0.194 Nm，J·α ≈ -0.0056 Nm（α≈-0.376 rad/s²，由速度线性拟合）；
- 反推物理摩擦 ≈ 0.188 Nm；
- 模型在该速度给出 `0.0053×7.03 + 0.1412 = 0.178 Nm`。

模型只差约 **10 mNm**，但已经超出辨识范围（0.5~4 rad/s），而且开环没有反馈吸收这 10 mNm。残余力矩积分 26 s 正好得到约 -10 rad/s，和实测吻合。

## 5. 日志末尾 3.2 s 是残值

30.37 s 之后 yaw_axis 不再被调用（云台状态变成 disable），但 `VofaSend()` 仍在每拍发送；
通道没有被重写，所以日志里一直重复最后一拍的值（-11.1 rad/s、-0.573 Nm），
看起来像“轴还在匀速转”，实际不是。

已改：`AppGimbalRun` 在 `yaw_on == 0` 时把 yaw 占用的 CH1~CH22 清零，
以后日志末尾会显示 0，而不是残值。

## 6. 建议

### 6.1 要调 TUNE 跟踪：恢复非零增益

当前注释和实际值也不一致（注释写 0.55/2、25/6.25，实际是 0）。
按上一版非零整定值恢复：

```c
.pos_pid = { .kp = 12.0f },
.vel_pid = {
    .kp = 1.2f,
    .ki = 2.0f,
    .integral_limit = 0.2f,
    .coef_a = 0.3f,
    .coef_b = 0.1f,
    .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_TRAPEZOID_INTEGRAL | PID_ENABLE_CHANGING_INTEGRATION,
},
```

然后重跑 TUNE。若想按注释里的 MIT 等效（vel_kp=0.8、pos_kp=6.25），
就从 0.8/6.25 起调，但不要再把两者同时置 0。

### 6.2 要验证前馈/摩擦：不要在自由轴上开环跑

前馈是按实际速度算的，自由轴 + 零反馈 = 残余力矩积分漂移。
验证摩擦前馈应该：
- 用 `AXIS_LITE_STAGE_IDENTIFY_FRICTION_CV` 的速度闭环，比较稳态 setref 与模型；或
- 机械上约束/夹住 yaw 轴做堵转力矩测试；或
- 至少保留一个小的 `vel_pid.kp` 做阻尼。

### 6.3 摩擦参数

多速度辨识值（setref 口径）已经写进 `params`：

```c
.friction_coulomb_pos = 0.1208f,
.friction_viscous_pos = 0.0057f,
.friction_coulomb_neg = 0.1412f,
.friction_viscous_neg = 0.0053f,
```

这组值本身没问题；本次开环跑飞不是它们造成的。

## 7. 图

见 `qqq_diagnosis.png`：实际角度/速度、setref/inertia/friction 前馈、速度误差与 P/I。
