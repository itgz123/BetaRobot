# lib_motor_dynamics

在应用 CMake 中选择 `LIB_MOTOR_DYNAMICS`，包含 `lib_motor_dynamics.h`。每根轴提供独立的 `LibMotorDynamicsConfig_s` 与清零的 `LibMotorLoadObserver_s`。角速度、力矩、转动惯量与摩擦参数应统一折算到同一根轴。

- `LibMotorDynamicsFrictionNm` 按实际转向选择正反向库仑摩擦和两段黏性系数。以正数填写两方向的幅值、过零速度尺度和分段速度。两段在分段速度处连续。
- `LibMotorDynamicsFeedforwardNm` 将摩擦补偿与惯量乘指令角加速度相加。上层负责将车体加速度投影到轴上。
- `LibMotorDynamicsObserve` 按反馈时间戳积分，使用实测驱动力矩扣除摩擦补偿和角动量变化。力臂 `radius_m` 取正值，`force_n` 表示沿驱动正方向的等效负载，包含未建模阻力。

```text
R ∫F dt = ∫(τdrive − τfriction) dt − J Δω
```

`now_us` 与 `stamp_us` 共用单调时基。重复帧不积分，过期帧清空状态，时间回退或帧间隔过大时重新预热。经过 3 倍 `tau_us` 才置 `valid`。调用方提供标定参数并设置 `calibrated`，未标定时输出零前馈，观测无效。

在本目录运行 `bash tools/test_motor_dynamics.sh`，示例见 [测试代码](tools/test_motor_dynamics.c)。
