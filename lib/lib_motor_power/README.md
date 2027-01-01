# lib_motor_power

在应用 CMake 中选择 `LIB_MOTOR_POWER`，框架自动引入 `LIB_RLS`。包含 `lib_motor_power.h`。每个实例对应一组共用参数的电机，电流和角速度均取电机轴侧且正方向一致。功率量测应覆盖整组电机。

```text
P = Kt Σ(Iω) + k1 Σ|ω| + k2 ΣI² + k3
```

`LIB_MOTOR_POWER_INSTANCE_DEF(group)` 静态分配独立的三参数 RLS。应用通过 `LibMotorPowerConfig_s` 显式提供 Kt、k1、k2 的物理初值、正归一化尺度、组静态损耗 k3、遗忘因子、协方差初值及上下限、参数范围、新息限幅和更新开关。参数范围作用于各物理量除以对应尺度后的值。调用 `LibMotorPowerInit(&group, &cfg)`，返回 0 表示成功。

`LibMotorPowerInput_s` 中两个数组各有 `count` 项，调用期间有效。传入有限的 `power_meas_w`。仅预测时可填 0 并清除 `valid`。`LibMotorPowerUpdate` 在配置允许更新、量测有效且 RLS 未冻结时先拟合，再用当前参数输出功率分项与总和。用 `out.valid` 检查预测，用 `out.updated` 检查本次拟合。

`LibMotorPowerSetK3` 更改静态项，`LibMotorPowerReset` 恢复三参数初值并保留当前静态项。采样时序、量测新鲜度、静态标定条件和总功率预算由调用方管理。

在本目录运行 `bash tools/test_motor_power.sh`，示例见 [测试代码](tools/test_motor_power.c)。
