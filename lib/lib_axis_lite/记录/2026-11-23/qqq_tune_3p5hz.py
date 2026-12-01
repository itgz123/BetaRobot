#!/usr/bin/env python3
"""2026-11-23 yaw TUNE 3.5 Hz 闭环复盘（ig/qqq.csv）。

当前配置：sine A=0.2 rad, f=3.5 Hz；pos_kp=12, vel_kp=1.2, ki=2。
同时比较 IMU 世界 yaw（控制反馈）与编码器关节角（真实关节）：
  - IMU 世界 yaw：CH1/CH2（I1/I2）
  - 编码器关节角：CH19（I19）；速度用位置差分，CH20 有约 1.5x 比例问题不直接用
"""
from __future__ import annotations
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mplconfig")
import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
repo = HERE.parents[3]
CSV = repo / "ig" / "qqq.csv"
F = 3.5
OUT = HERE / "qqq_tune_3p5hz.png"


def fit_sine(t, x, f):
    w = 2 * np.pi * f
    A = np.column_stack([np.ones(len(t)), np.cos(w * t), np.sin(w * t)])
    c, *_ = np.linalg.lstsq(A, x, rcond=None)
    amp = float(np.hypot(c[1], c[2]))
    ph = float(np.degrees(np.arctan2(-c[2], c[1])))
    resid = float(np.sqrt(np.mean((x - A @ c) ** 2)))
    return amp, ph, resid


def main():
    df = pd.read_csv(CSV)
    t = (df.I0 - df.I0.iloc[0]).values * 1e-6
    m = (t >= 2.3) & (t <= t[-1] - 0.05)
    tt = t[m]
    w = 2 * np.pi * F

    # 编码器关节角去均值后作为真实关节；位置差分求真实速度
    enc = df.I19.values
    enc_u = np.unwrap(enc)
    h = 10
    enc_v = np.full(len(df), np.nan)
    enc_v[h:-h] = (enc_u[2 * h :] - enc_u[: -2 * h]) / (t[2 * h :] - t[: -2 * h])

    series = {
        "angle_ref": df.I4.values,
        "angle_imu": df.I1.values,
        "angle_enc": enc - enc.mean(),
        "speed_ref": df.I5.values,
        "speed_imu": df.I2.values,
        "speed_enc": enc_v,
    }
    stats = {}
    for k, x in series.items():
        if np.isnan(x[m]).any():
            continue
        amp, ph, res = fit_sine(tt, x[m], F)
        stats[k] = (amp, ph, res)

    pos_err_imu = df.I4.values[m] - df.I1.values[m]
    # 编码器与 IMU 的零位不同：先各自去均值再比，避免把基座零位差算成跟踪误差
    ref_ac = df.I4.values[m] - df.I4.values[m].mean()
    enc_ac = enc[m] - enc[m].mean()
    pos_err_enc = ref_ac - enc_ac
    vel_err = df.I5.values[m] - df.I2.values[m]

    lines = []
    lines.append("# yaw TUNE 3.5 Hz 闭环复盘（ig/qqq.csv）\n")
    lines.append(f"本次数据：A=0.2 rad，f={F} Hz；pos_kp=12，vel_kp=1.2，ki=2。")
    lines.append("分析后已把代码里的 vel_kp 改为 1.4（下一步实验）。\n")
    lines.append("## 3.5 Hz 正弦拟合（稳态 2.3 s 之后）\n")
    lines.append("| 信号 | 幅值 | 相位 (°) | 拟合残差 RMS |")
    lines.append("|---|---|---|---|")
    for k, unit in [
        ("angle_ref", "rad"),
        ("angle_imu", "rad"),
        ("angle_enc", "rad"),
        ("speed_ref", "rad/s"),
        ("speed_imu", "rad/s"),
        ("speed_enc", "rad/s"),
    ]:
        if k in stats:
            a, p, r = stats[k]
            lines.append(f"| {k} | {a:.5f} {unit} | {p:+.2f} | {r:.5f} |")
    lines.append("")
    lines.append("## 跟踪误差（直接 RMS / 峰值）\n")
    lines.append("| 量 | RMS | 峰值 |")
    lines.append("|---|---|---|")
    lines.append(f"| IMU 世界 yaw 位置误差 | {np.sqrt(np.mean(pos_err_imu**2)):.5f} rad | {np.max(np.abs(pos_err_imu)):.5f} rad |")
    lines.append(f"| 编码器关节位置误差 | {np.sqrt(np.mean(pos_err_enc**2)):.5f} rad | {np.max(np.abs(pos_err_enc)):.5f} rad |")
    lines.append(f"| 速度误差（I13） | {np.sqrt(np.mean(vel_err**2)):.5f} rad/s | {np.max(np.abs(vel_err)):.5f} rad/s |")
    lines.append("")
    lines.append("## 力矩 / PID\n")
    lines.append("| 量 | RMS | 峰值 | 说明 |")
    lines.append("|---|---|---|---|")
    for c, name, note in [
        ("I12", "setref", "指令"),
        ("I3", "torque_fb", "实测（3.5 Hz 有衰减/延迟，只看趋势）"),
        ("I14", "vel P", "速度环 P"),
        ("I15", "vel I", "速度环 I"),
        ("I8", "inertia_ff", "J=0.015 前馈"),
        ("I9", "friction_ff", "摩擦前馈"),
    ]:
        x = df[c].values[m]
        lines.append(f"| {name} | {np.sqrt(np.mean(x**2)):.4f} Nm | {np.max(np.abs(x)):.4f} Nm | {note} |")
    lines.append("")
    lines.append("## 结论\n")
    lines.append("- 世界 yaw（IMU）幅值 0.2156 / 0.2000 = **1.078**，相位 +3.5°；")
    lines.append("- 编码器关节幅值 0.2075 / 0.2000 = **1.037**，真实关节速度幅值 4.413 / 4.398 = **1.003**；")
    lines.append("- 所以关节本身跟得很好，IMU 世界 yaw 的 7.8% 过冲里有一部分是基座/IMU（编码器只看到 3.7%）。")
    lines.append("- 速度环 P RMS 0.47 Nm、I 仅 0.008 Nm；稳态 setref 峰值 1.72 Nm，没有饱和。")
    lines.append("- 3.5 Hz 已接近位置环带宽，7% 左右误差属正常；真正的过冲主要来自前馈/基座，不是积分。")
    lines.append("")
    lines.append("## 下一步")
    lines.append("已先把 `vel_pid.kp` 从 1.2 调到 **1.4**（只加阻尼，pos_kp=12、ki=2 不动）。")
    lines.append("重跑同一个 3.5 Hz / 0.2 rad，重点对比：")
    lines.append("- IMU 世界 yaw 幅值是否从 1.078 降下来；")
    lines.append("- 编码器关节幅值是否仍接近 1.0；")
    lines.append("- vel P 峰值和 setref 是否明显变大。")
    lines.append("如果世界 yaw 过冲没降，说明主要是基座/IMU，不是 yaw 关节 PID，不要再盲目加增益。")
    lines.append("")

    report = "\n".join(lines)
    (HERE / "qqq_tune_3p5hz.md").write_text(report, encoding="utf-8")
    print(report)

    # ---- plot ----
    fig, ax = plt.subplots(4, 1, figsize=(13, 12))
    ax[0].plot(tt, series["angle_ref"][m], "r-", lw=1.2, label="ref angle")
    ax[0].plot(tt, series["angle_imu"][m], ".", ms=1, label="IMU yaw")
    ax[0].plot(tt, series["angle_enc"][m], ".", ms=1, alpha=0.5, label="encoder joint (dc removed)")
    ax[0].set_ylabel("angle [rad]")
    ax[0].legend()
    ax[0].grid(alpha=0.3)
    ax[0].set_title("qqq.csv: yaw TUNE 3.5 Hz, A=0.2 rad, pos_kp=12 / vel_kp=1.2")

    ax[1].plot(tt, series["speed_ref"][m], "r-", lw=1.2, label="ref speed")
    ax[1].plot(tt, series["speed_imu"][m], ".", ms=1, label="IMU yaw_rate")
    ax[1].plot(tt, series["speed_enc"][m], ".", ms=1, alpha=0.5, label="encoder d(angle)/dt")
    ax[1].set_ylabel("speed [rad/s]")
    ax[1].legend()
    ax[1].grid(alpha=0.3)

    ax[2].plot(tt, df.I12.values[m], ".", ms=1, label="setref")
    ax[2].plot(tt, df.I8.values[m], "-", lw=0.8, alpha=0.7, label="inertia ff")
    ax[2].plot(tt, df.I9.values[m], "-", lw=0.8, alpha=0.7, label="friction ff")
    ax[2].plot(tt, df.I14.values[m], ".", ms=1, alpha=0.5, label="vel P")
    ax[2].plot(tt, df.I15.values[m], ".", ms=1, alpha=0.5, label="vel I")
    ax[2].set_ylabel("torque [Nm]")
    ax[2].legend()
    ax[2].grid(alpha=0.3)

    ax[3].plot(tt, pos_err_imu, ".", ms=1, label="IMU pos err")
    ax[3].plot(tt, pos_err_enc, ".", ms=1, alpha=0.6, label="encoder pos err (AC)")
    ax[3].plot(tt, vel_err, ".", ms=1, alpha=0.4, label="vel err")
    ax[3].set_ylabel("error [rad / rad/s]")
    ax[3].set_xlabel("t [s]")
    ax[3].legend()
    ax[3].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT, dpi=120)
    plt.close(fig)
    print(f"[输出] {OUT}")


if __name__ == "__main__":
    main()
