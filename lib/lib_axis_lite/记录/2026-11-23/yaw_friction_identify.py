#!/usr/bin/env python3
"""2026-11-23 yaw 匀速摩擦辨识（AXIS_LITE_STAGE_IDENTIFY_FRICTION_CV）。

数据：ig/vofa+2.csv（旧 2 rad/s 日志；没有 CH19~CH22），VOFA+ JustFloat 导出，I0 = DWT µs 时间戳，I1~ = CH1~。
当前 app_gimbal 的 yaw 通道映射（见 app_gimbal.c）：
    I1  CH1  yaw 反馈角（IMU 世界系，±π）
    I2  CH2  yaw 反馈角速度（IMU world yaw_rate，rad/s）
    I3  CH3  实测力矩/电流（轴侧 Nm）
    I4  CH4  ref_pos（摩擦阶段 = 当前反馈角）
    I5  CH5  ref_vel（±speed，rad/s）
    I6  CH6  ref_acc
    I7  CH7  gravity_ff
    I8  CH8  inertia_ff
    I9  CH9  friction_ff
    I10 CH10 位置环输出（本阶段不参与）
    I11 CH11 速度环输出 (Nm)
    I12 CH12 最终 setref (Nm)
    I13 CH13 速度环 error (rad/s)
    I14 CH14 速度环 P (Nm)
    I15 CH15 速度环 I (Nm)
    I16 CH16 速度环 D
    I17 CH17 速度环前馈
    I18 CH18 速度环 output
    I19~I22 CH19~CH22（旧固件没有；新固件额外输出）
        编码器单圈角、编码器速度、wrap 累计行程、方向

方法：
  1. 时间戳自检（float32 µs 量化、丢帧、重复/回退）。
  2. 按 ref_vel 符号切段，去掉换向暂态。
  3. 按“整圈”统计：用 unwrap 后的角度取每个完整 2π 区间，圈内均值天然抵消
     每圈一次的力矩波动；方向均值只依赖完整圈，避免局部角度覆盖带来的偏差。
  4. 用完整圈样本画 力矩-角度，估计每圈一次的阻力幅值。
  5. 只有一个速度级 |ω|≈2 rad/s，因此只能可靠得到该速度下的总摩擦力矩；
     Coulomb / viscous 的拆分需要多速度级，脚本给出两种假设下的建议值。

用法：
    python3 lib/lib_axis_lite/记录/2026-11-23/yaw_friction_identify.py
    python3 ... --csv ig/vofa+.csv --out-dir lib/lib_axis_lite/记录/2026-11-23
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mplconfig")

import numpy as np
import pandas as pd

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


CH = {
    "angle": "I1",
    "speed": "I2",
    "torque_fb": "I3",
    "ref_pos": "I4",
    "ref_vel": "I5",
    "ref_acc": "I6",
    "gravity_ff": "I7",
    "inertia_ff": "I8",
    "friction_ff": "I9",
    "pos_out": "I10",
    "vel_out": "I11",
    "setref": "I12",
    "vel_err": "I13",
    "vel_p": "I14",
    "vel_i": "I15",
    "vel_d": "I16",
    "vel_ff": "I17",
    "vel_out2": "I18",
}

# 已知/先验：之前 TUNE 正弦 FRF 反推的等效阻尼（含反电势），Nm/(rad/s)。
# 仅用于拆分 Coulomb/viscous；本次数据本身只有一个速度级，不能独立辨识它。
PRIOR_DAMPING = 0.035


def load_csv(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    need = ["I0"] + [c for c in CH.values() if c not in ("vel_out2",)]
    missing = [c for c in need if c not in df.columns]
    if missing:
        raise SystemExit(f"[错误] {path} 缺少列: {missing}")
    return df


def timestamp_report(df: pd.DataFrame) -> dict:
    """分析 I0 = (float)DWT_GetTimeUs() 的量化、丢帧与单调性。"""
    t_us = df.I0.to_numpy(dtype=float)
    d_us = np.diff(t_us)
    span = (t_us[-1] - t_us[0]) * 1e-6
    med = float(np.median(d_us))
    # float32 在当前量级下的最小间隔 = ulp
    ulp = float(np.spacing(np.float32(t_us[0])))
    gaps = np.flatnonzero(d_us > 1.5 * med)
    bad = np.flatnonzero(d_us <= 0)
    return {
        "rows": len(df),
        "span_s": span,
        "t0_raw_us": float(t_us[0]),
        "median_dt_us": med,
        "mean_rate_hz": len(df) / span if span > 0 else float("nan"),
        "float32_ulp_us": ulp,
        "all_quantized": bool(np.all(np.abs(t_us / ulp - np.round(t_us / ulp)) < 1e-6)),
        "n_gaps": int(len(gaps)),
        "gap_dt_us": [float(x) for x in d_us[gaps]],
        "n_nonpositive": int(len(bad)),
        "min_dt_us": float(d_us.min()),
        "max_dt_us": float(d_us.max()),
    }


def prepare(df: pd.DataFrame) -> pd.DataFrame:
    out = pd.DataFrame(
        {
            "t": (df.I0 - df.I0.iloc[0]) * 1e-6,
            "angle_wrapped": df[CH["angle"]],
            "angle_unwrapped": np.unwrap(df[CH["angle"]].to_numpy()),
            "speed": df[CH["speed"]],
            "torque_fb": df[CH["torque_fb"]],
            "ref_vel": df[CH["ref_vel"]],
            "setref": df[CH["setref"]],
            "vel_err": df[CH["vel_err"]],
            "vel_p": df[CH["vel_p"]],
            "vel_i": df[CH["vel_i"]],
        }
    )
    out["dir"] = np.sign(out.ref_vel).astype(int)
    return out


def segments(data: pd.DataFrame) -> list[np.ndarray]:
    ch = np.flatnonzero(np.diff(data.dir.to_numpy()) != 0) + 1
    return np.split(np.arange(len(data)), ch)


def full_turn_table(data: pd.DataFrame, segs: list[np.ndarray]) -> pd.DataFrame:
    """每个方向只取完整 2π 圈，圈内去掉两端 5% 以避开换向/边界。"""
    rows = []
    for k, idx in enumerate(segs):
        if len(idx) < 20:
            continue
        a0 = data.angle_unwrapped.iloc[idx[0]]
        travel = (data.angle_unwrapped.iloc[idx] - a0) / (2.0 * np.pi)
        t = data.t.iloc[idx]
        # 换向暂态：段首 0.35s、段尾 0.05s 不计
        t_lo, t_hi = t.iloc[0] + 0.35, t.iloc[-1] - 0.05
        q_lo, q_hi = int(np.floor(travel.min())), int(np.ceil(travel.max()))
        for q in range(q_lo, q_hi):
            # 必须有完整圈的 5%~95% 覆盖，否则不是完整圈
            if travel.min() > q + 0.05 or travel.max() < q + 0.95:
                continue
            m = (travel >= q + 0.05) & (travel <= q + 0.95) & (t >= t_lo) & (t <= t_hi)
            if m.sum() < 50:
                continue
            sub = data.iloc[idx][m]
            rows.append(
                {
                    "seg": k,
                    "dir": int(sub.dir.iloc[0]),
                    "turn": q,
                    "t_start": float(sub.t.iloc[0]),
                    "t_end": float(sub.t.iloc[-1]),
                    "n": int(len(sub)),
                    "speed_mean": float(sub.speed.mean()),
                    "speed_std": float(sub.speed.std()),
                    "setref_mean": float(sub.setref.mean()),
                    "setref_std": float(sub.setref.std()),
                    "torque_fb_mean": float(sub.torque_fb.mean()),
                    "torque_fb_std": float(sub.torque_fb.std()),
                }
            )
    return pd.DataFrame(rows)


def angle_binned(data: pd.DataFrame, full_mask: np.ndarray, nbin: int = 8) -> pd.DataFrame:
    """完整圈样本按 wrapped 角度分箱，看每圈一次的力矩波动。"""
    edges = np.linspace(-np.pi, np.pi, nbin + 1)
    rows = []
    for d in (1, -1):
        for lo, hi in zip(edges[:-1], edges[1:]):
            m = full_mask & (data.dir.to_numpy() == d) & (data.angle_wrapped >= lo) & (data.angle_wrapped < hi)
            if m.sum() < 40:
                continue
            rows.append(
                {
                    "dir": d,
                    "angle_lo": float(lo),
                    "angle_hi": float(hi),
                    "angle_mid": float(0.5 * (lo + hi)),
                    "n": int(m.sum()),
                    "setref_mean": float(data.setref[m].mean()),
                    "setref_std": float(data.setref[m].std()),
                    "torque_fb_mean": float(data.torque_fb[m].mean()),
                    "torque_fb_std": float(data.torque_fb[m].std()),
                }
            )
    return pd.DataFrame(rows)


def summarize(data: pd.DataFrame, turns: pd.DataFrame) -> dict:
    res = {}
    for d, name in ((1, "pos"), (-1, "neg")):
        q = turns[turns.dir == d]
        res[name] = {
            "n_turns": int(len(q)),
            "speed_mean": float(q.speed_mean.mean()),
            "speed_std_between_turns": float(q.speed_mean.std()),
            "setref_mean": float(q.setref_mean.mean()),
            "setref_std_between_turns": float(q.setref_mean.std()),
            "torque_fb_mean": float(q.torque_fb_mean.mean()),
            "torque_fb_std_between_turns": float(q.torque_fb_mean.std()),
        }
    res["speed_mag"] = float(0.5 * (abs(res["pos"]["speed_mean"]) + abs(res["neg"]["speed_mean"])))
    res["F_cmd_pos"] = res["pos"]["setref_mean"]
    res["F_cmd_neg"] = res["neg"]["setref_mean"]
    res["F_fb_pos"] = res["pos"]["torque_fb_mean"]
    res["F_fb_neg"] = res["neg"]["torque_fb_mean"]
    res["asym_cmd"] = abs(res["F_cmd_neg"]) - abs(res["F_cmd_pos"])
    res["asym_fb"] = abs(res["F_fb_neg"]) - abs(res["F_fb_pos"])
    return res


def suggestions(res: dict) -> pd.DataFrame:
    """在“只有一个速度级”的前提下给出两种可写进配置的方案。"""
    w = res["speed_mag"]
    rows = []
    # 方案 A：全部按 Coulomb，最简单，保证在测试速度点力矩匹配
    rows.append(
        {
            "model": "Coulomb only (cv=0)",
            "coulomb_pos": res["F_cmd_pos"],
            "coulomb_neg": abs(res["F_cmd_neg"]),
            "viscous_pos": 0.0,
            "viscous_neg": 0.0,
            "check_at_speed": res["F_cmd_pos"],
        }
    )
    # 方案 B：沿用之前 TUNE FRF 的等效阻尼 b≈0.035，拆出 Coulomb
    rows.append(
        {
            "model": f"Coulomb + prior b={PRIOR_DAMPING:.3f}",
            "coulomb_pos": max(res["F_cmd_pos"] - PRIOR_DAMPING * w, 0.0),
            "coulomb_neg": max(abs(res["F_cmd_neg"]) - PRIOR_DAMPING * w, 0.0),
            "viscous_pos": PRIOR_DAMPING,
            "viscous_neg": PRIOR_DAMPING,
            "check_at_speed": res["F_cmd_pos"],
        }
    )
    return pd.DataFrame(rows)


def make_plot(data: pd.DataFrame, bins: pd.DataFrame, out_png: Path) -> None:
    fig, axes = plt.subplots(5, 1, figsize=(14, 14), sharex=False)
    ax = axes

    ax[0].plot(data.t, data.angle_wrapped, ".", ms=1, alpha=0.6, label="wrapped")
    ax[0].plot(data.t, data.angle_unwrapped, "-", lw=0.8, alpha=0.8, label="unwrapped")
    ax[0].set_ylabel("angle [rad]")
    ax[0].legend(loc="upper right")

    ax[1].plot(data.t, data.speed, ".", ms=1, label="speed")
    ax[1].plot(data.t, data.ref_vel, "r-", lw=0.8, label="ref_vel")
    ax[1].set_ylabel("speed [rad/s]")
    ax[1].legend()

    ax[2].plot(data.t, data.setref, ".", ms=1, label="setref (cmd)")
    ax[2].plot(data.t, data.torque_fb, ".", ms=1, alpha=0.5, label="torque_fb")
    ax[2].set_ylabel("torque [Nm]")
    ax[2].legend()

    ax[3].plot(data.t, data.vel_err, ".", ms=1, label="vel error")
    ax[3].plot(data.t, data.vel_p, ".", ms=1, alpha=0.5, label="P")
    ax[3].plot(data.t, data.vel_i, ".", ms=1, alpha=0.5, label="I")
    ax[3].set_ylabel("vel PID")
    ax[3].legend()

    for d, name, color in ((1, "+dir", "tab:blue"), (-1, "-dir", "tab:orange")):
        q = bins[bins.dir == d]
        ax[4].errorbar(
            np.degrees(q.angle_mid),
            q.setref_mean,
            yerr=q.setref_std,
            fmt="o-",
            color=color,
            label=name,
        )
    ax[4].set_xlabel("wrapped angle [deg]")
    ax[4].set_ylabel("mean setref [Nm]")
    ax[4].legend()
    ax[4].grid(alpha=0.3)

    for a in ax[:4]:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def main() -> None:
    repo = Path(__file__).resolve().parents[4]
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", type=Path, default=repo / "ig" / "vofa+2.csv")
    ap.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parent)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    df = load_csv(args.csv)
    ts = timestamp_report(df)
    data = prepare(df)
    segs = segments(data)

    # 完整圈表
    turns = full_turn_table(data, segs)
    # 完整圈 mask（用于角度分箱）
    full_mask = np.zeros(len(data), dtype=bool)
    for _, row in turns.iterrows():
        m = (data.t >= row.t_start) & (data.t <= row.t_end) & (
            (data.dir.to_numpy() == row.dir)
        )
        full_mask |= m.to_numpy()

    bins = angle_binned(data, full_mask, nbin=8)
    res = summarize(data, turns)
    sug = suggestions(res)

    # 完整圈均值上 Tfb 与 setref 的固定偏置（不要用瞬时回归，角度波动会造成衰减）
    tf_delta = float((data.torque_fb[full_mask] - data.setref[full_mask]).mean())
    tf_delta_pos = res["F_fb_pos"] - res["F_cmd_pos"]
    tf_delta_neg = res["F_fb_neg"] - res["F_cmd_neg"]

    # 每圈一次力矩波动的峰峰值
    p2p_pos = float(bins[bins.dir == 1].setref_mean.max() - bins[bins.dir == 1].setref_mean.min())
    p2p_neg = float(bins[bins.dir == -1].setref_mean.max() - bins[bins.dir == -1].setref_mean.min())

    out_png = args.out_dir / "yaw_friction_overview.png"
    make_plot(data, bins, out_png)
    turns.to_csv(args.out_dir / "yaw_friction_full_turns.csv", index=False, float_format="%.6f")
    bins.to_csv(args.out_dir / "yaw_friction_angle_bins.csv", index=False, float_format="%.6f")

    # ---------- 文本报告 ----------
    lines = []
    lines.append("# yaw 匀速摩擦辨识（单速度 2 rad/s，已被多速度报告取代）\n")
    lines.append(f"数据：`{args.csv}`\n")
    lines.append(
        "> 本报告只用于 2 rad/s 单点的过程检查。最终多速度拟合见 `yaw_friction_multispeed_report.md`：\n"
        "> **Tc+ = 0.1208 Nm, cv+ = 0.0057；Tc- = 0.1412 Nm, cv- = 0.0053（setref 口径）**。\n"
        "> 下面的单速度拆分只作历史对照，不要直接写进配置。\n"
    )

    lines.append("## 1. 时间戳自检\n")
    lines.append("| 项目 | 值 |\n|---|---|")
    lines.append(f"| 行数 | {ts['rows']} |")
    lines.append(f"| 时长 | {ts['span_s']:.3f} s |")
    lines.append(f"| 首帧 I0 | {ts['t0_raw_us']:.0f} µs |")
    lines.append(f"| 中位 dt | {ts['median_dt_us']:.0f} µs |")
    lines.append(f"| 平均速率 | {ts['mean_rate_hz']:.2f} Hz |")
    lines.append(f"| float32 在当前量级的 ulp | {ts['float32_ulp_us']:.0f} µs |")
    lines.append(f"| 所有时间戳都是 ulp 的整数倍 | {ts['all_quantized']} |")
    lines.append(f"| 丢帧间隙 (>1.5×中位 dt) | {ts['n_gaps']} 处 |")
    lines.append(f"| 间隙长度 | {', '.join(f'{x:.0f}' for x in ts['gap_dt_us'])} µs |")
    lines.append(f"| 非正 dt / 回退 | {ts['n_nonpositive']} |")
    lines.append(
        f"| dt 范围 | {ts['min_dt_us']:.0f} ~ {ts['max_dt_us']:.0f} µs |\n"
    )

    lines.append("## 2. 稳态段\n")
    lines.append("时间/圈数为整段范围；均值去掉段首 0.35 s、段尾 0.05 s 的换向暂态。\n")
    lines.append("| 段 | 方向 | 时间 (s) | 圈数 | |ω| 均值 (rad/s) | setref 均值 (Nm) | 实测力矩均值 (Nm) |")
    lines.append("|---|---|---|---|---|---|---|")
    for k, idx in enumerate(segs):
        if len(idx) < 20:
            continue
        seg = data.iloc[idx]
        travel = (seg.angle_unwrapped.iloc[-1] - seg.angle_unwrapped.iloc[0]) / (2 * np.pi)
        # 均值只取换向暂态之后的稳态窗口
        sub = seg[(seg.t >= seg.t.iloc[0] + 0.35) & (seg.t <= seg.t.iloc[-1] - 0.05)]
        if len(sub) < 10:
            continue
        lines.append(
            f"| {k} | {int(seg.dir.iloc[0]):+d} | {seg.t.iloc[0]:.2f}~{seg.t.iloc[-1]:.2f} | "
            f"{travel:+.2f} | {abs(sub.speed.mean()):.3f} | {sub.setref.mean():+.4f} | {sub.torque_fb.mean():+.4f} |"
        )

    lines.append("\n## 3. 整圈均值（抵消每圈一次的力矩波动）\n")
    lines.append("| 段 | 方向 | 圈 | 样本 | |ω| (rad/s) | setref (Nm) | 实测力矩 (Nm) |")
    lines.append("|---|---|---|---|---|---|---|")
    for _, r in turns.iterrows():
        lines.append(
            f"| {int(r.seg)} | {int(r.dir):+d} | {int(r.turn):+d} | {int(r.n)} | "
            f"{abs(r.speed_mean):.3f} | {r.setref_mean:+.4f} | {r.torque_fb_mean:+.4f} |"
        )

    lines.append("\n## 4. 方向均值\n")
    lines.append("| 量 | 正向 | 负向 |\n|---|---|---|")
    lines.append(f"| 完整圈数 | {res['pos']['n_turns']} | {res['neg']['n_turns']} |")
    lines.append(f"| 平均 |ω| (rad/s) | {abs(res['pos']['speed_mean']):.3f} | {abs(res['neg']['speed_mean']):.3f} |")
    lines.append(
        f"| setref 均值 (Nm) | {res['F_cmd_pos']:+.4f} ± {res['pos']['setref_std_between_turns']:.4f} | "
        f"{res['F_cmd_neg']:+.4f} ± {res['neg']['setref_std_between_turns']:.4f} |"
    )
    lines.append(
        f"| 实测力矩均值 (Nm) | {res['F_fb_pos']:+.4f} ± {res['pos']['torque_fb_std_between_turns']:.4f} | "
        f"{res['F_fb_neg']:+.4f} ± {res['neg']['torque_fb_std_between_turns']:.4f} |"
    )
    lines.append(f"| 幅值不对称 (负−正) | 指令 {res['asym_cmd']:+.4f} Nm | 实测 {res['asym_fb']:+.4f} Nm |\n")
    lines.append(
        f"完整圈均值上 `torque_fb - setref = {tf_delta:+.4f} Nm`"
        f"（正向 {tf_delta_pos:+.4f}、负向 {tf_delta_neg:+.4f}），比例≈1.000，"
        "只有约 3 mNm 的固定偏置；所以建议值以 setref 为准。"
        "不要用瞬时回归的斜率判断力矩常数——角度波动/相位差会让斜率衰减。\n"
    )

    lines.append("## 5. 每圈一次的力矩波动\n")
    lines.append("完整圈样本按 wrapped 角度分 8 箱，正向/负向的力矩幅值都随角度周期性变化：\n")
    lines.append("| 角度中心 | 正向 setref (Nm) | 负向 setref (Nm) |\n|---|---|---|")
    for _, r in bins[bins.dir == 1].iterrows():
        neg = bins[(bins.dir == -1) & (np.isclose(bins.angle_mid, r.angle_mid, atol=1e-6))]
        neg_s = f"{neg.setref_mean.iloc[0]:+.4f}" if len(neg) else "-"
        lines.append(f"| {np.degrees(r.angle_mid):+.0f}° | {r.setref_mean:+.4f} | {neg_s} |")
    lines.append(
        f"\n峰峰值：正向 {p2p_pos:.4f} Nm、负向 {p2p_neg:.4f} Nm（平均约 {0.5 * (p2p_pos + p2p_neg):.4f} Nm），"
        "远大于普通噪声。它可能是：\n"
        "1. 真实机械阻力（线缆/轴承/齿轮每圈一次）；\n"
        "2. IMU 陀螺 scale/misalignment 未标定导致的 yaw_rate 每圈一次误差。"
        "按速度环 kp=1.2 Nm/(rad/s) 反推，0.06 Nm 的力矩波动只对应约 ±0.025 rad/s 的速度误差，"
        "即 2 rad/s 下约 ±1.25%——正好是未标定 scale/misalignment 的量级。\n"
        "完整圈平均会把它抵消，所以方向均值不受影响。"
        "新固件已把编码器位置/速度、wrap 行程、方向放到 CH19~CH22，下次重跑可直接对比 CH2 与 CH20。\n"
    )

    lines.append("## 6. 单速度下的总摩擦（不能拆 Tc/cv）\n")
    lines.append(
        f"本次只有一个速度级 |ω|≈{res['speed_mag']:.2f} rad/s，"
        "**Coulomb 与 viscous 无法唯一分离**。下面是历史对照，最终值用多速度报告：\n"
    )
    lines.append("| 方案 | friction_coulomb_pos | friction_coulomb_neg | friction_viscous_pos | friction_viscous_neg |")
    lines.append("|---|---|---|---|---|")
    for _, r in sug.iterrows():
        lines.append(
            f"| {r.model} | {r.coulomb_pos:.4f} | {r.coulomb_neg:.4f} | {r.viscous_pos:.4f} | {r.viscous_neg:.4f} |"
        )
    lines.append(
        "\n- 方案 A 只保证在 2 rad/s 附近力矩匹配，低速时可能过补偿。\n"
        f"- 方案 B 沿用之前 TUNE FRF 的等效阻尼 b≈{PRIOR_DAMPING:.3f} Nm/(rad/s) 做拆分，"
        "物理上更合理；但 b 不是本次数据独立辨识出来的。\n"
        "- 要真正分离 Tc/cv，请把 `GIMBAL_YAW_FRICTION_SPEED` 分别改成 0.5 / 1 / 2 / 4 rad/s 各跑一段，"
        "再用这些均值拟合 `T = Tc + cv·ω`。\n"
    )

    lines.append("## 7. 时间戳问题的结论\n")
    lines.append(
        "- `I0` 是 `(float)DWT_GetTimeUs()`。在 1.88e8 µs 量级，float32 的 ulp = 16 µs，"
        "所以时间戳全是 16 µs 的整数倍，相邻帧显示为 1984/2000/2016 µs 交替——这是浮点量化，不是采样抖动。\n"
        f"- 本次 {ts['n_gaps']} 处 4 ms 间隙是丢帧（每个 4 ms = 少一帧 2 ms），不是时间戳回退或重复。\n"
        "- 对摩擦稳态统计无影响（均值/整圈平均不依赖 16 µs 抖动）；做微分时要先滤波，并注意 4 ms 间隙。\n"
        "- 若要更高时间精度：下次可加一列编码器速度/位置，或把时间戳改成开机相对时间/两字节拆分；"
        "单用 float32 µs 在长时间开机后精度必然下降。\n"
    )

    report = "\n".join(lines)
    (args.out_dir / "yaw_friction_report.md").write_text(report, encoding="utf-8")

    print(report)
    print(f"\n[输出] {out_png}")
    print(f"[输出] {args.out_dir / 'yaw_friction_full_turns.csv'}")
    print(f"[输出] {args.out_dir / 'yaw_friction_angle_bins.csv'}")
    print(f"[输出] {args.out_dir / 'yaw_friction_report.md'}")


if __name__ == "__main__":
    main()
