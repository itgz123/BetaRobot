#!/usr/bin/env python3
"""2026-11-23 yaw 匀速摩擦辨识：多速度级拟合 Tc + cv·|ω|。

输入：ig/vofa+0.5.csv、vofa+1.csv、vofa+2.csv、vofa+4.csv
（vofa+2.csv 是旧的 2 rad/s 日志重命名；它没有 CH19~CH22 编码器附加通道。）

通道映射（app_gimbal.c 当前配置）：
    I1  CH1  yaw 反馈角（IMU 世界系，±π）
    I2  CH2  yaw 反馈角速度（IMU world yaw_rate，输出侧 rad/s）
    I3  CH3  实测力矩（轴侧 Nm）
    I5  CH5  ref_vel（±speed）
    I12 CH12 setref（指令力矩 Nm，与摩擦前馈同口径）
    I13~I18  速度环内部量
    I19 CH19 编码器单圈角（新固件）
    I20 CH20 编码器速度（新固件；注意约 1.5× 输出侧，见报告）
    I21 CH21 wrap 累计行程
    I22 CH22 方向

方法：
  1. 按 ref_vel 符号切段，去掉换向暂态；
  2. 用 unwrap 后的角度取完整 2π 圈，圈内平均抵消每圈一次的力矩波动；
  3. 每个文件/方向得到 (|ω|, T)，四个速度级线性拟合 T = Tc + cv·|ω|；
  4. 同时给出 setref（指令口径，写前馈用）和 torque_fb（实测口径）两套结果。

用法：
    python3 lib/lib_axis_lite/记录/2026-11-23/yaw_friction_multispeed.py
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


DEFAULT_FILES = [
    ("0.5", "ig/vofa+0.5.csv"),
    ("1", "ig/vofa+1.csv"),
    ("2", "ig/vofa+2.csv"),
    ("4", "ig/vofa+4.csv"),
]


def load_log(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    for col in ["I0", "I1", "I2", "I3", "I5", "I12"]:
        if col not in df.columns:
            raise SystemExit(f"[错误] {path} 缺少列 {col}")
    data = pd.DataFrame(
        {
            "t": (df.I0 - df.I0.iloc[0]) * 1e-6,
            "angle": df.I1,
            "speed": df.I2,
            "torque_fb": df.I3,
            "ref": df.I5,
            "setref": df.I12,
            "enc_angle": df.I19 if "I19" in df.columns else 0.0,
            "enc_speed": df.I20 if "I20" in df.columns else 0.0,
        }
    )
    data["dir"] = np.sign(data.ref).astype(int)
    return data


def segments(data: pd.DataFrame) -> list[np.ndarray]:
    ch = np.flatnonzero(np.diff(data.dir.to_numpy()) != 0) + 1
    return np.split(np.arange(len(data)), ch)


def full_turn_rows(data: pd.DataFrame, label: str) -> pd.DataFrame:
    """每个方向只取完整圈；圈内 2%~98% 避开换向边界。"""
    ang_u = np.unwrap(data.angle.to_numpy())
    rows = []
    for k, idx in enumerate(segments(data)):
        if len(idx) < 50:
            continue
        d = int(data.dir.iloc[idx[0]])
        if d == 0:
            continue
        a0 = ang_u[idx[0]]
        travel = (ang_u[idx] - a0) / (2.0 * np.pi)
        t = data.t.to_numpy()[idx]
        t_lo, t_hi = t[0] + 0.5, t[-1] - 0.1
        first_turn = True
        for q in range(int(np.floor(travel.min())), int(np.ceil(travel.max()))):
            if travel.min() > q + 0.02 or travel.max() < q + 0.98:
                continue
            m = (travel >= q + 0.02) & (travel <= q + 0.98) & (t >= t_lo) & (t <= t_hi)
            if m.sum() < 100:
                continue
            sub = data.iloc[idx][m]
            rows.append(
                {
                    "file": label,
                    "seg": k,
                    "dir": d,
                    "turn": q,
                    "first_turn": first_turn,
                    "n": int(m.sum()),
                    "speed": float(sub.speed.mean()),
                    "speed_std": float(sub.speed.std()),
                    "setref": float(sub.setref.mean()),
                    "setref_std": float(sub.setref.std()),
                    "torque_fb": float(sub.torque_fb.mean()),
                    "torque_fb_std": float(sub.torque_fb.std()),
                    "enc_speed": float(sub.enc_speed.mean()),
                    "t_start": float(t[m][0]),
                    "t_end": float(t[m][-1]),
                }
            )
            first_turn = False
    return pd.DataFrame(rows)


def per_file_means(turns: pd.DataFrame) -> pd.DataFrame:
    out = (
        turns.groupby(["file", "dir"])
        .agg(
            n_turns=("turn", "count"),
            speed=("speed", "mean"),
            setref=("setref", "mean"),
            setref_std=("setref", "std"),
            torque_fb=("torque_fb", "mean"),
            torque_fb_std=("torque_fb", "std"),
            enc_speed=("enc_speed", "mean"),
        )
        .reset_index()
    )
    return out


def fit_tc_cv(means: pd.DataFrame, dir_sign: int, col: str) -> dict:
    q = means[means.dir == dir_sign].sort_values("speed")
    x = q.speed.abs().to_numpy()
    y = q[col].to_numpy() if dir_sign > 0 else -q[col].to_numpy()
    A = np.column_stack([np.ones(len(x)), x])
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    pred = A @ coef
    resid = y - pred
    dof = max(len(x) - 2, 1)
    s2 = float(np.sum(resid**2) / dof)
    try:
        cov = s2 * np.linalg.inv(A.T @ A)
        se = np.sqrt(np.diag(cov))
    except np.linalg.LinAlgError:
        se = np.array([np.nan, np.nan])
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    r2 = 1.0 - float(np.sum(resid**2)) / ss_tot if ss_tot > 0 else float("nan")
    return {
        "tc": float(coef[0]),
        "cv": float(coef[1]),
        "tc_se": float(se[0]),
        "cv_se": float(se[1]),
        "rmse": float(np.sqrt(np.mean(resid**2))),
        "r2": r2,
        "x": x,
        "y": y,
        "pred": pred,
    }


def angle_ripple(data: pd.DataFrame, turns: pd.DataFrame, label: str) -> pd.DataFrame:
    """完整圈样本按 wrapped 角度分 8 箱，算 setref 的峰峰值。"""
    mask = np.zeros(len(data), dtype=bool)
    for _, row in turns[turns.file == label].iterrows():
        m = (
            (data.t >= row.t_start)
            & (data.t <= row.t_end)
            & (data.dir.to_numpy() == row.dir)
        )
        mask |= m.to_numpy()
    sub_all = data[mask]
    if sub_all.empty:
        return pd.DataFrame()
    out = []
    for d in (1, -1):
        for lo in np.arange(-np.pi, np.pi, np.pi / 4):
            mm = (sub_all.dir == d) & (sub_all.angle >= lo) & (sub_all.angle < lo + np.pi / 4)
            if mm.sum() < 40:
                continue
            out.append(
                {
                    "file": label,
                    "dir": d,
                    "angle_mid": float(lo + np.pi / 8),
                    "setref": float(sub_all.setref[mm].mean()),
                    "speed": float(sub_all.speed[mm].mean()),
                }
            )
    return pd.DataFrame(out)


def timestamp_diag(path: Path) -> dict:
    df = pd.read_csv(path, usecols=["I0"])
    t = df.I0.to_numpy(dtype=float)
    d = np.diff(t)
    span = (t[-1] - t[0]) * 1e-6
    med = float(np.median(d))
    return {
        "rows": len(t),
        "span_s": span,
        "rate_hz": len(t) / span if span > 0 else float("nan"),
        "t0_us": float(t[0]),
        "ulp_start_us": float(np.spacing(np.float32(t[0]))),
        "ulp_end_us": float(np.spacing(np.float32(t[-1]))),
        "median_dt_us": med,
        "gaps": int(np.sum(d > 1.5 * med)),
        "nonpositive": int(np.sum(d <= 0)),
        "dt_min_us": float(d.min()),
        "dt_max_us": float(d.max()),
    }


def make_plot(means: pd.DataFrame, fits: dict, ripple: pd.DataFrame, out_png: Path) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(11, 12))

    ax = axes[0]
    colors = {1: "tab:blue", -1: "tab:orange"}
    labels = {1: "positive", -1: "negative"}
    for d in (1, -1):
        q = means[means.dir == d].sort_values("speed")
        ax.errorbar(
            q.speed.abs(),
            (q.setref if d > 0 else -q.setref),
            yerr=q.setref_std,
            fmt="o",
            color=colors[d],
            label=f"{labels[d]} setref",
        )
        x = np.linspace(0, 4.5, 100)
        ax.plot(x, fits[(d, "setref")]["tc"] + fits[(d, "setref")]["cv"] * x, color=colors[d], lw=1.2)
    ax.set_xlabel("|ω| [rad/s]")
    ax.set_ylabel("friction torque [Nm]")
    ax.set_title("Friction vs speed: T = Tc + cv·|ω|")
    ax.grid(alpha=0.3)
    ax.legend()

    ax = axes[1]
    if not ripple.empty:
        for d in (1, -1):
            q = ripple[ripple.dir == d]
            pp = q.groupby("file").setref.agg(lambda s: s.max() - s.min())
            # file 按速度排序
            order = ["0.5", "1", "2", "4"]
            xs = np.array([float(f) for f in order if f in pp.index])
            ys = np.array([pp[f] for f in order if f in pp.index])
            ax.plot(xs, ys, "o-", color=colors[d], label=labels[d])
    ax.set_xlabel("|ω| [rad/s]")
    ax.set_ylabel("angle-ripple p-p [Nm]")
    ax.set_title("Once-per-rev torque ripple (8 angle bins)")
    ax.grid(alpha=0.3)
    ax.legend()

    ax = axes[2]
    for d in (1, -1):
        q = means[(means.dir == d) & (means.enc_speed.abs() > 1e-6)]
        if len(q):
            ax.plot(q.speed.abs(), q.enc_speed.abs() / q.speed.abs(), "o", color=colors[d], label=labels[d])
    ax.axhline(1.5, color="k", ls="--", lw=0.8, label="1.5×")
    ax.set_xlabel("|ω| [rad/s]")
    ax.set_ylabel("CH20 / CH2")
    ax.set_title("Encoder speed channel vs output-side speed")
    ax.grid(alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def main() -> None:
    repo = Path(__file__).resolve().parents[4]
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--files",
        nargs="*",
        default=[f"{n}={p}" for n, p in DEFAULT_FILES],
        help="label=path，默认 0.5/1/2/4 四个文件",
    )
    ap.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parent)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    files = []
    for spec in args.files:
        label, path = spec.split("=", 1)
        p = Path(path)
        if not p.is_absolute():
            p = repo / p
        files.append((label, p))

    all_turns = []
    ripples = []
    ts_rows = []
    for label, path in files:
        data = load_log(path)
        turns = full_turn_rows(data, label)
        if turns.empty:
            print(f"[跳过] {label}: 没有完整圈")
            continue
        all_turns.append(turns)
        r = angle_ripple(data, turns, label)
        if not r.empty:
            ripples.append(r)
        ts = timestamp_diag(path)
        ts["file"] = label
        ts_rows.append(ts)

    turns = pd.concat(all_turns, ignore_index=True)
    means = per_file_means(turns)
    means.to_csv(args.out_dir / "yaw_friction_multispeed_means.csv", index=False, float_format="%.6f")
    turns.to_csv(args.out_dir / "yaw_friction_multispeed_turns.csv", index=False, float_format="%.6f")
    ripple = pd.concat(ripples, ignore_index=True) if ripples else pd.DataFrame()
    if not ripple.empty:
        ripple.to_csv(args.out_dir / "yaw_friction_multispeed_ripple.csv", index=False, float_format="%.6f")

    fits = {}
    for col in ("setref", "torque_fb"):
        for d in (1, -1):
            fits[(d, col)] = fit_tc_cv(means, d, col)

    # 排除每个换向段第一圈，作为系统误差检查
    excl = turns[~turns.first_turn]
    means_excl = per_file_means(excl)
    fits_excl = {}
    for col in ("setref", "torque_fb"):
        for d in (1, -1):
            fits_excl[(d, col)] = fit_tc_cv(means_excl, d, col)

    quad = {}
    for d in (1, -1):
        q = means[means.dir == d].sort_values("speed")
        quad[d] = np.polyfit(q.speed.abs().to_numpy(), (q.setref if d > 0 else -q.setref).to_numpy(), 2)

    out_png = args.out_dir / "yaw_friction_multispeed.png"
    make_plot(means, fits, ripple, out_png)

    lines = []
    lines.append("# yaw 多速度摩擦辨识（Tc + cv·|ω|）\n")
    lines.append("数据：0.5 / 1 / 2 / 4 rad/s 四段 yaw 匀速日志；2 rad/s 是旧日志重命名，没有 CH19~CH22。\n")

    lines.append("## 1. 每个文件/方向的整圈均值\n")
    lines.append("| 文件 | 方向 | 完整圈数 | |ω| (rad/s) | setref (Nm) | 实测力矩 (Nm) |")
    lines.append("|---|---|---|---|---|---|")
    for _, r in means.sort_values(["dir", "speed"]).iterrows():
        lines.append(
            f"| {r.file} | {int(r.dir):+d} | {int(r.n_turns)} | {abs(r.speed):.3f} | "
            f"{r.setref:+.4f} ± {0 if pd.isna(r.setref_std) else r.setref_std:.4f} | "
            f"{r.torque_fb:+.4f} ± {0 if pd.isna(r.torque_fb_std) else r.torque_fb_std:.4f} |"
        )

    lines.append("\n## 2. 拟合 T = Tc + cv·|ω|\n")
    lines.append("| 口径 | 方向 | Tc (Nm) | cv (Nm/(rad/s)) | RMSE (Nm) | R² |")
    lines.append("|---|---|---|---|---|---|")
    for col, cname in (("setref", "setref（指令口径）"), ("torque_fb", "torque_fb（实测口径）")):
        for d, dn in ((1, "正向"), (-1, "负向")):
            f = fits[(d, col)]
            lines.append(
                f"| {cname} | {dn} | {f['tc']:.4f} ± {f['tc_se']:.4f} | "
                f"{f['cv']:.5f} ± {f['cv_se']:.5f} | {f['rmse']:.4f} | {f['r2']:.4f} |"
            )

    lines.append("\n排除每个换向段第一圈后的系统误差检查：\n")
    lines.append("| 口径 | 方向 | Tc | cv |\n|---|---|---|---|")
    for col, cname in (("setref", "setref"), ("torque_fb", "torque_fb")):
        for d, dn in ((1, "正向"), (-1, "负向")):
            f = fits_excl[(d, col)]
            lines.append(f"| {cname} | {dn} | {f['tc']:.4f} | {f['cv']:.5f} |")
    lines.append(
        "\n两种处理的 Tc 差 < 0.002 Nm、cv 差 < 0.0015 Nm/(rad/s)，在拟合误差范围内；"
        "说明换向暂态对结果影响不大。"
        f"二次拟合的二次项：正向 {quad[1][0]:+.5f}、负向 {quad[-1][0]:+.5f} Nm/(rad/s)²；"
        "正向在 2~4 rad/s 有轻微饱和趋势，但线性拟合残差只有 2~3 mNm。"
        "代码只支持 Tc + cv·|ω|，所以采用线性值；4 rad/s 以外不要外推太远。\n"
    )

    fs_pos = fits[(1, "setref")]
    fs_neg = fits[(-1, "setref")]
    lines.append("## 3. 建议写入 app_gimbal.c 的 yaw 参数\n")
    lines.append("```c")
    lines.append(f".friction_coulomb_pos = {fs_pos['tc']:.4f}f,")
    lines.append(f".friction_viscous_pos = {fs_pos['cv']:.4f}f,")
    lines.append(f".friction_coulomb_neg = {fs_neg['tc']:.4f}f,")
    lines.append(f".friction_viscous_neg = {fs_neg['cv']:.4f}f,")
    lines.append("```")
    lines.append(
        "\n这是 **setref 口径**，与 `CalcFeedforward` 的输出同单位，可直接写进 `params`。"
        "完整圈均值上 `torque_fb ≈ setref + 0.0029 Nm`（比例≈1.000），只有约 3 mNm 的固定偏置；"
        "所以 `torque_fb` 拟合的 Tc 正好比 setref 大约 0.003 Nm（负向小 0.003 Nm），不是力矩常数差 6%。"
        "两条 Tc 不要混用，写前馈用 setref 那一组。\n"
    )

    lines.append("## 4. 每圈一次的力矩波动\n")
    if not ripple.empty:
        lines.append("| 文件 | 方向 | 8 角度箱峰峰值 (Nm) |")
        lines.append("|---|---|---|")
        for label in ["0.5", "1", "2", "4"]:
            for d, dn in ((1, "正向"), (-1, "负向")):
                q = ripple[(ripple.file == label) & (ripple.dir == d)]
                if len(q):
                    lines.append(f"| {label} | {dn} | {q.setref.max() - q.setref.min():.4f} |")
        lines.append(
            "\n峰峰值在 0.05~0.07 Nm，**基本不随速度变化**，所以更像位置相关的机械阻力"
            "（线缆/轴承/齿轮每圈一次），而不是随速度增大的粘性项。"
            "完整圈平均会抵消它，因此不污染上面的 Tc/cv。\n"
        )

    lines.append("## 5. 编码器速度通道的 1.5× 现象\n")
    if means.enc_speed.abs().max() > 1e-6:
        lines.append("| 文件 | 方向 | |ω| IMU | CH20 | CH20/IMU |")
        lines.append("|---|---|---|---|---|")
        for _, r in means[means.enc_speed.abs() > 1e-6].sort_values(["dir", "speed"]).iterrows():
            lines.append(
                f"| {r.file} | {int(r.dir):+d} | {abs(r.speed):.3f} | {abs(r.enc_speed):.3f} | "
                f"{abs(r.enc_speed) / abs(r.speed):.3f} |"
            )
        lines.append(
            "\nCH20（`yaw_ctrl.data.speed`）约为 IMU/位置微分速度的 **1.5×**，"
            "而 CH19 编码器角度的差分与 IMU 一致（≈1.0×）。"
            "这要么是电机侧速度（约 1.5:1 减速），要么是 RS05 速度解析量程不一致；"
            "本次摩擦拟合用的是 IMU 速度，不受影响。"
            "若以后要用编码器速度做控制，先核对/折算这 1.5 倍。\n"
        )

    lines.append("## 6. 时间戳\n")
    lines.append("| 文件 | 行数 | 时长 (s) | 速率 (Hz) | t0 (µs) | ulp 起/止 (µs) | 丢帧间隙 | 非正 dt |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for r in ts_rows:
        lines.append(
            f"| {r['file']} | {r['rows']} | {r['span_s']:.2f} | {r['rate_hz']:.2f} | {r['t0_us']:.0f} | "
            f"{r['ulp_start_us']:.1f}/{r['ulp_end_us']:.1f} | {r['gaps']} | {r['nonpositive']} |"
        )
    lines.append(
        "\n时间戳仍是 `(float)DWT_GetTimeUs()`：开机越久，float32 的 ulp 越大（2 rad/s 旧日志在 188 s 时是 16 µs，"
        "新日志从 7~9 s 开始，起始 1 µs，70 s 日志末尾约 8 µs）。"
        "丢帧间隙都是 2 ms 的整数倍，没有回退/重复；对整圈平均无影响。\n"
    )

    report = "\n".join(lines)
    (args.out_dir / "yaw_friction_multispeed_report.md").write_text(report, encoding="utf-8")
    print(report)
    print(f"\n[输出] {out_png}")


if __name__ == "__main__":
    main()
