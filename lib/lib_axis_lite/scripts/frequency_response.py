"""Axis Lite 基波频响。位置跟踪和力矩注入返回比使用不同输入，不能互相替换。"""

import csv
from pathlib import Path

import numpy as np

if __package__:
    from .common import axis_profile, marker_segments, steady_sine
else:
    from common import axis_profile, marker_segments, steady_sine

TORQUE_SWEEP, POSITION_SWEEP, BENCHMARK = 5, 9, 10


def _fit(phase, values):
    """按控制拍拟合直流、基波与二三次谐波。返回复基波和二三次谐波相对幅值。"""
    a = phase[:, None] * np.arange(1, 4)
    matrix = np.column_stack((np.ones(len(phase)), np.cos(a), np.sin(a)))
    c = np.linalg.lstsq(matrix, values, rcond=None)[0]
    z = c[1:4] - 1j * c[4:7]
    return z[0], np.linalg.norm(z[1:], axis=0) / np.maximum(abs(z[0]), 1e-12)


def response(record, ids, freq, injection=False):
    """同拍闭环跟踪 H=CH1/CH4。固定参考、独立力矩注入时 L=−返回力矩/求和点输出。"""
    window = steady_sine(record, ids, freq)
    if window is None:
        return None
    part, cycles = window
    valid = part[record.fresh[part]]
    t = record.time[valid] - record.time[ids[0]]
    phase = 2 * np.pi * freq * t
    x = record.data[valid]
    if injection:
        # CH8~11 的和是注入前的轴侧控制量，包含随实测位置变化的补偿。
        # CH12 在陷波和减速比换算之前注入，不能直接和电机侧 CH16 相加。
        if np.ptp(x[:, 4]) > 1e-5 or np.max(abs(x[:, 5:8])) > 1e-5 or record.saturated[ids].any():
            return None
        d, returned = x[:, 12], x[:, 8:12].sum(axis=1)
        signals = np.column_stack((d, d + returned, -returned))
    else:
        signals = x[:, [4, 4, 1]]
    z, distortion = _fit(phase, signals)
    excitation, drive, output = z
    if abs(excitation) < 1e-9 or abs(drive) < 1e-8 * abs(excitation) or abs(output) < 1e-10 * abs(drive):
        return None
    # 随机噪声或卡滞会使返回比病态。用前后半段复幅值变化检查可重复性。
    ratio = output / drive
    spread = np.nan
    if cycles >= 2:
        half = cycles // 2
        pieces = [t < (1 + half) / freq, t >= (1 + cycles - half) / freq]
        if min(p.sum() for p in pieces) < 7:
            return None
        a, b = [_fit(phase[p], signals[p])[0] for p in pieces]
        spread = max(abs(a[k] - b[k]) / abs(z[k]) for k in (1, 2))
    if injection and (cycles < 2 or spread > 0.25 or max(distortion) > 0.2):
        return None
    angle = np.angle(ratio, deg=True)
    row = dict(
        freq_hz=float(freq),
        time_s=record.time[ids[0]],
        cycles=cycles,
        amplitude=abs(excitation),
        gain=abs(ratio),
        gain_db=20 * np.log10(abs(ratio)),
        phase_deg=angle,
        lag_ms=-1000 * angle / (360 * freq),
        thd23_pct=100 * distortion[2],
        split_diff_pct=100 * spread,
    )
    return row, part


def _crossings(f, y, target, other, descending=False):
    """仅在相邻实测频点之间按 log(f) 插值，不作频带外推。"""
    hits = []
    for i in range(len(f) - 1):
        a, b = y[i : i + 2] - target
        if (descending and b >= a) or a == b or a * b > 0:
            continue
        w = -a / (b - a)
        freq = f[i] * (f[i + 1] / f[i]) ** w
        if not hits or not np.isclose(freq, hits[-1][0]):
            hits.append((freq, other[i] + w * (other[i + 1] - other[i])))
    return hits


def margins(f, db, phase):
    """返回带内所有 0 dB 和奇数倍 180° 交越及对应有符号裕度。频率须递增。"""
    pm = [(hz, (angle % 360) - 180) for hz, angle in _crossings(f, db, 0, phase)]
    gm = []
    for k in range(int(np.ceil((min(phase) - 180) / 360)), int(np.floor((max(phase) - 180) / 360)) + 1):
        gm.extend((hz, -gain) for hz, gain in _crossings(f, phase, 180 + 360 * k, db))
    return pm, sorted(gm)


def _combine(rows):
    """同频、同振幅的重复测量取复均值，异振幅保留为单独观测。"""
    groups = {}
    for row in rows:
        groups.setdefault(row["freq_hz"], []).append(row)
    out = []
    for freq, group in sorted(groups.items()):
        amp = np.array([r["amplitude"] for r in group])
        if np.ptp(amp) > 0.01 * np.mean(amp):
            return None
        z = np.mean([r["gain"] * np.exp(1j * np.deg2rad(r["phase_deg"])) for r in group])
        if abs(z) < 1e-12:
            return None
        out.append((freq, 20 * np.log10(abs(z)), np.angle(z)))
    f, db, angle = np.array(out).T
    return f, db, np.rad2deg(np.unwrap(angle))


def _bands(curve, rejected):
    """被拒绝且没有有效重复测量的频点将实测频带切开，禁止跨缺口估算交越。"""
    f, db, phase = curve
    gaps = sorted(set(rejected) - set(f))
    cuts = sorted({np.searchsorted(f, hz) for hz in gaps if f[0] < hz < f[-1]})
    for ids in np.split(np.arange(len(f)), cuts):
        yield f[ids], db[ids], phase[ids]


def summarize(rows, loop=False, rejected=()):
    """位置模式报告跟踪带宽，独立力矩注入模式报告返回比裕度。"""
    label = "力矩注入返回比 L" if loop else "位置跟踪 H"
    result = dict(
        series="loop" if loop else "tracking",
        bandwidth_hz=np.nan,
        peak_db=np.nan,
        peak_hz=np.nan,
        gain_cross_hz=np.nan,
        pm_deg=np.nan,
        phase_cross_hz=np.nan,
        gm_db=np.nan,
    )
    curve = _combine(rows) if rows else None
    if curve is None:
        return [label + " 无可用频点或同频多振幅，保留各段结果，无法合并计算。"], result
    f, db, phase = curve
    peak = np.argmax(db)
    result.update(peak_hz=f[peak], peak_db=db[peak])
    lines = [f"{label} 实测 {f[0]:g}～{f[-1]:g} Hz。采样点最大增益 {db[peak]:+.3f} dB @ {f[peak]:g} Hz。"]
    bands = list(_bands(curve, rejected))
    if len(bands) > 1:
        lines.append("频带存在无效频点，仅在各连续有效段内估算交越。")
    if len(f) < 2:
        lines.append("有效频点不足，跳过跨点插值。")
    elif loop:
        pm, gm = [], []
        for band in bands:
            p, g = margins(*band)
            pm.extend(p)
            gm.extend(g)
        if pm:
            result["gain_cross_hz"], result["pm_deg"] = min(pm, key=lambda v: abs(v[1]))
        if gm:
            result["phase_cross_hz"], result["gm_db"] = min(gm, key=lambda v: abs(v[1]))
        for title, units, points in [("相位裕度 PM", "°", pm), ("增益裕度 GM", " dB", gm)]:
            lines.append(
                title
                + " "
                + (
                    "，".join(f"{v:+.2f}{units} @ {hz:.3f} Hz" for hz, v in points)
                    or "未知，频带内未观测到相应交越。"
                )
            )
        lines.append("仅估计注入点的局部线性返回比，频点间按对数频率插值。多交越时表格取绝对值最小的裕度。")
    else:
        freqs, gains, angles = bands[0]
        hits = _crossings(freqs, gains, -3.0, angles, descending=True)
        if hits and db[0] > -3:
            result["bandwidth_hz"] = hits[0][0]
            lines.append(f"相对单位增益的首个 −3 dB 下穿频率约 {hits[0][0]:.3f} Hz。")
        else:
            lines.append("相对单位增益的 −3 dB 带宽未知，未覆盖从通带开始的下穿。")
    if np.ptp([r["amplitude"] for r in rows]) > 0.01 * np.mean([r["amplitude"] for r in rows]):
        lines.append("各档激励幅值不同。非线性可能影响幅相，交越仅供参考。")
    return lines, result


def plot(path, series, loop=False, rejected=None):
    """实测点绘制对数频率图。测量间相位展开，异幅重复点不连线。"""
    from matplotlib.figure import Figure
    from matplotlib.ticker import ScalarFormatter, NullFormatter

    fig = Figure(figsize=(9.4, 6.3), layout="constrained")
    top, bottom = fig.subplots(2, 1, sharex=True)
    fig.suptitle(
        "Loop return ratio  /  torque injection" if loop else "Position tracking  /  measured Bode response",
        fontsize=16,
        color="#183951",
    )
    for ax, label, threshold in [
        (top, "Magnitude (dB)", 0 if loop else -3),
        (bottom, "Phase (deg)", -180 if loop else 0),
    ]:
        ax.set_xscale("log")
        ax.grid(True, which="both", alpha=0.23)
        ax.set_ylabel(label)
        ax.axhline(
            threshold, c="#ad563b", ls="--", lw=1, label=f"{threshold} " + ("dB" if ax is top else "deg")
        )
        ax.spines[["top", "right"]].set_visible(False)
    if not loop:
        top.axhline(0, c="#64748b", lw=1)
    ticks = set()
    for name, rows in series.items():
        curve = _combine(rows)
        if curve is None:
            f, db, phase = np.array([[r["freq_hz"], r["gain_db"], r["phase_deg"]] for r in rows]).T
        else:
            f, db, phase = curve
        ticks.update(f)
        if curve is not None and rejected and rejected.get(name):
            bands = list(_bands(curve, rejected[name]))
            f, db, phase = [np.concatenate([np.r_[b[k], np.nan] for b in bands]) for k in range(3)]
        for ax, y in [(top, db), (bottom, phase)]:
            ax.plot(
                f,
                y,
                "o-" if curve is not None else "o",
                lw=2,
                ms=5,
                label=name,
                color="#087e83" if name == "test" else "#b56428",
            )
    if len(ticks) <= 12:
        bottom.set_xticks(sorted(ticks))
        bottom.xaxis.set_major_formatter(ScalarFormatter())
        bottom.xaxis.set_minor_formatter(NullFormatter())
    bottom.set_xlabel("Frequency (Hz)")
    top.legend(frameon=False, loc="best")
    if loop:
        bottom.legend(frameon=False, loc="best")
    fig.savefig(path, dpi=165)


def _sweep(record, mode):
    """逐点扫频直接读取 CH14，组合轨迹只读取 100 + 频率标记。"""
    rows, rejected = [], []
    for parts in marker_segments(record):
        for ids in parts:
            freq = record.data[ids[0], 14] - (100 if mode == BENCHMARK else 0)
            if freq <= 0:
                continue
            sample = response(record, ids, freq, injection=mode == TORQUE_SWEEP)
            if sample is None:
                rejected.append(freq)
            else:
                rows.append(sample[0])
    return rows, rejected


def _write_csv(path, rows):
    """导出各频点或交越汇总。"""
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def run(recording, output=None):
    """每次分析一份位置或力矩扫频，分别计算跟踪带宽或注入点返回比裕度。"""
    axis, mode, status = axis_profile(recording)
    if mode not in (BENCHMARK, POSITION_SWEEP, TORQUE_SWEEP):
        raise ValueError("23 需要逐点位置、力矩扫频或含正弦段的 BENCHMARK。")
    loop = mode == TORQUE_SWEEP
    if loop and (status >> 8 & 7) == 3:
        raise ValueError("开环力矩响应不能用于估计反馈环路裕度。")
    rows, rejected = _sweep(recording, mode)
    lines = [
        f"Axis Lite 频率响应   轴号 {axis}，激励 {mode}",
        recording.summary(),
        f"有效 {len(rows)} 段，拒绝 {len(rejected)} 段。",
    ]
    if rejected:
        lines.append(
            "拒绝频率 Hz " + ", ".join(f"{f:g}" for f in rejected) + "。检查周期数、限幅、失真与重复性。"
        )
    folder = (
        Path(output).expanduser()
        if output
        else recording.path.with_name(recording.path.stem + "_frequency_response")
    )
    folder.mkdir(parents=True, exist_ok=True)
    details, result = summarize(rows, loop, rejected)
    if rows:
        lines.append("频率 Hz    振幅    增益    dB    相位 °    二三次谐波合成比 %")
        for r in rows:
            lines.append(
                f"{r['freq_hz']:8.3f}  {r['amplitude']:7.4f}  {r['gain']:7.4f}  {r['gain_db']:+7.3f}  {r['phase_deg']:+8.3f}  {r['thd23_pct']:6.2f}"
            )
        _write_csv(folder / ("loop.csv" if loop else "tracking.csv"), rows)
        try:
            plot(folder / ("loop_bode.png" if loop else "bode.png"), {"test": rows}, loop, {"test": rejected})
        except ImportError:
            lines.append("未安装 matplotlib，仅输出数据表。")
    lines.extend(details)
    _write_csv(folder / "frequency_summary.csv", [result])
    report = chr(10).join(lines)
    (folder / "report.txt").write_text(report + chr(10), encoding="utf-8")
    print(report)
    print(f"报告目录 {folder.resolve()}")


if __name__ == "__main__":
    import sys

    if __package__:
        from .main import main
    else:
        from main import main
    sys.exit(main(["23", *sys.argv[1:]]))
