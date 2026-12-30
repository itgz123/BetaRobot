"""22 Axis Lite 通用 JERK 和组合基准测试。仅依赖 VOFA 协议与录波参考。"""

import csv
from pathlib import Path

import numpy as np

if __package__:
    from .common import axis_profile, fundamental, marker_segments, steady_sine
else:
    from common import axis_profile, fundamental, marker_segments, steady_sine

JERK, BENCHMARK = 8, 10
BANDS = (0.1, 0.2)  # 仅用于离线统计的角度误差带，单位为度


def _coordinates(record, choice):
    """比较两种候选参考角的增量与 CH5 积分。静止段也能区分基座轻微晃动。"""
    x = record.data
    if choice == "auto":
        dt = np.diff(x[:, 15])
        good = record.active[:-1] & record.active[1:] & (dt > 0) & (dt < 0.02)
        if not good.any():
            raise ValueError("未找到连续有效参考。")
        slope = (x[1:, 5] + x[:-1, 5]) * 0.5 * dt
        errors = [np.median(abs((np.diff(q) - slope)[good])) for q in (x[:, 4], x[:, 17] + x[:, 4] - x[:, 1])]
        choice = "encoder" if errors[1] < errors[0] else "world"
    if choice not in ("world", "encoder"):
        raise ValueError("坐标应为 auto、world 或 encoder。")
    actual = x[:, 17] if choice == "encoder" else x[:, 1]
    ref = actual + (x[:, 4] - x[:, 1]) if choice == "encoder" else x[:, 4]
    return choice, ref, actual


def _moves(x, ids):
    """每个运动段及其后的可选停留。无停留时由速度反向分程。"""
    moving = np.any(x[ids, 5:8] != 0, axis=1)
    signs = np.sign(x[ids, 5])
    for region in np.split(np.arange(len(ids)), np.flatnonzero(np.diff(moving)) + 1):
        if not moving[region[0]]:
            continue
        nz = region[signs[region] != 0]
        if not len(nz):
            continue
        changes = nz[1:][np.diff(signs[nz]) != 0]
        for ix in np.split(region, np.searchsorted(region, changes)):
            end = ix[-1] + 1
            stop = end
            while stop < len(ids) and not moving[stop]:
                stop += 1
            yield ids[ix], ids[end:stop]


def _leg(record, ref, move, hold, level):
    """量取实走端点和参考 V/A/J 峰值。短行程可能到不了配置上限。"""
    x = record.data
    if len(move) < 3 or record.fresh[move].mean() < 0.9 or (len(hold) and record.fresh[hold].mean() < 0.9):
        return None
    direction = np.sign(np.sum(x[move, 5]))
    if direction == 0 or min(x[move, 5] * direction) < -1e-5:
        return None
    start = ref[move[0]]
    end = np.median(ref[hold]) if len(hold) else ref[move[-1]]
    if direction * (end - start) <= 0:
        return None
    return level, int(direction), move, hold, start, end


def _scan(record, ref, parts):
    """从第一档顺序识别往返对，多次往返保留相同档号，裁掉尾部半程。"""
    x = record.data
    legs = []
    for expected, ids in enumerate(parts, 1):
        if x[ids[0], 14] != expected:
            return []
        here = [_leg(record, ref, m, h, expected) for m, h in _moves(x, ids)]
        if not here or any(a is None for a in here):
            return []
        if len(here) % 2:
            if expected != len(parts):
                return []
            here.pop()
        if not here or any(a[1] != (-1 if i % 2 == 0 else 1) for i, a in enumerate(here)):
            return []
        legs.extend(here)
    if not legs:
        return []
    # 所有档共享端点。残段在启动、中断或长缺口处不能冒充完整往返。
    ends = np.array([sorted(z[4:]) for z in legs])
    travel = np.ptp(np.median(ends, axis=0))
    if np.max(np.ptp(ends, axis=0)) > max(1e-4, travel * 0.002):
        return []
    return legs


def _rounds(record, ref, mode):
    """组合测试用台阶起点确认整程结束。普通 JERK 以重复档号和已观测最长档序为准。"""
    x = record.data
    scans = []
    for parts in marker_segments(record):
        starts = [i for i, p in enumerate(parts) if x[p[0], 14] == 1]
        for i, start in enumerate(starts):
            stop = starts[i + 1] if i + 1 < len(starts) else len(parts)
            split = start + 1
            while split < stop and 0 < x[parts[split][0], 14] < 100:
                split += 1
            if mode == BENCHMARK and (split == stop or x[parts[split][0], 14] != -1):
                continue
            legs = _scan(record, ref, parts[start:split])
            if legs:
                scans.append((legs, parts[split:stop]))
    if not scans:
        raise ValueError("未找到完整往返。请检查 CH14 档号、参考端点、使能和缺帧。")
    longest = max((s[-1][0], len(s)) for s, _ in scans)
    return [(s, e) for s, e in scans if (s[-1][0], len(s)) == longest]


def _rms(values):
    return float(np.sqrt(np.mean(np.square(values))))


def _metrics(record, ids):
    """跟踪误差按有效反馈帧统计，命令和限幅率按全部收到的控制帧统计。"""
    all_data = record.data[ids]
    x = all_data[record.fresh[ids]]
    pos = np.degrees(x[:, 4] - x[:, 1])
    vel = x[:, 5] - x[:, 2]
    return dict(
        frames=len(ids),
        fresh=len(x),
        pos_rms_deg=_rms(pos),
        pos_p95_deg=np.percentile(abs(pos), 95),
        pos_peak_deg=max(abs(pos)),
        within_01_pct=100 * np.mean(abs(pos) <= 0.1),
        within_02_pct=100 * np.mean(abs(pos) <= 0.2),
        vel_rms_rad_s=_rms(vel),
        vel_p95_rad_s=np.percentile(abs(vel), 95),
        vel_peak_rad_s=max(abs(vel)),
        feedback_rms_Nm=_rms(all_data[:, 11]),
        feedback_peak_Nm=max(abs(all_data[:, 11])),
        cmd_rms_Nm=_rms(all_data[:, 16]),
        cmd_peak_Nm=max(abs(all_data[:, 16])),
        saturation_pct=100 * np.mean(abs(all_data[:, 13] - all_data[:, 16]) > 1e-6),
        ff_residual_rms_Nm=_rms(x[:, 3] - x[:, 8:11].sum(axis=1)),
    )


def _measure_leg(record, actual, leg):
    """用实测目标和停留窗口统计越程、停稳、末段偏差；没有停留时不推断停稳时间。"""
    level, direction, move, hold, start, end = leg
    ids = np.r_[move, hold]
    x = record.data
    dt = record.quality["period_us"] * 1e-6
    t0 = record.time[hold[0]] if len(hold) else record.time[move[-1]] + dt
    hold_s = record.time[ids[-1]] + dt - t0
    v, a, j = np.max(abs(x[move, 5:8]), axis=0)
    over = direction * (actual[ids[record.fresh[ids]]] - end)
    row = dict(
        direction="up" if direction > 0 else "down",
        start_rad=start,
        target_rad=end,
        time_s=record.time[move[0]],
        move_ms=1000 * (t0 - record.time[move[0]]),
        hold_s=hold_s,
        ref_v_peak=v,
        ref_a_peak=a,
        ref_j_peak=j,
        **_metrics(record, ids),
        overshoot_deg=np.degrees(max(0, over.max())),
        tail_bias_deg=np.nan,
        tail_jitter_deg=np.nan,
    )
    valid = hold[record.fresh[hold]]
    t = record.time[valid] - t0
    err = np.degrees(actual[valid] - end)
    late = err[t >= hold_s - 0.2 - 1e-6]
    if len(late):
        row.update(tail_bias_deg=late.mean(), tail_jitter_deg=late.std())
    for band in BANDS:
        outside = np.flatnonzero(abs(err) > band)
        first = outside[-1] + 1 if len(outside) else 0
        ok = first < len(t) and t[-1] - t[first] >= 0.1
        row[f"settle_{round(10*band):02d}_ms"] = 1000 * t[first] if ok else np.nan
    return row


def _measure(record, actual, groups):
    """整程按轮、档、方向与运动阶段汇总，全部按帧加权。"""
    legs = []
    all_ids = []
    by_round = []
    for number, (group, _) in enumerate(groups, 1):
        indices = np.concatenate([a for leg in group for a in leg[2:4]])
        all_ids.append(indices)
        by_round.append(dict(round=number, **_metrics(record, indices)))
        for leg in group:
            legs.append(dict(round=number, level=leg[0], **_measure_leg(record, actual, leg)))
    ids = np.concatenate(all_ids)
    x = record.data[ids]
    v = x[:, 5]
    moving = np.any(x[:, 5:8] != 0, axis=1)
    plateau = moving & (abs(x[:, 6]) < 1e-5) & (x[:, 7] == 0)
    sections = {
        "all": np.ones(len(x), bool),
        "motion": moving,
        "up": v > 0,
        "down": v < 0,
        "cruise": plateau,
        "accel_decel": moving & ~plateau,
        "hold": ~moving,
    }
    for k in np.unique(x[:, 14]).astype(int):
        sections[f"level_{k}"] = x[:, 14] == k
    metrics = {
        key: _metrics(record, ids[mask]) for key, mask in sections.items() if record.fresh[ids[mask]].any()
    }
    return metrics, legs, by_round, ids


def _settling(rows, label):
    """成功比例保留未停稳项，时间分位数只取成功项。"""
    lines = []
    for band in BANDS:
        times = np.array([r[f"settle_{round(10*band):02d}_ms"] for r in rows])
        valid = times[np.isfinite(times)]
        p95 = f"，成功时 P95 {np.percentile(valid,95):.1f} ms" if len(valid) else ""
        lines.append(f"{label} ±{band}° 停稳 {len(valid)}/{len(times)}{p95}。")
    return lines


def _sine(record, ids, freq):
    """跟踪频响和时域误差使用同一稳态窗口。"""
    window = steady_sine(record, ids, freq)
    if window is None:
        return None
    part, _ = window
    valid = part[record.fresh[part]]
    phase = 2 * np.pi * freq * (record.time[valid] - record.time[ids[0]])
    ref, feedback = fundamental(phase, record.data[valid][:, [4, 1]])
    if abs(ref) < 1e-9:
        return None
    gain = feedback / ref
    angle = np.angle(gain, deg=True) if abs(gain) > 1e-6 else np.nan
    return dict(
        freq_hz=freq,
        time_s=record.time[ids[0]],
        amplitude=abs(ref),
        gain=abs(gain),
        phase_deg=angle,
        lag_ms=-1000 * angle / (360 * freq),
        **_metrics(record, part),
    )


def _extras(record, ref, actual, groups, role, tables):
    """独立处理台阶和正弦，按实录段数报告，不从尾部残段推断计划频点数。"""
    x = record.data
    lines = []
    for number, (legs, parts) in enumerate(groups, 1):
        steps = []
        sines = []
        step_count = sine_count = 0
        for ids in parts:
            marker = x[ids[0], 14]
            if marker < 0:
                step_count += 1
                moves = list(_moves(x, ids))
                if len(moves) != 1 or not len(moves[0][1]):
                    continue
                leg = _leg(record, ref, *moves[0], int(-marker))
                if leg:
                    steps.append(
                        dict(source=role, round=number, step=leg[0], **_measure_leg(record, actual, leg))
                    )
            elif marker > 100:
                sine_count += 1
                row = _sine(record, ids, marker - 100)
                if row is not None:
                    sines.append(dict(source=role, round=number, **row))
        lines.append(
            f"第 {number} 轮有效/观测段数，台阶 {len(steps)}/{step_count}，正弦 {len(sines)}/{sine_count}。"
        )
        n = len(steps)
        if n:
            if n % 2 or any(
                s["step"] != i + 1 or s["direction"] != ("down" if i < n // 2 else "up")
                for i, s in enumerate(steps)
            ):
                lines.append("台阶序号或双向顺序不完整，保留单步统计。")
            lines.extend(_settling(steps, "台阶"))
        if sines:
            lines.append("正弦频率 (Hz)    增益    相位 (°)    等效滞后 (ms)    位置误差 P95 (°)")
            for row in sines:
                lines.append(
                    f'{row["freq_hz"]:7.2f}       {row["gain"]:7.4f}   {row["phase_deg"]:+8.3f}    {row["lag_ms"]:9.3f}        {row["pos_p95_deg"]:.4f}'
                )
        tables["steps"].extend(steps)
        tables["sine"].extend(sines)
    return lines


def _write_csv(path, rows):
    """首列保留来源，方便在不同配置间按行程核查。"""
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _summary(record, actual, groups, total):
    """整程跟踪情况和端点统计。"""
    metrics, legs, cycles, ids = _measure(record, actual, groups)
    x = record.data[ids]
    levels = groups[0][0][-1][0]
    targets = [leg["target_rad"] for leg in legs]
    lines = [
        f"{levels} 档扫描共 {total} 轮，取前 {len(groups)} 轮、{len(legs)//2} 次往返。参考端点 {min(targets):.5f}～{max(targets):.5f} rad。",
        f'比较区间 {len(x)} 帧，其中反馈新鲜 {metrics["all"]["fresh"]} 帧。CH9 峰值 {max(abs(x[:,9])):.5f} N·m。',
        "分组                  位置 RMS / P95 / 峰值 (°)     速度误差 RMS (rad/s)    CH11 RMS (N·m)",
    ]
    for key, y in metrics.items():
        lines.append(
            f'{key:18}  {y["pos_rms_deg"]:.4f} / {y["pos_p95_deg"]:.4f} / {y["pos_peak_deg"]:.4f}        {y["vel_rms_rad_s"]:.4f}                {y["feedback_rms_Nm"]:.4f}'
        )
    y = metrics["all"]
    lines.extend(
        [
            f'位置误差在 ±0.1° / ±0.2° 内的帧占比 {y["within_01_pct"]:.2f}% / {y["within_02_pct"]:.2f}%。',
            f'最终力矩 RMS / 峰值 {y["cmd_rms_Nm"]:.4f} / {y["cmd_peak_Nm"]:.4f} N·m，最终限幅 {y["saturation_pct"]:.4f}%，前馈残差 RMS {y["ff_residual_rms_Nm"]:.4f} N·m。',
            "各轮位置 RMS (°)  " + " / ".join(f'{cy["pos_rms_deg"]:.4f}' for cy in cycles),
        ]
    )
    for direction, desc in [("up", "上端"), ("down", "下端")]:
        legs_at_end = [leg for leg in legs if leg["direction"] == direction]
        peak = max(s["overshoot_deg"] for s in legs_at_end)
        tails = [s for s in legs_at_end if np.isfinite(s["tail_bias_deg"])]
        lines.append(f"{desc}最大越程 {peak:.4f}°。")
        if tails:
            jitter = np.median([s["tail_jitter_deg"] for s in tails])
            bias = np.median([s["tail_bias_deg"] for s in tails])
            lines.append(f"末段偏差中位数 {bias:+.4f}°，抖动标准差中位数 {jitter:.4f}°。")
            lines.extend(_settling(tails, desc))
    return lines, metrics, legs, cycles


def _check_match(test, baseline, dt):
    """对照前核对实际轨迹，避免不同端点、停留或速度档混算。"""
    if len(test) != len(baseline):
        raise ValueError("基线与本次轨迹段数不同。")
    for a, b in zip(test, baseline):
        if any(a[k] != b[k] for k in ("level", "step", "direction") if k in a):
            raise ValueError("基线与本次档序不一致。")
        for key, tol in [
            ("target_rad", 0.0005),
            ("start_rad", 0.0005),
            ("ref_v_peak", 0.001),
            ("ref_a_peak", 4 * dt * a.get("ref_j_peak", 0)),
            ("ref_j_peak", 0.01),
            ("hold_s", 4 * dt),
            ("move_ms", 4000 * dt),
            ("freq_hz", 1e-5),
            ("amplitude", 1e-5),
        ]:
            if key in a and not np.isclose(a[key], b[key], rtol=0.001, atol=tol):
                raise ValueError(f"基线与本次轨迹不一致，检查 {key}。")


def _plot(path, results):
    """按速度档比较跟踪、速度波动及反馈力矩，单文件也能出图。"""
    try:
        from matplotlib.figure import Figure
    except ImportError:
        return
    fig = Figure(figsize=(10, 6.5), layout="constrained")
    axes = fig.subplots(2, 2)
    for ax, (key, title) in zip(
        axes.flat,
        [
            ("pos_rms_deg", "Position RMSE (deg)"),
            ("pos_p95_deg", "Absolute position error P95 (deg)"),
            ("vel_rms_rad_s", "Velocity RMSE (rad/s)"),
            ("feedback_rms_Nm", "Feedback torque RMS (Nm)"),
        ],
    ):
        for name, metrics in results.items():
            levels = [int(k[6:]) for k in metrics if k.startswith("level_")]
            ax.plot(
                levels,
                [metrics[f"level_{k}"][key] for k in levels],
                marker="o",
                label=name,
                color="#027872" if name == "test" else "#af5c25",
            )
        ax.set(title=title, xlabel="Motion level", xticks=levels)
        ax.set_ylim(bottom=0)
        ax.grid(alpha=0.2)
        ax.legend()
    fig.savefig(path, dpi=150)


def run(recording, output=None, baseline=None, coordinate="auto"):
    """比较同轴同轨迹的整程、台阶和逐档正弦跟踪表现。"""
    axis, mode, _ = axis_profile(recording)
    if mode not in (JERK, BENCHMARK):
        raise ValueError("22 仅接受 JERK 或 BENCHMARK，请用 23 分析独立扫频。")
    tests = {"test": recording}
    if baseline is not None:
        if axis_profile(baseline)[:2] != (axis, mode):
            raise ValueError("请提供同轴、同激励的基线录波。")
        tests["baseline"] = baseline
    tables = {k: [] for k in ("metrics", "legs", "rounds", "steps", "sine")}
    lines = [
        f"Axis Lite 基准测试   轴号 {axis}，激励 {mode}",
        "按控制拍统计，正相位表示反馈超前。台阶和正弦单独计分。up 为正向，down 为负向。",
        "从参考停止起，误差持续在带内直到停留结束至少 100 ms 计为停稳。末段取最后 200 ms 或全部较短的停留。",
        "请另行核对负载、姿态、控制增益与模型参数。CH23 无法记录这些条件。",
    ]
    results = {}
    coords = {k: _coordinates(r, coordinate) for k, r in tests.items()}
    if len({v[0] for v in coords.values()}) != 1:
        raise ValueError("两份录波参考坐标不一致。")
    groups = {k: _rounds(r, coords[k][1], mode) for k, r in tests.items()}
    count = min(map(len, groups.values()))
    for role, r in tests.items():
        name, ref, actual = coords[role]
        selected = groups[role][:count]
        info, metrics, legs, cycles = _summary(r, actual, selected, len(groups[role]))
        results[role] = metrics
        status = axis_profile(r)[2]
        lines.extend(
            [
                "",
                role,
                r.summary(),
                f"参考坐标 {name}，闭环编号 {status>>8 & 7}，前馈掩码 {status&15}，陷波位 {status>>22&1}。",
                *info,
            ]
        )
        tables["metrics"].extend(dict(source=role, section=k, **v) for k, v in metrics.items())
        tables["legs"].extend(dict(source=role, **leg) for leg in legs)
        tables["rounds"].extend(dict(source=role, **c) for c in cycles)
        if mode == BENCHMARK:
            lines.extend(_extras(r, ref, actual, selected, role, tables))
    if baseline is not None:
        dt = max(r.quality["period_us"] for r in tests.values()) * 1e-6
        for key in ("legs", "steps", "sine"):
            _check_match(*[[r for r in tables[key] if r["source"] == role] for role in tests], dt)
        lines += ["", "整程扫描相对基线的降幅（负值表示增大）"]
        for key in (
            "pos_rms_deg",
            "pos_p95_deg",
            "pos_peak_deg",
            "vel_rms_rad_s",
            "feedback_rms_Nm",
            "cmd_peak_Nm",
            "ff_residual_rms_Nm",
        ):
            old = results["baseline"]["all"][key]
            new = results["test"]["all"][key]
            if old > 0:
                lines.append(f"{key}    {old:.5f} → {new:.5f}    {1-new/old:+.1%}")
    suffix = "_benchmark_compare" if baseline is not None else "_benchmark"
    folder = Path(output).expanduser() if output else recording.path.with_name(recording.path.stem + suffix)
    folder.mkdir(parents=True, exist_ok=True)
    for name, rows in tables.items():
        if rows:
            _write_csv(folder / (name + ".csv"), rows)
    _plot(folder / "benchmark.png", results)
    report = "\n".join(lines)
    (folder / "report.txt").write_text(report + "\n", encoding="utf-8")
    print(report)
    print(f"报告目录 {folder.resolve()}")


if __name__ == "__main__":
    import sys

    if __package__:
        from .main import main
    else:
        from main import main
    sys.exit(main(["22", *sys.argv[1:]]))
