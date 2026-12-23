"""08 正弦激励下的轴侧等效惯量。要求基座和其他关节静止，当前 App 两轴直驱。"""

import csv
from pathlib import Path

import numpy as np


if __package__:
    from .common import fundamental as _fundamental
else:
    from common import fundamental as _fundamental


def _cv_table(path):
    """按 06/07 的角度格汇总双向力矩；只用作敏感性对照，不把匀速摩擦当作换向真值。"""
    if __package__:
        from .gravity_friction import BIN_RAD
    else:
        from gravity_friction import BIN_RAD
    names = ('angle_rad', 'up_nm', 'down_nm')
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = csv.DictReader(stream)
        if not set(names).issubset(rows.fieldnames or ()):
            raise ValueError('需要 06/07 生成的 pairs.csv，含 angle_rad、up_nm 和 down_nm。')
        values = np.asarray([[row[name] for name in names] for row in rows], dtype=float)
    if len(values) < 2:
        raise ValueError('CV 配对表数据不足。')
    if not np.isfinite(values).all():
        raise ValueError('CV 配对表包含非有限值。')
    bins = np.floor(values[:, 0] / BIN_RAD)
    return np.array([values[bins == cell].mean(axis=0) for cell in np.unique(bins)])


def _cycle(recording, indices, frequency, yaw, table):
    """用同一时间原点提取各信号基波，将净力矩投影到实测加速度同相方向。"""
    data = recording.data[indices]
    omega = 2 * np.pi * frequency
    origin = recording.time[indices[0]]
    motor_phase = omega * (recording.motor_time[indices] - origin)
    command_phase = omega * (recording.time[indices] - origin)
    angle_phase = omega * (recording.imu_time[indices] - origin) if yaw else motor_phase
    angle = np.unwrap(data[:, 1])
    position, gravity = _fundamental(angle_phase, np.column_stack((angle, data[:, 8])))
    torque, speed = _fundamental(motor_phase, data[:, [3, 18]])
    command, reference = _fundamental(command_phase, data[:, [16, 4]])
    acceleration = -omega**2 * position
    speed_acceleration = 1j * omega * speed
    if min(abs(acceleration), abs(speed_acceleration), abs(command), abs(reference), abs(torque)) < 1e-8:
        return None
    oscillation = np.real(position * np.exp(1j * angle_phase))
    distortion = np.std(angle - oscillation) / np.std(oscillation)
    if distortion > 0.4:
        return None
    net = torque - gravity
    result = dict(time_s=origin, frequency_hz=frequency, amplitude_rad=abs(position), ref_amplitude_rad=abs(reference),
                  acceleration_rad_s2=abs(acceleration), distortion=distortion,
                  j_motor=(net / acceleration).real, j_speed=(net / speed_acceleration).real,
                  j_command=((command - gravity) / acceleration).real,
                  torque_gain=abs(torque / command), torque_phase_deg=np.angle(torque / command, deg=True))
    if table is not None:
        if angle.min() < table[0, 0] or angle.max() > table[-1, 0]:
            raise ValueError('CV 配对表未覆盖本次实测角度，不能外推；可不传 --cv-pairs 先运行主估计。')
        rising = np.interp(angle, table[:, 0], table[:, 1])
        falling = np.interp(angle, table[:, 0], table[:, 2])
        resistance = (rising + falling + np.sign(data[:, 18]) * (rising - falling)) / 2
        load = _fundamental(motor_phase, resistance)
        result['j_cv'] = ((torque - load) / acceleration).real
    return result


def estimate(recording, table=None):
    """按 CH15 和 CH14 划分周期，舍弃启动两周期、缺口、饱和和不完整周期，保留逐周期结果。"""
    data = recording.data
    mask = recording.active & np.isin(recording.bits(4, 4), [7, 9]) & (data[:, 14] > 0)
    if not mask.any():
        raise ValueError('未找到已使能、直立且等待结束的 SINE 或 POSITION_SINE_SWEEP 激励，请检查 CH14 和 CH23。')
    if len(np.unique(recording.bits(11)[mask])) != 1:
        raise ValueError('请将不同轴的正弦试验分文件导出。')
    yaw = bool(recording.bits(11)[mask][0])
    if yaw and table is not None:
        raise ValueError('上 Pitch 的 CV 配对表不能用于 Yaw。')
    if not yaw and not np.all(recording.bits(0)[mask]):
        raise ValueError('上 Pitch 需要开启重力前馈以提供实测角对应的 CH8 补偿。')
    saturated = recording.saturated
    results = []
    for section in recording.intervals(mask):
        changes = np.flatnonzero(np.diff(data[section, 14])) + 1
        for block in np.split(np.arange(section.start, section.stop), changes):
            frequency = float(data[block[0], 14])
            nominal_count = 1e6 / (frequency * recording.quality['period_us'])
            if nominal_count < 20:
                continue
            # 逐档正弦的间隔可为小数秒，各档独立从零相位开始。
            local_time = data[block, 15]
            if int(data[block[0], 23]) >> 4 & 15 == 9:
                local_time = local_time - local_time[0]
            turns = np.floor(local_time * frequency)
            boundaries = np.flatnonzero(np.diff(turns)) + 1
            for indices in np.split(block, boundaries)[2:]:
                if saturated[indices].any():
                    continue
                indices = indices[recording.fresh[indices]]
                if len(indices) < 0.9 * nominal_count:
                    continue
                phase = data[indices, 15] * frequency
                if np.ptp(phase) < 0.95 or np.diff(phase).max() > 0.05:
                    continue
                result = _cycle(recording, indices, frequency, yaw, table)
                if result is not None:
                    results.append(result)
    if not results or np.unique([row['frequency_hz'] for row in results], return_counts=True)[1].max() < 5:
        raise ValueError('没有频点达到 5 个可用周期。请检查采样率、实际运动、反馈新鲜度、饱和或缺帧情况。')
    return {key: np.array([row[key] for row in results]) for key in results[0]}


def _frequency_report(values):
    """给出周期间重复性与不同观测路径的差异，避免把单频结果当成独立物理标定。"""
    frequency = values['frequency_hz'][0]
    lower, inertia, upper = np.percentile(values['j_motor'], [5, 50, 95])
    speed = np.median(values['j_speed'])
    command = np.median(values['j_command'])
    quarter = len(values['j_motor']) // 4
    start = np.median(values['j_motor'][:quarter])
    end = np.median(values['j_motor'][-quarter:])
    phase = np.degrees(np.angle(np.mean(np.exp(1j * np.radians(values['torque_phase_deg'])))))
    lines = [f'SINE {frequency:g} Hz，剔除启动两个周期及不合格周期后采用 {len(values["j_motor"])} 个周期。',
             f'参考/实测位置基波幅值 {np.median(values["ref_amplitude_rad"]):.5f}/{np.median(values["amplitude_rad"]):.5f} rad，'
             f'实测加速度基波幅值 {np.median(values["acceleration_rad_s2"]):.3f} rad/s²。',
             f'实测角非基波残差与基波 RMS 比值中位数 {np.median(values["distortion"]):.2%}。',
             f'主估计 CH3 扣 CH8 / 实测角基波加速度：J = {inertia:.7f} kg·m²，周期 P05～P95 [{lower:.7f}, {upper:.7f}]。',
             f'首尾各 {quarter} 周期的 J 中位数：{start:.7f} → {end:.7f} kg·m²。',
             f'原始电机速度 CH18 基波求导交叉检查：{speed:.7f} kg·m²。',
             f'命令 CH16 路径等效值：{command:.7f} kg·m²（不是独立的实际力矩测量）。',
             f'反馈/命令基波幅值比 {np.median(values["torque_gain"]):.3f}，相位差 {phase:+.2f}°；不按该相位直接补偿延迟。']
    comparisons = {'原始速度': speed, '命令': command}
    if 'j_cv' in values:
        comparisons['CV'] = np.median(values['j_cv'])
        lines.append(f'以 CV 同角度、同方向力矩替代 CH8 的敏感性对照：{comparisons["CV"]:.7f} kg·m²。')
    if inertia > 0:
        lines.append('相对主估计：' + '，'.join(f'{name} {value / inertia - 1:+.1%}' for name, value in comparisons.items()) + '。')
    if inertia <= 0 or speed <= 0:
        lines.append('质量：惯量非正，请核对方向、时间基准和重力模型，不建议写入。')
    elif upper - lower > 0.2 * inertia or any(abs(value - inertia) > 0.2 * inertia for value in comparisons.values()):
        lines.append('质量：不同路径或周期间差异超过主估计的 20%，暂不建议替换固件惯量。')
    else:
        lines.append('质量：各路径与主估计之差、周期 P05～P95 跨度均未超过主估计的 20%，仍需跨频率验证。')
    return '\n'.join(lines)


def _report(values, frequencies):
    """同频多轮合并统计，跨频对照中位数，不把各频点混算成一个惯量。"""
    sections = []
    medians = []
    for frequency in frequencies:
        selected = values['frequency_hz'] == frequency
        if selected.sum() < 5:
            sections.append(f'SINE {frequency:g} Hz 仅 {selected.sum()} 个可用周期，不足 5 个，不参与比较。')
            continue
        group = {key: column[selected] for key, column in values.items()}
        sections.append(_frequency_report(group))
        medians.append(np.median(group['j_motor']))
    if len(medians) > 1:
        sections.append(f'跨频对照：各档 J 中位数范围 [{min(medians):.7f}, {max(medians):.7f}] kg·m²，'
                        f'极差 {np.ptp(medians):.7f} kg·m²。')
    sections.append('同相投影假设摩擦主要与速度同相。单频无法分离位置扰动、力矩反馈动态和惯量；分位数仅表示重复性。')
    return '\n\n'.join(sections)


def _plot(values, output):
    """对比逐周期等效惯量、加速度幅值和命令到反馈的相位。"""
    try:
        from matplotlib.figure import Figure
    except ImportError:
        print('未安装 matplotlib，跳过绘图。')
        return
    figure = Figure(figsize=(10, 8), layout='constrained')
    inertia, amplitude, phase, frequency = figure.subplots(4, 1, sharex=True, height_ratios=[2, 1, 1, 0.6])
    for key, label in [('j_motor', 'DM torque / angle'), ('j_speed', 'DM torque / raw speed'),
                       ('j_command', 'Command / angle'), ('j_cv', 'DM torque with CV correction')]:
        if key in values:
            inertia.plot(values['time_s'], values[key], '.-', linewidth=0.7, markersize=3, label=label)
    inertia.set_ylabel('Effective J (kg m²)')
    inertia.legend(ncol=2)
    amplitude.plot(values['time_s'], values['acceleration_rad_s2'], linewidth=1)
    amplitude.set_ylabel('Acceleration (rad/s²)')
    phase.plot(values['time_s'], values['torque_phase_deg'], linewidth=1)
    phase.set_ylabel('DM / cmd phase (°)')
    frequency.plot(values['time_s'], values['frequency_hz'], '.', markersize=3)
    frequency.set(xlabel='Time (s)', ylabel='SINE (Hz)')
    for panel in (inertia, amplitude, phase, frequency):
        panel.grid(alpha=0.25)
    figure.savefig(output / 'inertia.png', dpi=140)


def run(recording, output=None, cv_pairs=None):
    """保存报告、逐周期数据和对照图，不修改固件。"""
    path = Path(cv_pairs).expanduser().resolve() if cv_pairs else None
    values = estimate(recording, _cv_table(path) if path else None)
    active_sine = recording.active & np.isin(recording.bits(4, 4), [7, 9]) & (recording.data[:, 14] > 0)
    report = _report(values, np.unique(recording.data[active_sine, 14]))
    if path:
        report += f'\nCV 配对表：{path}'
    output = Path(output).expanduser() if output else recording.path.with_name(recording.path.stem + '_inertia')
    output.mkdir(parents=True, exist_ok=True)
    (output / 'report.txt').write_text(recording.summary() + '\n' + report + '\n', encoding='utf-8')
    with (output / 'cycles.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(values.keys())
        writer.writerows(zip(*values.values()))
    print(report)
    _plot(values, output)
    print(f'报告目录：{output.resolve()}')


if __name__ == '__main__':
    import sys
    if __package__:
        from .main import main
    else:
        from main import main
    sys.exit(main(['08', *sys.argv[1:]]))
