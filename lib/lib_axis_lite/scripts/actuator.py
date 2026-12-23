"""10 逐频力矩响应：辨识最终命令到 DM 力矩反馈的链路，适用于当前直驱轴。"""

import csv
from pathlib import Path

import numpy as np

if __package__:
    from .common import fundamental
else:
    from common import fundamental


TRIM_S = 0.5


def _block(recording, indices, frequency):
    """剔除启动瞬态，分别使用命令时刻和 CAN 到达时刻；两组基波共用时间原点。"""
    data = recording.data
    origin = recording.time[indices[0]]
    selected = indices[recording.time[indices] >= origin + TRIM_S - 1e-6]
    selected = selected[recording.fresh[selected]]
    period = recording.quality['period_us'] * 1e-6
    if len(selected) < 32 or frequency * period >= 1 / 6:
        raise ValueError('采样不足')
    times = recording.time[selected] - origin
    if np.ptp(times) * frequency < 3 or len(selected) * period < 0.8 * np.ptp(times):
        raise ValueError('稳态不足三周期或缺拍过多')
    omega = 2 * np.pi * frequency
    command_phase = omega * times
    motor_phase = omega * (recording.motor_time[selected] - origin)
    samples = data[selected]
    injection, command = fundamental(command_phase, samples[:, [12, 16]])
    torque, encoder, speed = fundamental(motor_phase, samples[:, [3, 17, 18]])
    angle_phase = omega * (recording.imu_time[selected] - origin) if int(samples[0, 23]) & (1 << 11) else motor_phase
    angle = fundamental(angle_phase, np.unwrap(samples[:, 1]))
    if min(abs(injection), abs(command), abs(torque)) < 1e-6:
        raise ValueError('激励、下发或反馈基波过小')
    for phase, signal, tone in [(command_phase, samples[:, 16], command), (motor_phase, samples[:, 3], torque)]:
        residual = signal - np.real(tone * np.exp(1j * phase))
        if abs(tone) < 5 * np.std(residual) * np.sqrt(2 / len(signal)):
            raise ValueError('命令或反馈基波信噪比低')
    transfer = torque / command
    return dict(start_s=origin, frequency_hz=frequency, samples=len(selected), ref_rad=np.median(samples[:, 4]),
                injection_nm=abs(injection), command_nm=abs(command), dm_nm=abs(torque), gain=abs(transfer),
                gain_db=20 * np.log10(abs(transfer)), phase_deg=np.angle(transfer, deg=True),
                world_pp_deg=np.degrees(2 * abs(angle)), encoder_pp_deg=np.degrees(2 * abs(encoder)),
                dm_speed_rad_s=abs(speed), encoder_speed_rad_s=omega * abs(encoder),
                encoder_levels=len(np.unique(samples[:, 17])))


def estimate(recording):
    """从 CH14 切分同频连续段，不假定频点数或固定槽长；多频取各频点首次有效结果，同频保留各档。"""
    data = recording.data
    active = recording.active & (recording.bits(4, 4) == 5) & (data[:, 14] > 0)
    if not active.any():
        raise ValueError('未找到已使能、直立且等待结束的 TORQUE_SINE_SWEEP，请检查 CH14 和 CH23。')
    states = np.unique(data[active, 23])
    if len(states) != 1:
        raise ValueError('录波中轴或控制配置变化，请分文件辨识。')
    blocks = []
    for section in recording.intervals(active):
        cuts = np.flatnonzero(np.diff(data[section, 14])) + 1
        blocks.extend(np.split(np.arange(section.start, section.stop), cuts))
    duration = np.median([np.ptp(recording.time[block]) for block in blocks])
    rows, rejected = [], []
    seen = set()
    saturated = recording.saturated
    for block in blocks:
        frequency = data[block[0], 14]
        try:
            if np.ptp(recording.time[block]) < 0.95 * duration:
                raise ValueError('频段不完整')
            if saturated[block].any():
                raise ValueError('最终力矩限幅')
            row = _block(recording, block, frequency)
        except ValueError as error:
            rejected.append(f'{frequency:g} Hz @ {recording.time[block[0]]:.2f} s：{error}')
            continue
        row['used'] = int(frequency not in seen)
        rows.append(row)
        seen.add(frequency)
    if len(seen) == 1 and len(np.unique(data[active, 14])) == 1:
        if len(rows) < 2:
            raise ValueError('同频对比需要至少两个有效段，请设置可在 CH14 观察到的非零 interval。' + '；'.join(rejected[:3]))
        for row in rows:
            row['used'] = 1
        return rows, None, rejected
    if len(seen) < 4:
        raise ValueError(f'仅 {len(seen)} 个有效频点，拟合至少需要 4 个不同频率。' + '；'.join(rejected[:3]))
    selected = sorted((row for row in rows if row['used']), key=lambda row: row['frequency_hz'])
    values = {key: np.array([row[key] for row in selected]) for key in selected[0]}
    values['response'] = values['gain'] * np.exp(1j * np.radians(values['phase_deg']))
    return rows, values, rejected


def _model(frequency, gain, delay, tau):
    """一阶惯性加纯延迟的复频响，时间参数为秒。"""
    angular = 2j * np.pi * frequency
    return gain * np.exp(-angular * delay) / (1 + angular * tau)


def fit(frequency, response):
    """复数等权最小二乘：给定延迟和时间常数时解析求非负增益，再对时间参数粗搜和细搜。"""
    angular = 2j * np.pi * frequency
    delay = tau = 0.025
    for radius, count in ((0.025, 201), (0.00025, 51)):
        offsets = np.linspace(-radius, radius, count)
        delays = np.clip(delay + offsets, 0, 0.05)
        taus = np.clip(tau + offsets, 0, 0.05)
        lag = np.exp(-angular * delays[:, None])
        pole = 1 / (1 + angular * taus[:, None])
        power = np.sum(abs(pole)**2, axis=1)
        projection = np.maximum(((lag * response.conj()) @ pole.T).real, 0)
        scores = projection**2 / power
        row, col = np.unravel_index(np.argmax(scores), scores.shape)
        gain = projection[row, col] / power[col]
        delay, tau = delays[row], taus[col]
    if gain <= 0:
        raise ValueError('拟合增益非正，请检查命令与反馈方向。')
    return gain, delay, tau


def _crossing(frequency, values, target):
    """在相邻实测点间插值首个下降交点，不向扫频范围外推。"""
    crossings = np.flatnonzero((values[:-1] > target) & (values[1:] <= target))
    if not len(crossings):
        return '未覆盖'
    index = crossings[0]
    part = (target - values[index]) / (values[index + 1] - values[index])
    return f'{frequency[index] + part * (frequency[index + 1] - frequency[index]):.2f} Hz'


def _model_report(frequency, response, model):
    """同时报告幅相拟合误差和参数边界，避免把等效链路误当作电机本体。"""
    gain, delay, tau = model
    ratio = _model(frequency, *model) / response
    db_error = np.sqrt(np.mean((20 * np.log10(abs(ratio)))**2))
    phase_error = np.sqrt(np.mean(np.angle(ratio, deg=True)**2))
    message = (f'一阶加延迟拟合：K={gain:.4f}，L={delay*1000:.2f} ms，T={tau*1000:.2f} ms；'
               f'幅值/相位 RMS 误差 {db_error:.2f} dB / {phase_error:.2f}°。')
    if delay in (0, 0.05) or tau in (0, 0.05):
        message += ' 时间参数触及搜索边界，不能可靠分离延迟和惯性。'
    return message


def _summary(values, model):
    """逐文件给出实测低频增益、带宽、相位交点及速度反馈诊断。"""
    frequency = values['frequency_hz']
    response = values['response']
    low = np.mean(values['gain'][:3])
    bandwidth = _crossing(frequency, 20 * np.log10(values['gain'] / low), -3)
    phase90 = _crossing(frequency, np.degrees(np.unwrap(np.angle(response))), -90)
    lines = [f'{len(frequency)} 个频点，{frequency[0]:g}～{frequency[-1]:g} Hz，'
             f'注入振幅 {values["injection_nm"].min():.3f}～{values["injection_nm"].max():.3f} Nm，'
             f'保持角中位数 {np.median(values["ref_rad"]):.6f} rad。',
             f'前三点平均增益 {low:.4f}，相对该增益的 -3 dB 交点 {bandwidth}，-90° 交点 {phase90}。',
             _model_report(frequency, response, model)]
    static = frequency[values['encoder_levels'] == 1]
    if len(static):
        lines.append(f'以下频点稳态 CH17 只有一个编码值：{static} Hz，不能仅凭 CH18 判断共振。')
    return '\n'.join(lines)


def _plot(groups, model, output):
    """比较命令到力矩反馈的增益、相位，另画每份录波的编码器与 DM 速度。"""
    try:
        from matplotlib.figure import Figure
    except ImportError:
        print('未安装 matplotlib，跳过绘图。')
        return
    figure = Figure(figsize=(10, 6 + 2 * len(groups)), layout='constrained')
    panels = figure.subplots(2 + len(groups), 1, sharex=True)
    for number, values in enumerate(groups, 1):
        freq = values['frequency_hz']
        label = f'#{number} {np.median(values["injection_nm"]):.3f} Nm (median)'
        panels[0].plot(freq, values['gain_db'], '.-', label=label)
        panels[1].plot(freq, np.degrees(np.unwrap(np.angle(values['response']))), '.-', label=label)
        speed = panels[number + 1]
        speed.plot(freq, values['dm_speed_rad_s'], '.-', label='DM speed')
        speed.plot(freq, values['encoder_speed_rad_s'], '.-', label='Encoder derivative')
        speed.set_ylabel(f'#{number} Speed (rad/s)')
    grid = np.linspace(min(group['frequency_hz'][0] for group in groups),
                       max(group['frequency_hz'][-1] for group in groups), 500)
    prediction = _model(grid, *model)
    panels[0].plot(grid, 20 * np.log10(abs(prediction)), 'k--', label='Fit')
    panels[1].plot(grid, np.degrees(np.unwrap(np.angle(prediction))), 'k--', label='Fit')
    panels[0].set_ylabel('Gain (dB)')
    panels[1].set_ylabel('Phase (deg)')
    panels[-1].set_xlabel('Frequency (Hz)')
    for panel in panels:
        panel.legend(fontsize=8, ncol=3)
        panel.grid(alpha=0.25)
    figure.savefig(output / 'response.png', dpi=140)


def _amplitude_plot(rows, output):
    """固定频率时逐档比较命令到反馈的幅相，不拟合频率响应模型。"""
    try:
        from matplotlib.figure import Figure
    except ImportError:
        print('未安装 matplotlib，跳过绘图。')
        return
    figure = Figure(figsize=(9, 6), layout='constrained')
    panels = figure.subplots(2, 1, sharex=True)
    for panel, key, label in zip(panels, ('gain', 'phase_deg'), ('Gain', 'Phase (deg)')):
        panel.plot([row['injection_nm'] for row in rows], [row[key] for row in rows], 'o')
        panel.set_ylabel(label)
        panel.grid(alpha=0.25)
    panels[0].set_title(f'{rows[0]["frequency_hz"]:g} Hz')
    panels[1].set_xlabel('Injection amplitude (Nm)')
    figure.savefig(output / 'response.png', dpi=140)


def run(recording, output=None, other=None):
    """单次或双录波分析。每份录波独立分段、拟合，联合模型只使用两组共有频点。"""
    recordings = [recording] if other is None else [recording, other]
    rows, groups, reports = [], [], []
    for number, source in enumerate(recordings, 1):
        blocks, values, rejected = estimate(source)
        if number > 1:
            if source.path == recording.path or source.bits(11)[source.active][0] != recording.bits(11)[recording.active][0]:
                raise ValueError('对比需要同一轴的两份不同录波。')
        rows.extend(dict(recording=number, **block) for block in blocks)
        if values is None:
            if other is not None:
                raise ValueError('同频多振幅请单独分析一份录波，--compare 用于两份多频录波。')
            reports.extend([source.summary(), f'固定 {blocks[0]["frequency_hz"]:g} Hz，按时间列出各档实测响应，不估计带宽和延迟。',
                            '起始时刻 (s) / 注入 (Nm) / 命令 (Nm) / 反馈 (Nm) / 增益 / 相位 (°)'])
            reports.extend(f'{r["start_s"]:.3f} / {r["injection_nm"]:.4f} / {r["command_nm"]:.4f} / {r["dm_nm"]:.4f} / '
                           f'{r["gain"]:.4f} / {r["phase_deg"]:.2f}' for r in blocks)
            reports.extend(rejected)
            break
        groups.append(values)
        model = fit(values['frequency_hz'], values['response'])
        reports.append(f'#{number} {source.summary()}\n{_summary(values, model)}\n'
                       f'重复频段 {len(blocks)-len(values["frequency_hz"])} 个；剔除频段 {len(rejected)} 个。'
                       + ('\n' + '\n'.join(rejected) if rejected else ''))
    if other is not None:
        common, first, second = np.intersect1d(groups[0]['frequency_hz'], groups[1]['frequency_hz'], return_indices=True)
        if len(common) < 4:
            raise ValueError('两份录波的有效共有频点不足 4 个。')
        difference = abs(groups[0]['gain'][first] - groups[1]['gain'][second])
        frequency = np.tile(common, 2)
        response = np.r_[groups[0]['response'][first], groups[1]['response'][second]]
        model = fit(frequency, response)
        reports.append(f'联合拟合 {len(common)} 个共有频点，最大增益差 {difference.max():.4f} '
                       f'出现在 {common[np.argmax(difference)]:g} Hz。保持角和装配不同也可能影响比较。\n'
                       + _model_report(frequency, response, model))
    if groups:
        reports.append('每段舍弃前 0.5 s，按各自时间戳拟合 CH3 / CH16 基波。每频点首次有效段 used=1，重复段仅供核对。\n'
                       'H(s)=K exp(−Ls)/(1+Ts) 描述命令到 DM 反馈，包含反馈处理，不直接写入 FF_DELAY_S。')
    report = '\n\n'.join(reports)
    folder = Path(output).expanduser() if output else recording.path.with_name(recording.path.stem + '_actuator')
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'report.txt').write_text(report + '\n', encoding='utf-8')
    with (folder / 'frequencies.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(report)
    if groups:
        _plot(groups, model, folder)
    else:
        _amplitude_plot(rows, folder)
    print(f'报告目录：{folder.resolve()}')


if __name__ == '__main__':
    import sys
    if __package__:
        from .main import main
    else:
        from main import main
    sys.exit(main(['10', *sys.argv[1:]]))
