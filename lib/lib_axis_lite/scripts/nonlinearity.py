"""11 上 Pitch 双向 CV：按原始编码器角辨识位置偏置和库仑幅值，按速度整档留出验证。"""

from pathlib import Path

import numpy as np

if __package__:
    from .gravity_friction import BIN_RAD, collect_pairs
else:
    from gravity_friction import BIN_RAD, collect_pairs


def _predict(table, encoder, shape):
    """与固件一致，实测机械角分段线性插值，表外取端点；仅库仑项乘 tanh。"""
    bias = np.interp(encoder, table[:, 0], table[:, 1])
    friction = np.interp(encoder, table[:, 0], table[:, 2])
    return bias + shape * friction


def _rmse(error):
    """双向轴侧力矩预测误差，单位 Nm。"""
    return np.sqrt(np.mean(error**2))


def estimate(recording, width=0.10):
    """CH8 扣除各方向的世界角重力，CH10 只作为原模型基准，不从 DM 总力矩重复扣除。"""
    if not np.isfinite(width) or width < 0:
        raise ValueError('tanh 速度尺度必须为非负有限值。')
    active = recording.active & (recording.bits(4, 4) == 6)
    if not active.any() or not np.all(recording.bits(0, 4)[active] == 3):
        raise ValueError('需要上 Pitch 未装表的 G+F / CV / VELOCITY 录波。')
    pairs, cycles = collect_pairs(recording, encoder=True)
    speed = pairs[:, 1]
    levels = np.unique(speed)
    if len(levels) < 2:
        raise ValueError('跨速度验证至少需要两档不同的给定速率。')
    up, down = pairs[:, 2:8], pairs[:, 8:14]
    encoder = np.column_stack((up[:, 4], down[:, 4]))
    cell = np.floor(encoder.mean(axis=1) / BIN_RAD).astype(int)
    load = np.column_stack((up[:, 2] - up[:, 3], down[:, 2] - down[:, 3]))
    baseline = np.column_stack((up[:, 5], down[:, 5]))
    scale = np.tanh(speed / width) if width else np.ones_like(speed)
    shape = scale[:, None] * np.array([1, -1])
    observed = np.column_stack((load.mean(axis=1), (load[:, 0] - load[:, 1]) / (2 * scale)))
    cells = np.unique(cell)
    counts = np.array([[np.count_nonzero((speed == level) & (cell == key)) for key in cells] for level in levels])
    supported = np.all(counts >= 3, axis=0)
    cells, counts = cells[supported], counts[:, supported]
    if len(cells) < 4:
        raise ValueError('至少需要 4 个公共角度格，每档每格不少于 3 趟，建议多采集几轮。')
    centers = (cells + 0.5) * BIN_RAD
    tables = np.array([[observed[(level == speed) & (cell == key)].mean(axis=0) for key in cells] for level in levels])
    table = np.column_stack((centers, tables.mean(axis=0)))
    if not np.isfinite(table).all() or np.any(table[:, 2] < 0):
        raise ValueError('出现异常表值或负库仑幅值，请核对反馈方向和重力补偿。')
    used = np.isin(cell, cells)
    predicted = np.full_like(load, np.nan)
    lines = [f'完整往返 {cycles} 次，合格配对 {len(pairs)} 组，跨速验证 {used.sum()} 组。',
             f'CH17 分格 {BIN_RAD:g} rad，公共节点 {len(table)} 个，范围 {centers[0]:.4f}～{centers[-1]:.4f} rad，'
             f'最大节点间隔 {np.diff(centers).max():.4f} rad。',
             f'tanh 宽度 {width:g} rad/s，偏置 [{table[:, 1].min():.5f}, {table[:, 1].max():.5f}] Nm，'
             f'库仑幅值 [{table[:, 2].min():.5f}, {table[:, 2].max():.5f}] Nm。',
             '整档留出：给定速度 / 配对数 / 原模型 RMSE → 其余速度建表后的 RMSE (Nm)']
    for index, level in enumerate(levels):
        test = used & (speed == level)
        train = np.column_stack((centers, np.delete(tables, index, axis=0).mean(axis=0)))
        predicted[test] = _predict(train, encoder[test], shape[test])
        before = _rmse(load[test] - baseline[test])
        after = _rmse(load[test] - predicted[test])
        lines.append(f'{level:g} rad/s / {test.sum()} / {before:.6f} → {after:.6f}' + ('，未改善' if after >= before else ''))
    before = _rmse(load[used] - baseline[used])
    after = _rmse(load[used] - predicted[used])
    change = f'，降低 {1-after/before:.2%}' if before > 0 else ''
    lines.extend([f'合并双向力矩 RMSE：{before:.6f} → {after:.6f} Nm{change}。',
                  '验证只预测匀速运动时的 DM 总力矩，不代表静摩擦、换向或开环位置误差的改善。',
                  '最终表对各速度档等权平均；标定时黏性系数应为零。实机使用前核对编码器零点和行程。'])
    return table, levels, counts, tables, np.column_stack((pairs, observed, used, predicted)), '\n'.join(lines)


def _plot(folder, table, levels, tables):
    """比较不同速度得到的位置偏置和库仑幅值，黑线为输出表。"""
    try:
        from matplotlib.figure import Figure
    except ImportError:
        print('未安装 matplotlib，跳过绘图。')
        return
    figure = Figure(figsize=(9, 6), layout='constrained')
    panels = figure.subplots(2, sharex=True)
    for index, panel in enumerate(panels):
        for level, values in zip(levels, tables):
            panel.plot(table[:, 0], values[:, index], '.-', label=f'{level:g} rad/s')
        panel.plot(table[:, 0], table[:, index+1], 'k--', label='Table')
        panel.set_ylabel(('Bias (Nm)', 'Coulomb amplitude (Nm)')[index])
        panel.grid(alpha=0.25)
        panel.legend()
    panels[-1].set_xlabel('Motor encoder (rad)')
    figure.savefig(folder / 'nonlinearity.png', dpi=140)


def run(recording, output=None, width=0.10):
    """在录波旁生成 C 初始化项、分档统计、逐对验证值和报告，不覆盖 App。"""
    table, levels, counts, tables, detail, report = estimate(recording, width)
    folder = Path(output).expanduser() if output else recording.path.with_name(recording.path.stem + '_nonlinearity')
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'report.txt').write_text(recording.summary() + '\n' + report + '\n', encoding='utf-8')
    columns = ['encoder_rad', 'bias_nm', 'coulomb_nm']
    for level in levels:
        columns.extend([f'count_{level:g}', f'bias_{level:g}', f'coulomb_{level:g}'])
    stats = np.column_stack([np.column_stack((count, values)) for count, values in zip(counts, tables)])
    np.savetxt(folder / 'angle_bins.csv', np.column_stack((table, stats)), fmt='%.9g', delimiter=',',
               header=','.join(columns), comments='')
    np.savetxt(folder / 'pairs.csv', detail, fmt='%.9g', delimiter=',', comments='',
               header='cycle,target_rad_s,up_world,up_speed,up_dm,up_gravity,up_encoder,up_friction,'
                      'down_world,down_speed,down_dm,down_gravity,down_encoder,down_friction,'
                      'bias_nm,coulomb_nm,used,heldout_up_minus_gravity,heldout_down_minus_gravity')
    entries = ''.join(f'    {{.encoder = {angle:.7f}f, .bias = {bias:.7f}f, .coulomb = {friction:.7f}f}},\n'
                      for angle, bias, friction in table)
    (folder / 'pitchup_load.inc').write_text(entries, encoding='utf-8')
    _plot(folder, table, levels, tables)
    print(report)
    print(f'报告目录：{folder.resolve()}')


if __name__ == '__main__':
    import sys
    if __package__:
        from .main import main
    else:
        from main import main
    sys.exit(main(['11', *sys.argv[1:]]))
