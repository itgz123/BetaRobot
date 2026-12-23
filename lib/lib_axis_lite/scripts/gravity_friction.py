"""06/07 上 Pitch 联合辨识：同角度配对，按实测速度同时拟合重力和双向摩擦。"""

from pathlib import Path

import numpy as np


BIN_RAD = 0.02
HALF_WINDOW_S = 0.05
TRIM_S = 0.25
MAX_ACCEL = 1.0


def _windows(recording, leg):
    """按实测时间构造 100 ms 窗口，用角度斜率排除粘滞段，用同窗 DM 力矩均值抑制抖动。"""
    data = recording.data[leg]
    time = recording.time[leg]
    position = data[:, 1]
    reference = data[:, 5]
    if len(time) < 5 or time[-1] - time[0] < 2 * TRIM_S:
        return np.empty((0, 6))
    left = np.searchsorted(time, time - HALF_WINDOW_S, side='right') - 1
    right = np.searchsorted(time, time + HALF_WINDOW_S)
    center = np.flatnonzero((time >= time[0] + TRIM_S) & (time <= time[-1] - TRIM_S))
    left, right = left[center], right[center]
    duration = time[right] - time[left]
    speed = (position[right] - position[left]) / duration
    first = (position[center] - position[left]) / (time[center] - time[left])
    second = (position[right] - position[center]) / (time[right] - time[center])
    acceleration = 2 * (second - first) / duration
    target = reference[center]
    valid = (np.abs(speed - target) <= 0.6 * np.abs(target)) & (np.abs(acceleration) <= MAX_ACCEL)
    valid &= (position[center] > position.min() + BIN_RAD) & (position[center] < position.max() - BIN_RAD)
    invalid = ~recording.fresh[leg] | (np.abs(data[:, 13] - data[:, 16]) > 1e-6)
    invalid_count = np.r_[0, np.cumsum(invalid)]
    valid &= (invalid_count[right + 1] == invalid_count[left])
    valid &= (right - left) >= 0.85 * duration / (recording.quality['period_us'] * 1e-6)
    motor_time = recording.motor_time[leg]
    torque = data[:, 3]
    fresh = recording.fresh[leg]
    motor_time, torque = motor_time[fresh], torque[fresh]
    if not len(motor_time):
        return np.empty((0, 6))
    begin = np.searchsorted(motor_time, time[left])
    end = np.searchsorted(motor_time, time[right], side='right')
    total = np.r_[0.0, np.cumsum(torque)]
    valid &= end > begin
    mean_torque = (total[end] - total[begin]) / np.maximum(end - begin, 1)
    return np.column_stack((position[center], speed, mean_torque, data[center, 8], data[center, 17], data[center, 10]))[valid]


def _pair_legs(recording, up, down, cycle, encoder):
    """每趟每个角度格只贡献一个观测，避免停车或慢速段因采样点多而主导拟合。"""
    positive, negative = _windows(recording, up), _windows(recording, down)
    coordinate = 4 if encoder else 0
    up_bins = np.floor(positive[:, coordinate] / BIN_RAD).astype(int)
    down_bins = np.floor(negative[:, coordinate] / BIN_RAD).astype(int)
    target = recording.data[up.start, 5]
    for cell in np.intersect1d(up_bins, down_bins):
        rising = positive[up_bins == cell]
        falling = negative[down_bins == cell]
        if min(len(rising), len(falling)) < 4:
            continue
        forward, reverse = rising.mean(axis=0), falling.mean(axis=0)
        if abs(forward[coordinate] - reverse[coordinate]) > BIN_RAD / 2 or abs(forward[1] + reverse[1]) > 0.4 * target:
            continue
        if encoder:
            yield (cycle, target, *forward, *reverse)
        else:
            angle, _, gravity, old = (forward[:4] + reverse[:4]) / 2
            yield (cycle, angle, gravity, old, forward[1], reverse[1], forward[2], reverse[2],
                   recording.data[up.start, 14], target, forward[0], reverse[0])


def _cv_mask(recording):
    """选出上 Pitch 纯速度环往复段，排除等待、失能和额外力矩注入。"""
    data = recording.data
    mask = recording.active & (recording.bits(11) == 0) & (recording.bits(4, 4) == 6) & (recording.bits(8, 3) == 2)
    return mask & (data[:, 5] != 0) & (data[:, 12] == 0)


def collect_pairs(recording, *, encoder=False):
    """06/07 按世界角配对；11 按编码器配对，只取两端都有换向记录的完整往返。"""
    data = recording.data
    mask = _cv_mask(recording)
    if not mask.any():
        raise ValueError('没有直立、已使能的上 Pitch CV + VELOCITY 区间，请检查 CH23。')
    pairs = []
    cycle = 0
    for section in recording.intervals(mask):
        changes = np.flatnonzero((np.diff(data[section, 5]) != 0) | (np.diff(data[section, 14]) != 0)) + section.start + 1
        bounds = np.r_[section.start, changes, section.stop]
        for start, turn, stop in zip(bounds, bounds[1:], bounds[2:]):
            if encoder and (start == section.start or stop == section.stop):
                continue
            if data[start, 5] <= 0 or data[start, 5] != -data[turn, 5] or data[start, 14] != data[turn, 14]:
                continue
            cycle += 1
            pairs.extend(_pair_legs(recording, slice(start, turn), slice(turn, stop), cycle, encoder))
    if len(pairs) < 8:
        raise ValueError(f'仅有 {len(pairs)} 个合格正反向角度对，无法拟合。请检查卡滞、换向、力矩饱和和速度跟踪。')
    return np.asarray(pairs), cycle


def _rmse(errors):
    """力矩残差的均方根，单位 Nm。"""
    return np.sqrt(np.mean(np.square(errors)))


def _observations(pairs):
    """每个角度格展开为上、下行两行，不用配对均值代替各方向的实测运动量。"""
    return np.column_stack([pairs[:, columns].ravel() for columns in ([10, 11], [4, 5], [6, 7])])


def _design(samples, width, gravity_terms, friction_terms):
    """重力列为 cos、sin；摩擦列与固件一致，负向列自带符号，系数均为正幅值。"""
    angle, speed, _ = samples.T
    gravity = np.column_stack((np.cos(angle), np.sin(angle)))[:, :gravity_terms]
    shape = np.tanh(speed / width) if width else np.sign(speed)
    if friction_terms == 4:
        forward = speed > 0
        return np.column_stack((gravity, shape * forward, shape * ~forward, speed * forward, speed * ~forward))
    return np.column_stack((gravity, shape, speed))[:, :gravity_terms + friction_terms]


def _linear_fit(matrix, torque, gravity_terms):
    """枚举至多四个摩擦系数的零边界，取满足非负约束的最小二乘解，重力系数不限制符号。"""
    best = None
    friction_terms = matrix.shape[1] - gravity_terms
    for subset in range((1 << friction_terms) - 1, -1, -1):
        columns = list(range(gravity_terms)) + [gravity_terms + index for index in range(friction_terms) if subset >> index & 1]
        active = matrix[:, columns]
        solution, _, rank, _ = np.linalg.lstsq(active, torque, rcond=None)
        if rank < len(columns) or np.any(solution[gravity_terms:] < 0):
            continue
        error = _rmse(active @ solution - torque)
        if best is None or error < best[0]:
            coefficients = np.zeros(matrix.shape[1])
            coefficients[columns] = solution
            best = error, coefficients
        if len(columns) == matrix.shape[1]:
            break
    if best is None:
        raise ValueError('角度覆盖不足，不能独立估计所选重力参数。')
    return best


def _fit(samples, gravity_terms, friction_terms):
    """只搜索一个非线性参数：共用 tanh 宽度。0 表示符号极限，不代表测出了零速特性。"""
    widths = [0.0]
    if friction_terms > 1:
        speed = np.abs(samples[:, 1])
        widths.extend(np.geomspace(speed.min() / 3, speed.max(), 32))
    best = None
    for width in widths:
        matrix = _design(samples, width, gravity_terms, friction_terms)
        error, coefficients = _linear_fit(matrix, samples[:, 2], gravity_terms)
        if best is None or error < best['rmse'] - 1e-10:
            best = dict(width=width, coefficients=coefficients, rmse=error, condition=np.linalg.cond(matrix))
    return best


def _parameters(model):
    """返回固件顺序的 G、相位、正反向库仑、正反向黏性和共用宽度。"""
    terms = model['gravity_terms']
    coefficients = model['coefficients']
    cosine, sine = np.pad(coefficients[:terms], (0, 2-terms))
    friction = coefficients[terms:]
    if len(friction) < 4:
        friction = np.repeat(np.pad(friction, (0, 2-len(friction))), 2)
    return np.array([np.hypot(cosine, sine), np.arctan2(sine, cosine), *friction, model['width']])


def fit_models(pairs):
    """多速度整档留出，单速度整趟留出。各折仅在训练数据上搜索宽度，不让同一对跨训练和验证。"""
    if np.ptp(pairs[:, 1]) < 0.1 or len(np.unique(np.floor(pairs[:, 1] / BIN_RAD))) < 5:
        raise ValueError('有效角度过窄，请扩大双向扫角范围。')
    samples = _observations(pairs)
    speeds = np.unique(pairs[:, 9])
    groups = np.repeat(pairs[:, 9] if len(speeds) > 1 else pairs[:, 0], 2)
    families = [('幅值+库仑', 1, 1), ('幅相+库仑', 2, 1)]
    if len(speeds) >= 3:
        families.extend([('幅相+对称摩擦', 2, 2), ('幅相+双向摩擦', 2, 4)])
    models = []
    for name, gravity_terms, friction_terms in families:
        model = _fit(samples, gravity_terms, friction_terms)
        model.update(name=name, gravity_terms=gravity_terms, friction_terms=friction_terms)
        matrix = _design(samples, model['width'], gravity_terms, friction_terms)
        model['prediction'] = (matrix @ model['coefficients']).reshape(-1, 2)
        model['gravity'] = (matrix[:, :gravity_terms] @ model['coefficients'][:gravity_terms]).reshape(-1, 2).mean(axis=1)
        validation = np.full(len(samples), np.nan)
        folds = []
        for group in np.unique(groups):
            test = groups == group
            if test.all() or np.linalg.matrix_rank(matrix[~test, :gravity_terms]) < gravity_terms:
                break
            refit = _fit(samples[~test], gravity_terms, friction_terms)
            validation[test] = _design(samples[test], refit['width'], gravity_terms, friction_terms) @ refit['coefficients']
            folds.append(_parameters(dict(refit, gravity_terms=gravity_terms)))
        model['cv'] = _rmse(validation - samples[:, 2])
        model['folds'] = np.asarray(folds)
        models.append(model)
    chosen = models[0]
    for model in models[1:]:
        if model['condition'] <= 100 and model['cv'] < chosen['cv'] * 0.95:
            chosen = model
    return models, chosen


def _angle_check(pairs):
    """在至少有三档覆盖的角度格中，整档留出，对比常量与同角度其他档的半差预测。"""
    cells = np.floor(pairs[:, 1] / BIN_RAD)
    levels = pairs[:, 9]
    half_diff = (pairs[:, 6] - pairs[:, 7]) / 2
    errors = []
    for cell in np.unique(cells):
        inside = cells == cell
        speeds = np.unique(levels[inside])
        if len(speeds) < 3:
            continue
        for speed in speeds:
            train = levels != speed
            measured = half_diff[inside & ~train]
            errors.extend(np.column_stack((measured - half_diff[train].mean(), measured - half_diff[inside & train].mean())))
    if not errors:
        return '同角度覆盖三个速度档的样本不足，无法验证位置相关性。'
    constant, position = np.asarray(errors).T
    return (f'半差跨速度档验证（同一批 {len(errors)} 对）：全局常量 RMSE {_rmse(constant):.5f} Nm，'
            f'按角度分格 RMSE {_rmse(position):.5f} Nm。半差含方向相关扰动，不能直接认定为纯摩擦。')


def _report(recording, pairs, cycle_count, models, chosen):
    """报告每档覆盖、模型可辨识性和验证结果；不把边界解当成已测得的物理零值。"""
    data = recording.data
    active = _cv_mask(recording) & recording.fresh
    speeds = np.unique(pairs[:, 9])
    groups = len(speeds) if len(speeds) > 1 else len(np.unique(pairs[:, 0]))
    lines = [f'正负行程组合 {cycle_count} 组（可含首尾部分行程），有效配对 {len(pairs)} 个，'
             f'覆盖 {pairs[:, 1].min():.4f} ～ {pairs[:, 1].max():.4f} rad',
             f'窗口 {2*HALF_WINDOW_S:.2f} s，去每段首尾 {TRIM_S} s，角度格 {BIN_RAD} rad，实测加速度上限 {MAX_ACCEL} rad/s²。',
             '档号 / 给定速率 / 配对实测速率均值 (rad/s) / |实测速度|<0.02 占比（含换向） / 配对数 / 力矩半差均值 (Nm)']
    for level in np.unique(data[active, 14]):
        trace = data[active & (data[:, 14] == level)]
        subset = pairs[pairs[:, 8] == level]
        slow = np.mean(np.abs(trace[:, 2]) < 0.02)
        velocity = np.mean((subset[:, 4] - subset[:, 5]) / 2) if len(subset) else np.nan
        friction = np.mean((subset[:, 6] - subset[:, 7]) / 2) if len(subset) else np.nan
        lines.append(f'{level:.0f} / {abs(trace[0, 5]):.3f} / {velocity:.3f} / {slow:.1%} / {len(subset)} / {friction:.4f}')
    method = '速度档' if len(speeds) > 1 else '往返'
    lines.append(f'联合预测上、下行 DM 力矩，按{method}留出：训练 RMSE / 验证 RMSE (Nm) / 条件数')
    for model in models:
        lines.append(f'{model["name"]}：{model["rmse"]:.5f} / {model["cv"]:.5f} / {model["condition"]:.1f}')
    lines.append('重力只拟合幅值和相位。增加参数要求验证 RMSE 改善 ≥5%，条件数 ≤100。')
    if len(speeds) >= 3:
        samples = _observations(pairs)
        unconstrained = np.linalg.lstsq(_design(samples, 0, 2, 2), samples[:, 2], rcond=None)[0]
        lines.append(f'不约束符号时共用黏性系数 {unconstrained[-1]:.5f} Nm·s/rad（仅诊断，负值不可作正阻尼）。')
        lines.append(_angle_check(pairs))
    if groups < 3 or not np.isfinite(chosen['cv']):
        lines.append('独立验证组不足，曲线仅供观察，不建议采用参数。')
        return '\n'.join(lines)
    amplitude, phase, positive, negative, visc_pos, visc_neg, width = _parameters(chosen)
    lines.extend([f'选择：{chosen["name"]}。G={amplitude:.6f} Nm，相位={phase:.6f} rad。',
                  f'库仑正/反={positive:.6f}/{negative:.6f} Nm，黏性正/反={visc_pos:.6f}/{visc_neg:.6f} Nm·s/rad，tanh 宽度={width:.6f} rad/s。',
                  f'配对半和相对原 CH8 的 RMSE {_rmse(pairs[:, 2]-pairs[:, 3]):.5f} Nm，'
                  f'相对拟合重力 {_rmse(pairs[:, 2]-chosen["gravity"]):.5f} Nm（仅对称摩擦时可直接比较）。'])
    bounds = np.column_stack((chosen['folds'].min(axis=0), chosen['folds'].max(axis=0)))
    lines.append('留出重拟合范围：' + '，'.join(f'{name} [{low:.4f}, {high:.4f}]' for name, (low, high) in
                 zip(('G', '相位', '库仑+', '库仑-', '黏性+', '黏性-', '宽度'), bounds)))
    if chosen['friction_terms'] == 1:
        lines.append('只支持共用等效库仑项；黏性和宽度固定为 0，不代表物理量为零。不能由本结果确定零速过渡带。')
    if np.mean(np.abs(data[active, 2] - data[active, 5]) <= 0.2*np.abs(data[active, 5])) < 0.5:
        lines.append('速度跟踪较差，拟合仅供试调。使用实测速度辨识，不等价于按参考速度前馈的实机效果。')
    if chosen['cv'] > 0.15 * _rmse(_observations(pairs)[:, 2]):
        lines.append('验证误差超过力矩 RMS 的 15%，不建议直接使用拟合参数。')
    else:
        lines.append('等效模型参数（未写入固件，宽度为 0 时固件使用符号函数）：')
        names = ('AXIS_GRAVITY', 'GRAVITY_OFFSET', 'FRICTION_COULOMB_POS', 'FRICTION_COULOMB_NEG',
                 'FRICTION_VISCOUS_POS', 'FRICTION_VISCOUS_NEG', 'FRICTION_WIDTH')
        lines.extend(f'#define PITCHUP_{name} {value:.6f}f' for name, value in zip(names, _parameters(chosen)))
    return '\n'.join(lines)


def _plot(recording, pairs, model, output):
    """对比半和与重力曲线，并分别按角度和实测速率展示半差。"""
    try:
        from matplotlib.figure import Figure
    except ImportError:
        print('未安装 matplotlib，跳过绘图。')
        return
    figure = Figure(figsize=(11, 10), layout='constrained')
    tracking, gravity, by_angle, by_speed = figure.subplots(4, 1)
    tracking.plot(recording.time, recording.data[:, 2], linewidth=0.6, label='Measured')
    tracking.plot(recording.time, recording.data[:, 5], linewidth=1, label='Reference')
    tracking.set(xlabel='Time (s)', ylabel='Speed (rad/s)')
    tracking.legend(ncol=2)
    angle = pairs[:, 1]
    order = np.argsort(angle)
    gravity.scatter(angle, pairs[:, 2], c=pairs[:, 8], s=15, label='Half sum')
    gravity.plot(angle[order], pairs[order, 3], '--', color='gray', label='Recorded gravity')
    gravity.plot(angle[order], model['gravity'][order], color='tab:orange', label='Fitted gravity')
    gravity.set(xlabel='Pitch (rad)', ylabel='Gravity (Nm)')
    gravity.legend(ncol=3)
    half_diff = (pairs[:, 6] - pairs[:, 7]) / 2
    for panel, values, label in ((by_angle, angle, 'Pitch (rad)'), (by_speed, (pairs[:, 4]-pairs[:, 5])/2, 'Mean absolute speed (rad/s)')):
        points = panel.scatter(values, half_diff, c=pairs[:, 8], s=18)
        panel.set(xlabel=label, ylabel='Half difference (Nm)')
    figure.colorbar(points, ax=[gravity, by_angle, by_speed], label='CV level')
    for panel in (tracking, gravity, by_angle, by_speed):
        panel.grid(alpha=0.25)
    figure.savefig(output / 'gravity_friction.png', dpi=135)


def run(recording, output=None):
    """输出一份联合报告和双向配对明细，不修改原始录波或固件参数。"""
    pairs, cycle_count = collect_pairs(recording)
    models, chosen = fit_models(pairs)
    report = _report(recording, pairs, cycle_count, models, chosen)
    output = Path(output).expanduser() if output else recording.path.with_name(recording.path.stem + '_gravity_friction')
    output.mkdir(parents=True, exist_ok=True)
    (output / 'report.txt').write_text(recording.summary() + '\n' + report + '\n', encoding='utf-8')
    np.savetxt(output / 'pairs.csv', np.column_stack((pairs, chosen['gravity'], chosen['prediction'])),
               fmt='%.9g', delimiter=',', comments='',
               header='cycle,angle_rad,half_sum_nm,old_nm,up_rad_s,down_rad_s,up_nm,down_nm,level,target_rad_s,'
                      'up_rad,down_rad,fit_gravity_nm,fit_up_nm,fit_down_nm')
    print(report)
    _plot(recording, pairs, chosen, output)
    print(f'报告目录：{output.resolve()}')


if __name__ == '__main__':
    import sys
    if __package__:
        from .main import main
    else:
        from main import main
    sys.exit(main(['06', *sys.argv[1:]]))
