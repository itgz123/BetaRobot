"""Axis Lite 录波分析：python3 main.py 06 /绝对路径/录波.csv，省略参数时交互输入。"""

import argparse
import sys
from pathlib import Path

if __package__:
    from . import actuator, benchmark, common, frequency_response, gravity_friction, inertia, nonlinearity
else:
    import actuator
    import benchmark
    import common
    import frequency_response
    import gravity_friction
    import inertia
    import nonlinearity


def main(argv=None):
    """按阶段调度，仅展示已实现的分析；00 只检查录波，不做模型拟合。"""
    parser = argparse.ArgumentParser(description=__doc__)
    stages = '00 数据检查 | 06/07 重力与摩擦联合辨识 | 08 惯量辨识 | 10 执行器响应 | 11 位置相关扰动 | 22 组合基准测试 | 23 频率响应与裕度'
    parser.add_argument('stage', nargs='?', help=stages)
    parser.add_argument('source', nargs='?', help='CSV 或仅含一个 CSV 的目录')
    parser.add_argument('-o', '--output', type=Path, help='报告输出目录，默认在录波旁新建子目录')
    parser.add_argument('--cv-pairs', type=Path, help='08 可选：同一上 Pitch 的 06/07 配对表 pairs.csv，用于检查位置相关扰动')
    parser.add_argument('--compare', type=Path, help='10 另一振幅的逐频力矩录波，或 22 同轨迹的基线录波')
    parser.add_argument('--width', type=float, help='11：固件 tanh 速度尺度 (rad/s)，默认 0.10，0 表示 sign')
    parser.add_argument('--coordinate', choices=('auto', 'world', 'encoder'), default='auto', help='22 参考坐标，默认从轨迹推断')
    args = parser.parse_args(argv)
    try:
        stage = (args.stage or input(stages + '\n请选择阶段：')).strip().lower()
        check = ('0', '00', 'common')
        joint = ('6', '06', '7', '07', 'gravity_friction', 'gravity', 'friction', '重力', '摩擦')
        moment = ('8', '08', 'inertia', '惯量')
        response = ('10', 'actuator', '执行器', '执行器响应')
        disturbance = ('11', 'nonlinearity', '位置相关扰动', '位置扰动')
        performance = ('22', 'benchmark', '基准测试')
        frequency = ('23', 'frequency_response', 'frf', '频率响应')
        if stage not in check + joint + moment + response + disturbance + performance + frequency:
            raise ValueError('当前支持：' + stages)
        if args.width is not None and stage not in disturbance:
            raise ValueError('--width 仅适用于 11 位置相关扰动。')
        if args.compare and stage not in response + performance:
            raise ValueError('--compare 仅适用于 10 执行器响应或 22 基准测试。')
        if args.cv_pairs and stage not in moment:
            raise ValueError('--cv-pairs 仅适用于 08 惯量辨识。')
        if args.coordinate != 'auto' and stage not in performance:
            raise ValueError('--coordinate 仅适用于 22 基准测试。')
        recording = common.load_recording(args.source or input('录波 CSV 或目录绝对路径：'))
        if stage in frequency:
            frequency_response.run(recording, args.output)
        elif stage in response + performance:
            other = common.load_recording(args.compare) if args.compare else None
            if stage in response:
                actuator.run(recording, args.output, other)
            else:
                benchmark.run(recording, args.output, other, args.coordinate)
        else:
            print(recording.summary())
            if stage in moment:
                inertia.run(recording, args.output, args.cv_pairs)
            elif stage in joint:
                gravity_friction.run(recording, args.output)
            elif stage in disturbance:
                nonlinearity.run(recording, args.output, 0.10 if args.width is None else args.width)
    except (ValueError, OSError, EOFError) as error:
        print(f'分析失败：{error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
