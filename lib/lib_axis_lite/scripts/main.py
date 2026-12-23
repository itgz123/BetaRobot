"""Axis Lite 录波分析：python3 main.py 06 /绝对路径/录波.csv，省略参数时交互输入。"""

import argparse
import sys
from pathlib import Path

if __package__:
    from . import actuator, common, gravity_friction, inertia, nonlinearity
else:
    import actuator
    import common
    import gravity_friction
    import inertia
    import nonlinearity


def main(argv=None):
    """按阶段调度，仅展示已实现的分析；00 只检查录波，不做模型拟合。"""
    parser = argparse.ArgumentParser(description=__doc__)
    stages = '00 数据检查 | 06/07 重力与摩擦联合辨识 | 08 惯量辨识 | 10 执行器响应 | 11 位置相关扰动'
    parser.add_argument('stage', nargs='?', help=stages)
    parser.add_argument('source', nargs='?', help='CSV 或仅含一个 CSV 的目录')
    parser.add_argument('-o', '--output', type=Path, help='报告输出目录，默认在录波旁新建子目录')
    parser.add_argument('--cv-pairs', type=Path, help='08 可选：同一上 Pitch 的 06/07 配对表 pairs.csv，用于检查位置相关扰动')
    parser.add_argument('--compare', type=Path, help='10 可选：同一轴另一振幅的逐频力矩录波，分别辨识并联合拟合')
    parser.add_argument('--width', type=float, help='11：固件 tanh 速度尺度 (rad/s)，默认 0.10，0 表示 sign')
    args = parser.parse_args(argv)
    try:
        stage = (args.stage or input(stages + '\n请选择阶段：')).strip().lower()
        check = ('0', '00', 'common')
        joint = ('6', '06', '7', '07', 'gravity_friction', 'gravity', 'friction', '重力', '摩擦')
        moment = ('8', '08', 'inertia', '惯量')
        response = ('10', 'actuator', '执行器', '执行器响应')
        disturbance = ('11', 'nonlinearity', '位置相关扰动', '位置扰动')
        if stage not in check + joint + moment + response + disturbance:
            raise ValueError('当前支持：' + stages)
        if args.width is not None and stage not in disturbance:
            raise ValueError('--width 仅适用于 11 位置相关扰动。')
        if args.compare and stage not in response:
            raise ValueError('--compare 仅适用于 10 执行器响应。')
        if args.cv_pairs and stage not in moment:
            raise ValueError('--cv-pairs 仅适用于 08 惯量辨识。')
        recording = common.load_recording(args.source or input('录波 CSV 或目录绝对路径：'))
        if stage in response:
            other = common.load_recording(args.compare) if args.compare else None
            actuator.run(recording, args.output, other)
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
