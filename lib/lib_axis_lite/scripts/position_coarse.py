"""07：检查位置、速度串级跟踪和往返端点的位置保持。"""

import math
from statistics import mean

from common import Frame, tracking_runs


STAGE = 7
NAME = "POSITION_COARSE"
TITLE = "基础位置环"


def position_error(frame: Frame) -> float:
    """以度表示参考减实测，Yaw 跨圈时按最短角差计算。"""
    error = frame.channels[4] - frame.channels[1]
    return math.degrees(math.remainder(error, math.tau) if frame.axis == 2 else error)


def analyze(frames: list[Frame]) -> int:
    """分开统计全程位置误差和零速零加速度停留段，不把 DONE 的纯重力输出计入。"""
    complete = 0
    for run, finished in tracking_runs(frames, mode=3):
        complete += finished
        errors = [position_error(frame) for frame in run]
        rms = math.sqrt(mean(error ** 2 for error in errors))
        print(f"  位置 RMSE {rms:.3f}°，最大绝对误差 {max(map(abs, errors)):.3f}°")
        hold = [frame for frame in run if frame.channels[5] == 0 and frame.channels[6] == 0]
        if hold:
            print(f"  停留 {len(hold)} 帧：平均绝对误差 {mean(abs(position_error(frame)) for frame in hold):.3f}°，"
                  f"速度 RMS {math.sqrt(mean(frame.channels[2] ** 2 for frame in hold)):.4f} rad/s")
    print(f"完整等待→运行→完成：{complete} 轮。速度误差相对轨迹 I5，不含位置环修正。")
    return complete
