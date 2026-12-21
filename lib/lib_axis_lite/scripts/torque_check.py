"""固件 02 TORQUE_CHECK：比较最终力矩命令与控制坐标下的运动方向。"""

import math
from itertools import pairwise
from statistics import median

from common import ABORTED, DELAY, DONE, LIMITED, RUNNING, Frame, state_segments


STAGE = 2
NAME = "TORQUE_CHECK"
TITLE = "力矩判向"
BASELINE_US = 100_000  # 脉冲前取最近 100 ms 零力矩作为静止基线。
MAX_GAP_US = 10_000  # 500 Hz 录波允许少量缺帧，不跨大段失联分析。
MIN_ANGLE = 0.001  # rad，避免把静止抖动当作运动。
MIN_SPEED = 0.03  # rad/s，约为当前 DM 速度量化步长的两倍。
MIN_TORQUE = 0.015  # Nm，约为当前 DM 力矩量化步长的三倍。
DIRECTIONS = {1: "一致", -1: "相反", 0: "无法判定"}


def response(before: list[float], after: list[float], floor: float) -> tuple[float, float]:
    """返回中位数变化和判定门槛；以基线绝对中位差估计噪声，门槛不低于量化下限。"""
    center = median(before)
    sigma = 1.4826 * median(abs(value - center) for value in before)
    return median(after) - center, max(floor, 5 * sigma)


def compare(command: float, change: float, threshold: float) -> int:
    """变化小于门槛时不判向，否则按有符号命令判断同向或反向。"""
    if abs(change) < threshold:
        return 0
    return 1 if command * change > 0 else -1


def check_pulse(baseline: list[Frame], pulse: list[Frame]) -> tuple[int, str]:
    """检查一次零给定基线和非零脉冲，返回机械方向及判据，不使用断力后的反馈。"""
    if len(pulse) < 6:
        return 0, "脉冲不足 6 帧"
    if len(baseline) < 10 or baseline[-1].time_us - baseline[0].time_us < BASELINE_US / 2:
        return 0, "缺少至少 50 ms 的脉冲前零力矩基线"
    window = baseline + pulse
    if any(right.time_us - left.time_us > MAX_GAP_US for left, right in pairwise(window)):
        return 0, "基线或脉冲有超过 10 ms 的数据断档"
    if any(not frame.usable or frame.mode != 1 for frame in window):
        return 0, "非力矩模式、样本无效、未使能、安全状态异常或 CAN 反馈过期"
    if any(frame.saturated for frame in window):
        return 0, "出现力矩饱和"
    if any(frame.channels[13] or frame.channels[14] for frame in baseline):
        return 0, "基线不是零力矩"
    command = median(frame.channels[13] for frame in pulse)
    if any(frame.channels[13] * command <= 0 or not frame.channels[14] for frame in pulse):
        return 0, "I13 命令或 I14 注入缺失，或脉冲中途换向"

    speeds = [frame.channels[2] for frame in baseline]
    if abs(median(speeds)) > MIN_SPEED or abs(median(speeds[-5:]) - median(speeds[:5])) > MIN_SPEED:
        return 0, "脉冲前已在运动，无法排除原有运动趋势"

    # 短脉冲相对起点取最短角差，避免 Yaw 跨 ±π 时误判。用末尾数帧避免单点尖峰。
    origin = pulse[0].channels[1]
    angles = [math.remainder(frame.channels[1] - origin, math.tau) for frame in window]
    tail = min(5, len(pulse) // 2)
    angle, angle_limit = response(angles[:len(baseline)], angles[-tail:], MIN_ANGLE)
    latter = pulse[len(pulse) // 2:]
    speed, speed_limit = response(speeds, [frame.channels[2] for frame in latter], MIN_SPEED)
    torque, torque_limit = response([frame.channels[3] for frame in baseline],
                                    [frame.channels[3] for frame in latter], MIN_TORQUE)
    angle_dir = compare(command, angle, angle_limit)
    speed_dir = compare(command, speed, speed_limit)
    torque_dir = compare(command, torque, torque_limit)
    details = (f"Δ角度 {math.degrees(angle):+.3f}°，Δ速度 {speed:+.3f} rad/s，"
               f"Δ反馈力矩 {torque:+.3f} Nm（I3 判向：{DIRECTIONS[torque_dir]}）")
    if not angle_dir or not speed_dir:
        return 0, details + "；角度或速度响应不足"
    if angle_dir != speed_dir:
        return 0, details + "；角度与速度方向冲突"
    return speed_dir, details


def report_pulse(frames: list[Frame], first: int, stop: int, number: int) -> int:
    """截取 [first, stop) 前的连续基线，打印脉冲时刻、持续时间和响应。"""
    pulse = frames[first:stop]
    left = first
    while left and frames[left - 1].status in (DELAY, RUNNING):
        if pulse[0].time_us - frames[left - 1].time_us > BASELINE_US:
            break
        left -= 1
    direction, reason = check_pulse(frames[left:first], pulse)
    time = (pulse[0].time_us - frames[0].time_us) / 1e6
    command = median(frame.channels[13] for frame in pulse)
    if stop < len(frames) and frames[stop].time_us - pulse[-1].time_us <= MAX_GAP_US:
        width = f"约 {(frames[stop].time_us - pulse[0].time_us) / 1000:.1f} ms"
    else:
        width = f"至少 {(pulse[-1].time_us - pulse[0].time_us) / 1000:.1f} ms（结尾缺失）"
    print(f"脉冲 {number} | {time:.3f} s | I13 {command:+.3f} Nm | {width} | {len(pulse)} 帧")
    print(f"  {DIRECTIONS[direction]}：{reason}")
    return direction


def analyze(frames: list[Frame]) -> int:
    """逐次分析 RUNNING 中的单脉冲，分别报告方向、重复性及是否完整结束。"""
    results = []
    for status, start, end in state_segments(frames):
        if status == ABORTED:
            print(f"警告：实验中止，首帧 I2 = {frames[start].channels[2]:+.6f} rad/s，I19 未记录具体原因。")
        if status != RUNNING:
            continue
        if start and frames[start - 1].status == LIMITED:
            print("解除限位后直接出力，缺少连续等待基线，不作为独立脉冲判向。")
            continue
        active = [index for index in range(start, end) if frames[index].channels[13] or frames[index].channels[14]]
        if not active:
            print("运行段未见非零 I13 命令或 I14 注入。")
            continue
        results.append(report_pulse(frames, active[0], active[-1] + 1, len(results) + 1))
        if end < len(frames) and frames[end].status == LIMITED:
            print("警告：脉冲因触限暂停，仅分析暂停前的响应。")
        elif end == len(frames) or frames[end].status not in (ABORTED, DONE):
            print("警告：该运行段未记录到完成或中止状态。")

    valid = [result for result in results if result]
    if not valid:
        print("结论：无法判定，没有足够的有效脉冲响应。")
        return 0
    if len(set(valid)) > 1:
        print("结论：无法判定，不同脉冲的运动方向相互冲突。")
        return 0
    quality = "多次判向结果相同" if len(valid) > 1 else "仅一次有效，未验证重复性"
    print(f"结论：力矩命令与运动反馈方向{DIRECTIONS[valid[0]]}。可判向 {len(valid)}/{len(results)}，{quality}。")
    return valid[0]
