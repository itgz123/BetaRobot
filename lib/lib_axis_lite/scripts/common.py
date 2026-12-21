"""各阶段共用的 VOFA 录波读取、协议校验和数据质量统计。"""

import csv
import math
from collections import Counter
from dataclasses import dataclass
from collections.abc import Iterator
from pathlib import Path
from statistics import mean


AXES = {1: "上 Pitch", 2: "Yaw", 3: "下 Pitch"}
STATES = ("空闲", "等待", "运行", "完成", "中止", "触限暂停")
IDLE, DELAY, RUNNING, DONE, ABORTED, LIMITED = range(len(STATES))
SEQ_MOD = 1 << 24  # I18 以 float 精确传输的 24 位循环序号。
MAX_AGE_US = 10_000  # 与 app 的 GIMBAL_TEST_MAX_AGE_US 一致。


@dataclass(frozen=True)
class Frame:
    """一帧实验数据，通道编号与 app_gimbal.c 的 RecordAxis 一致。"""

    channels: tuple[float, ...]  # 保留 I0～I19，供不同阶段提取特有信号。
    time_us: int  # I0：发送时刻，非 CAN 采样时刻。
    sequence: int  # I18：用于检测无线丢帧和回绕。
    flags: int  # I19：协议、轴、阶段、状态和控制标志。

    @property
    def axis(self) -> int:
        """返回当前记录的轴号。"""
        return (self.flags >> 18) & 3

    @property
    def stage(self) -> int:
        """返回固件阶段号，不根据文件名推测。"""
        return (self.flags >> 13) & 31

    @property
    def status(self) -> int:
        """返回实验状态，包含等待和中止等非运行状态。"""
        return (self.flags >> 10) & 7

    @property
    def mode(self) -> int:
        """I19 的 [4:3] 为控制模式，1 表示直接给力矩。"""
        return (self.flags >> 3) & 3

    @property
    def saturated(self) -> bool:
        """本拍最终力矩是否被限幅。"""
        return bool(self.flags & 4)

    @property
    def usable(self) -> bool:
        """安全状态正常、控制样本有效、DM 已使能且 CAN 反馈新鲜。"""
        safety = (self.flags >> 5) & 3
        valid = bool(self.flags & 2)
        enabled = bool(self.flags & 1)
        return safety == 0 and valid and enabled and 0 <= self.channels[17] < MAX_AGE_US


def state_segments(frames: list[Frame]) -> Iterator[tuple[int, int, int]]:
    """按 I19 状态切段，依次返回状态、首帧下标、结束下标（不含）。"""
    start = 0
    while start < len(frames):
        status = frames[start].status
        stop = start + 1
        while stop < len(frames) and frames[stop].status == status:
            stop += 1
        yield status, start, stop
        start = stop


def tracking_runs(frames: list[Frame], mode: int) -> Iterator[tuple[list[Frame], bool]]:
    """逐段报告 06/07 跟踪表现及退出时的反馈；触限、失能前后的运行段不拼接。"""
    origin = frames[0].time_us
    for status, start, stop in state_segments(frames):
        if status != RUNNING:
            continue
        after = frames[stop] if stop < len(frames) else None
        complete = start > 0 and frames[start - 1].status == DELAY and after is not None and after.status == DONE
        begin = (frames[start].time_us - origin) / 1e6
        end = ((after or frames[stop - 1]).time_us - origin) / 1e6
        print(f"运行 {begin:.3f}–{end:.3f} s → {STATES[after.status] if after else '录波结束'}")
        if after and after.status == IDLE:
            print(f"  返回空闲：安全状态 {(after.flags >> 5) & 3}，I16 {after.channels[16]:+.3f} rad/s，"
                  f"CAN 年龄 {after.channels[17]:.0f} µs")
        run = [frame for frame in frames[start:stop] if frame.usable and frame.mode == mode and not frame.saturated]
        if not run:
            print("  无有效且未饱和的闭环样本。")
            continue
        error = math.sqrt(mean((frame.channels[5] - frame.channels[2]) ** 2 for frame in run))
        peaks = [max(abs(frame.channels[index]) for frame in run) for index in (5, 2, 10)]
        print(f"  使用 {len(run)}/{stop-start} 帧，轨迹/实测速度峰值 {peaks[0]:.3f}/{peaks[1]:.3f} rad/s，"
              f"速度 RMSE {error:.4f} rad/s，反馈力矩峰值 {peaks[2]:.3f} Nm")
        yield run, complete


def resolve_csv(location: str, stage_name: str) -> Path:
    """接受 CSV 绝对路径或录波目录；多文件时不猜测哪次实验最新。"""
    path = Path(location.strip().strip("\"'"))
    if not path.is_absolute():
        raise ValueError("请输入 CSV 文件或录波目录的绝对路径。")
    if path.is_dir():
        named = path / f"AXIS_LITE_STAGE_{stage_name}.csv"
        if named.is_file():
            return named
        files = [item for item in path.iterdir() if item.is_file() and item.suffix.lower() == ".csv"]
        if len(files) != 1:
            raise ValueError(f"目录中有 {len(files)} 个 CSV，未找到 {named.name}，请指定文件。")
        path = files[0]
    if not path.is_file() or path.suffix.lower() != ".csv":
        raise ValueError(f"不是可用的 CSV 文件：{path}")
    return path


def parse_frame(row: list[str]) -> Frame:
    """过滤错位、非有限数、异常量级及不符合 0xB 实验协议的帧。"""
    if len(row) != 20:
        raise ValueError("列数错误")
    values = tuple(map(float, row))
    if not all(map(math.isfinite, values)) or any(abs(value) > 1e6 for value in values[1:17]):
        raise ValueError("数值异常")
    if not all(values[index].is_integer() for index in (0, 18, 19)):
        raise ValueError("时间、序号或状态字损坏")
    frame = Frame(values, int(values[0]), int(values[18]), int(values[19]))
    if frame.time_us < 0 or not 0 <= frame.sequence < SEQ_MOD or frame.flags >> 20 != 0xB:
        raise ValueError("无效时间、序号或协议")
    if frame.axis not in AXES or frame.status >= len(STATES) or not 1 <= frame.stage <= 18:
        raise ValueError("状态字异常")
    return frame


def load_recording(path: Path, stage: int) -> list[Frame]:
    """按采集顺序读取单轴单阶段实验；跳过坏行和重复帧，不拼接重启前后的数据。"""
    frames = []
    bad = duplicates = lost = 0
    with path.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.reader(source)
        if next(reader, None) != [f"I{index}" for index in range(20)]:
            raise ValueError("表头应为 I0,I1,…,I19，请导出 VOFA 实验 CSV。")
        for row in reader:
            try:
                frame = parse_frame(row)
            except ValueError:
                bad += 1
                continue
            if frame.stage != stage:
                raise ValueError(f"第 {reader.line_num} 行 I19 为阶段 {frame.stage:02}，所选为 {stage:02}。")
            if frames:
                previous = frames[-1]
                if frame.axis != previous.axis:
                    raise ValueError(f"第 {reader.line_num} 行轴号改变，请按轴拆分录波。")
                step = (frame.sequence - previous.sequence) % SEQ_MOD
                if step == 0 and frame.time_us == previous.time_us:
                    duplicates += 1
                    continue
                if not 0 < step < SEQ_MOD // 2 or frame.time_us <= previous.time_us:
                    raise ValueError(f"第 {reader.line_num} 行时间或序号倒退，可能重启或乱序，请分段检查。")
                lost += step - 1
            frames.append(frame)
    if len(frames) < 2:
        raise ValueError(f"有效帧不足（坏帧 {bad}），请检查是否为 0xB 实验协议。")

    duration = (frames[-1].time_us - frames[0].time_us) / 1e6
    expected = len(frames) + lost
    states = Counter(status for status, _, _ in state_segments(frames))
    ages = [frame.channels[17] for frame in frames]
    oldest = f"{max(ages):.0f} µs" if max(ages) >= 0 else "无反馈"
    stale = sum(not 0 <= age < MAX_AGE_US for age in ages)
    print(f"{AXES[frames[0].axis]} | 阶段 {stage:02} | {duration:.3f} s | 序号估算 {(expected - 1) / duration:.1f} Hz")
    print(f"有效帧 {len(frames)}，坏帧 {bad}，重复 {duplicates}，序号缺帧 {lost} ({lost / expected:.2%})")
    print(f"CAN 最大年龄 {oldest}，过期/无时间戳 {stale} 帧，"
          f"饱和 {sum(frame.saturated for frame in frames)} 帧")
    print("状态段：" + "，".join(f"{name} {states[index]}" for index, name in enumerate(STATES)))
    return frames
