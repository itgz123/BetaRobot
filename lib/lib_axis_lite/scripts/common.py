"""Axis Lite 24 列 JustFloat 录波：校验、按控制拍对时及有效区间划分。"""

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np


COUNTER_MOD = 1 << 24


def fundamental(phase, values):
    """按实际采样相位拟合直流和前三次谐波，返回基波复幅值，允许不等间隔采样。"""
    harmonics = phase[:, None] * np.arange(1, 4)
    matrix = np.column_stack((np.ones(len(phase)), np.cos(harmonics), np.sin(harmonics)))
    coefficients = np.linalg.lstsq(matrix, values, rcond=None)[0]
    return coefficients[1] - 1j * coefficients[4]


def resolve_csv(source):
    """目录只接受唯一的 CSV，避免在多次试验之间静默选错文件。"""
    path = Path(source.strip().strip('"\'') if isinstance(source, str) else source).expanduser().resolve()
    if path.is_dir():
        files = sorted(item for item in path.iterdir() if item.is_file() and item.suffix.lower() == '.csv')
        if len(files) != 1:
            raise ValueError(f'{path} 下有 {len(files)} 个 CSV，请指定单个录波文件。')
        path = files[0]
    if not path.is_file() or path.suffix.lower() != '.csv':
        raise ValueError(f'找不到 CSV：{path}')
    return path


@dataclass
class Recording:
    """通道矩阵保留原列号；三个时间轴共用首个命令时刻为零点，单位均为秒。"""

    path: Path
    data: np.ndarray
    time: np.ndarray
    motor_time: np.ndarray
    imu_time: np.ndarray
    sequence: np.ndarray
    fresh: np.ndarray
    quality: dict

    def bits(self, shift, width=1):
        """按数值将 CH23 转为整数，再从最低位 0 开始解码。"""
        return (self.data[:, 23].astype(np.int64) >> shift) & ((1 << width) - 1)

    @property
    def active(self):
        """直立、安全正常、已结束等待且 DM 使能；反馈新鲜度另由 fresh 标识。"""
        return (self.bits(12, 3) == 2) & (self.bits(15, 2) == 0) & (self.bits(17) == 1) & (self.bits(18, 4) == 1)

    @property
    def saturated(self):
        """比较 App 最终限幅前后的电机命令，不代表控制器内部积分是否限幅。"""
        return np.abs(self.data[:, 13] - self.data[:, 16]) > 1e-6

    def intervals(self, mask, max_gap_s=0.02):
        """返回连续区间的切片。遇到模式切换、重新使能或长缺口时不跨段拼接。"""
        indices = np.flatnonzero(mask)
        if not indices.size:
            return []
        selected = self.data[indices]
        split = ((np.diff(indices) != 1) | (np.diff(self.time[indices]) > max_gap_s)
                 | (np.diff(selected[:, 23]) != 0) | (np.diff(selected[:, 15]) < -1e-5))
        return [slice(group[0], group[-1] + 1) for group in np.split(indices, np.flatnonzero(split) + 1)]

    def summary(self):
        """汇总串口、控制周期和传感器反馈质量，供各个辨识报告复用。"""
        stats = self.quality
        usable = self.active & self.fresh
        return '\n'.join([
            f'文件：{self.path}',
            f'读取 {stats["rows"]} 帧，保留 {len(self.data)} 帧，错帧 {stats["bad"]}，重复帧 {stats["duplicates"]}，'
            f'缺失控制拍 {stats["missing"]}（{stats["loss"]:.3%}）',
            f'时长 {self.time[-1]:.3f} s，控制周期中位数 {stats["period_us"]:.0f} μs，最大帧间隔 {np.diff(self.time).max()*1000:.2f} ms',
            f'电机/IMU 过期或重复 {stats["motor_bad"]}/{stats["imu_bad"]} 帧，运行且反馈有效 {usable.sum()} 帧，'
            f'其中最终限幅 {np.count_nonzero(usable & self.saturated)} 帧',
        ])


def _read_rows(path):
    """接受 VOFA 的 I0～I23、CH0～CH23 或无标题数据；损坏行只计数、不补零。"""
    records = []
    count = 0
    with path.open(encoding='utf-8-sig', newline='') as stream:
        for row in csv.reader(stream):
            if not row:
                continue
            if count == 0 and row[0].strip().upper() in ('I0', 'CH0'):
                header = [name.strip().upper() for name in row]
                if not any(header == [f'{prefix}{index}' for index in range(24)] for prefix in ('I', 'CH')):
                    raise ValueError('需要按原始顺序导出的 CH0～23 共 24 列，不支持旧协议或缺列。')
                continue
            count += 1
            if len(row) == 24:
                try:
                    records.append([float(value) for value in row])
                except ValueError:
                    continue
    if not records:
        raise ValueError('未找到 24 列数值帧。')
    return np.asarray(records), count


def load_recording(source):
    """用 CH0 锚定 CH21 的回绕次数，以 CH22 统计缺拍；不对缺拍或重复反馈插值。"""
    path = resolve_csv(source)
    raw, count = _read_rows(path)
    counters = raw[:, 21:24]
    valid = np.isfinite(raw).all(axis=1) & (raw != -999999).all(axis=1) & (raw[:, 0] >= 0)
    valid &= ((counters >= 0) & (counters < COUNTER_MOD) & (counters == np.floor(counters))).all(axis=1)
    data = raw[valid]
    status = data[:, 23].astype(np.int64)
    valid = ((status >> 23 == 1) & ((status >> 4 & 15) <= 10) & ((status >> 8 & 7) <= 5)
             & ((status >> 12 & 7) <= 4) & ((status >> 15 & 3) <= 2))
    command = data[:, 21] + np.rint((data[:, 0] - data[:, 21]) / COUNTER_MOD) * COUNTER_MOD
    valid &= (np.abs(command - data[:, 0]) <= 2000) & (data[:, 15] >= 0)
    data, command = data[valid], command[valid]
    if len(data) < 2:
        raise ValueError('有效帧不足，请检查 CH21～23 和录波协议。')
    duplicate = np.r_[False, (np.diff(data[:, 22]) == 0) & (np.diff(command) == 0)]
    data, command = data[~duplicate], command[~duplicate]
    # 仅丢弃前后两拍彼此连续、唯独中间一帧序号或时间明显错位的孤立坏帧。
    if len(data) >= 3:
        delta = np.diff(command)
        step = np.diff(data[:, 22]) % COUNTER_MOD
        typical = np.median(delta)
        neighbors = ((step[:-1] + step[1:]) % COUNTER_MOD == 2) & (np.abs(delta[:-1] + delta[1:] - 2*typical) < typical/2)
        broken = (step[:-1] != 1) | (delta[:-1] <= 0) | (delta[1:] <= 0)
        keep = np.r_[True, ~(neighbors & broken), True]
        data, command = data[keep], command[keep]
    if len(data) < 2:
        raise ValueError('去重后不足两帧。')
    steps = np.diff(data[:, 22].astype(np.int64)) % COUNTER_MOD
    elapsed = np.diff(command)
    if np.any((elapsed <= 0) | (steps == 0) | (steps > COUNTER_MOD // 2)):
        raise ValueError('命令时间或序号倒退，可能发生重启、错序或拼接，请按单次上电分开导出。')
    period = np.median(elapsed / steps)
    if np.any(steps > 2 + 2 * elapsed / period):
        raise ValueError('CH22 序号跳变与实际时间不符，请检查错帧。')
    sequence = np.r_[0, np.cumsum(steps)] + int(data[0, 22])
    relative = command - command[0]
    ages = data[:, 19:21]
    sensors = relative[:, None] - ages
    fresh = (ages >= 0) & (ages <= 2 * period)
    fresh[1:] &= np.diff(sensors, axis=0) > 0
    sensors[ages < 0] = np.nan
    missing = int(np.sum(steps - 1))
    quality = dict(rows=count, bad=count-len(data)-int(duplicate.sum()), duplicates=int(duplicate.sum()),
                   missing=missing, loss=missing/(len(data)+missing), period_us=period,
                   motor_bad=int((~fresh[:, 0]).sum()), imu_bad=int((~fresh[:, 1]).sum()))
    return Recording(path, data, relative * 1e-6, sensors[:, 0] * 1e-6, sensors[:, 1] * 1e-6,
                     sequence, fresh.all(axis=1), quality)


def axis_profile(record):
    """同一录波的轴、控制配置与激励应保持一致。轴号只用于检查，不能推断坐标。"""
    flags = np.unique(record.data[record.active, 23].astype(int))
    if len(flags) != 1:
        raise ValueError("未找到运行帧，或包含多种轴/控制配置，请分开导出。")
    return int(flags[0] >> 11 & 1), int(flags[0] >> 4 & 15), int(flags[0])


def marker_segments(record):
    """按参考时间、使能状态和 CH14 分段，禁止跨失能或长缺口拼接。"""
    for section in record.intervals(record.active):
        ids = np.arange(section.start, section.stop)
        yield np.split(ids, np.flatnonzero(np.diff(record.data[ids, 14])) + 1)


def steady_sine(record, ids, freq):
    """舍去首周期，取剩下的整周期。每周期至少 8 点以区分前三次谐波。"""
    t = record.data[ids, 15]
    dt = record.quality["period_us"] * 1e-6
    if freq <= 0 or freq * dt > 1 / 8 or len(ids) < 16:
        return None
    turns = (t - t[0]) * freq
    n = int(np.floor(turns[-1] + 2 * dt * freq + 1e-6))
    if n < 2:
        return None
    part = ids[(turns >= 1) & (turns < n)]
    if len(part) < 0.9 * (n - 1) / (freq * dt) or record.fresh[part].mean() < 0.9:
        return None
    return part, n - 1
