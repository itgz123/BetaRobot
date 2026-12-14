#!/usr/bin/env python3
"""BMI088 标定脚本：解析 VOFA+ CSV → 陀螺零偏/温漂 → 打印可粘贴的 C 代码

配合 drvlib_bmi088_kalman_eskf 的 `vofa_enable = 1` 使用：模块每帧把传感器系
陀螺/加速度、温度、本帧生效零偏写进 VOFA 通道并自己发帧，VOFA+ 存成 CSV 就是
本脚本的输入。

固件里 app 的控制 VOFA 常发（CH1~CH25），ESKF 的标定块由 `APP_IMU_VOFA_ENABLE`
控制写到 `APP_IMU_VOFA_BASE_CH` 开始的位置（默认 base=26：CH26~CH44）。
app 只需要把 `APP_IMU_VOFA_ENABLE` 置 1。脚本默认按 base=26 解析；
旧的 25 通道标定数据用 `--base 1`。

以下 CH 都是 ESKF 块内偏移；CSV 绝对通道 = base + 偏移 - 1：
    CH1-3  euler roll/pitch/yaw (rad)      CH11   yaw_rate (rad/s)
    CH4-6  gyro x/y/z (rad/s)  ← 已修正     CH12   温度 (℃)，未采到为 nan
    CH7-9  acc x/y/z (m/s²)    ← 已修正     CH13-15 本帧生效零偏 (rad/s)
    CH10   dt (ms)，0 = 无新陀螺样本        CH16-19 四元数 w/x/y/z（ESKF 必填）
CSV 第 0 列 I0 是 DWT 时间戳 (us)，第 n 列即 CHn。

⚠ CH4-6 是**已扣掉当前标定值**的角速度，所以录到的均值是**残差**，不是绝对零偏：
    总零偏 = 当前生效零偏(CH13-15) + 残差(CH4-6)
  首次标定时当前标定为 0，等价于直接取 CH4-6 均值；以后更新零偏时不能用旧的
  CH13-15 常量，必须逐样本相加（尤其已有温漂系数时 CH13-15 会随温度变化）。

温漂：温度跨度 ≥ 3℃ 时自动拟合 bias_tempco（rad/s/℃）并同时输出 temp_ref；
跨度不够则 tempco 置 0，只更新参考温度下的零偏（首次常温标定这样即可）。

用法：
    python3 bmi088_calib.py static.csv              # 全段，打印 LibImuCalib_s
    python3 bmi088_calib.py static.csv --skip 20    # 丢掉上电头 20s（热漂）
    python3 bmi088_calib.py static.csv --tail 60    # 只用最后 60s
    python3 bmi088_calib.py static.csv --no-tempco  # 不拟合温漂
    python3 bmi088_calib.py static.csv --csv-resid  # 输出消掉零偏后的 csv
"""

import argparse
import csv
import sys

import numpy as np

# 文件列号 = 通道号（第 0 列是 I0 时间戳），这里给的是 (起, 止) 闭区间
CH = {
    "euler": (1, 3),
    "gyro": (4, 6),
    "acc": (7, 9),
    "yaw_rate": 11,
    "temp": 12,
    "bias": (13, 15),
    "quat": (16, 19),
}
MIN_COLS = 16  # 到 CH15 才有"生效零偏"列，残差法需要它
BASE_CH = 26  # ESKF 块 CH1 对应的 CSV 通道号；新底盘帧 26，旧 25 通道数据 1
FREQ_NOMINAL = 500.0  # 云台任务 2ms
OUTLIER_SIGMA = 5.0  # 静止段筛选：|x - 中位| > 5σ_MAD 的点剔除（防手碰/台面被撞）


def load(path):
    """读 VOFA+ CSV，丢掉记录损坏的行（字段数不对/缺时间戳/天文数字）。

    VOFA+ 在串口丢字节时偶尔会把两帧拼在一起：表现为某行少一列时间戳（第一列
    变成通道值）或出现 1e30 量级的垃圾。这种行不丢会把均值和布局自检都带崩。
    时间戳按常见上电后 DWT 微秒值（>1s）筛选；若日志从 <1s 开始，把 1e6 调小。
    """
    with open(path, encoding="utf-8") as f:
        rows = list(csv.reader(f))
    if not rows:
        sys.exit(f"{path}: 空文件")
    ncol = len(rows[0])
    out = []
    dropped = 0
    for r in rows[1:]:
        try:
            v = [float(x) for x in r]
        except ValueError:
            dropped += 1
            continue
        if len(v) != ncol or not (1e6 < v[0] < 1e13) or any(abs(x) > 1e6 for x in v[1:]):
            dropped += 1
            continue
        out.append(v)
    if not out:
        sys.exit(f"{path}: 没有有效数据行（全部被当作损坏行丢弃），检查 CSV 格式")
    return np.asarray(out), dropped


def pick(d, name):
    """按 ESKF 块内偏移取列，返回 (N, k) 数组；通道不存在返回 None"""
    base = BASE_CH
    ch = CH[name]
    if isinstance(ch, int):
        idx = base - 1 + ch
        return d[:, idx] if d.shape[1] > idx else None
    lo, hi = ch
    lo = base - 1 + lo
    hi = base - 1 + hi
    if d.shape[1] <= hi:
        return None
    return d[:, lo:hi + 1]


def seg_table(t, gy, ac, tp, bin_s, n):
    """分段均值表：每档均值应只跳动白噪声量级；单调漂移 = 热漂/平台在动，该 --skip/--tail"""
    print(f"\n── 分段均值（{bin_s:.0f}s 一档）──")
    print("  时间窗(s)   温度(℃)      gx均值       gy均值       gz均值      |acc|")
    for a in np.arange(0.0, t[-1], bin_s):
        m = (t >= a) & (t < a + bin_s)
        if m.sum() < 100:
            continue
        temp = f"{np.nanmean(tp[m]):5.2f}" if tp is not None and not np.all(np.isnan(tp[m])) else "  nan"
        print(f"  {a:>4.0f}-{a + bin_s:<4.0f}   {temp}   "
              f"{gy[m, 0].mean(): .6f}   {gy[m, 1].mean(): .6f}   {gy[m, 2].mean(): .6f}   "
              f"{np.linalg.norm(ac[m], axis=1).mean():.4f}")


def allan_report(gy, fs):
    """Allan 偏差：白噪声段按 1/√τ 下降；转平/上翘处是 bias instability 地板，
    再往后录也不会更准。没有地板就一直按 1/√T 改善（这时决定"录多久"的是耐心）"""
    print(f"\n── 噪声与 Allan 偏差（采样 {fs:.0f}Hz，Allan 看 gz——它决定 yaw）──")
    for k, name in enumerate("xyz"):
        print(f"  gyro {name}: 单点 σ = {gy[:, k].std():.6f} rad/s = "
              f"{np.rad2deg(gy[:, k].std()):.4f} °/s")
    print("\n  τ(s)   Allan σ(rad/s)   白噪声预期    实测/预期   (段数)")
    floor_tau = None
    for tau in (0.5, 1, 2, 5, 10, 20, 50):
        m = int(tau * fs)
        nseg = len(gy) // m
        if m < 2 or nseg < 20:
            continue
        seg = gy[:nseg * m, 2].reshape(nseg, m).mean(axis=1)
        av = np.sqrt(0.5 * np.var(np.diff(seg), ddof=1))
        pred = gy[:, 2].std() / np.sqrt(m)  # 白噪声下 Allan = σ/√m
        print(f"  {tau:>4.1f}   {av:.3e}      {pred:.3e}    {av / pred:5.2f}    ({nseg})")
        if av / pred > 1.5:
            floor_tau = tau
    if floor_tau:
        print(f"  → 平均约 {floor_tau:.0f}s 之后偏离白噪声：这是零偏不稳定性地板，"
              f"再录更久也不会更准，{floor_tau:.0f}~{2 * floor_tau:.0f}s 是最优录制长度")
    else:
        print("  → 全程白噪声主导（没有地板）：均值精度按 1/√T 改善，录多久都有收益；"
              "但 90~120s 之后收益递减，除非要冲 °/h 以下")
    print("\n  录制时长 → gz 零偏精度（= yaw 漂移率，白噪声模型）：")
    for Trec in (10, 30, 60, 120, 300, 600):
        se = gy[:, 2].std() / np.sqrt(fs * Trec)
        print(f"    {Trec:>4d}s → {np.rad2deg(se) * 3600:6.2f} °/h")


def up_vector(ac, sl):
    """静止段的重力方向（机体系单位向量 = 世界"上"在机体系里的方向）。

    用它把陀螺残差投影成 yaw 漂移率：无论 IMU 正装（u≈+z）还是倒装（u≈−z），
    dot(gyro, u) 都是同一条物理量。"""
    u = ac[sl].mean(axis=0)
    n = np.linalg.norm(u)
    return u / n if n > 0 else np.array([0.0, 0.0, 1.0])


def source_problems(quat, dtm):
    """先判断 CSV 是不是 IMU 模块自己的 VOFA 标定布局（quat + dt）。

    ESKF 模块在 vofa_enable=1 时 CH16-19 是单位四元数、CH10 是 dt(ms)；
    通道号错位/别的固件布局时这两条会对不上。先做这一步，避免继续算出荒唐的
    温度系数再报错。
    """
    p = []
    if quat is not None:
        qn = np.linalg.norm(quat, axis=1)
        if np.mean(qn > 0.5) > 0.5:
            if not (0.8 < np.median(qn) < 1.2 and np.std(qn) < 0.2):
                p.append(f"CH16-19 不是单位四元数（|q| 中位 {np.median(qn):.2f}, σ {np.std(qn):.2f}）"
                         f" → 不是 ESKF 的 VOFA 布局（通道号错位/别的发送者？）")
    if dtm is not None:
        if np.mean((dtm >= 0.0) & (dtm <= 20.0)) < 0.95:
            p.append(f"CH10 dt 有 {100 * np.mean((dtm < 0.0) | (dtm > 20.0)):.1f}% 在 0~20ms 之外"
                     f" → CH10 可能不是 dt（通道号错位/别的布局？）")
        if np.mean((dtm > 0.2) & (dtm < 10.0)) < 0.05:
            p.append(f"CH10 只有 {100 * np.mean((dtm > 0.2) & (dtm < 10.0)):.1f}% 是 0.2~10ms 的有效 dt"
                     f" → 可能不是 dt，或模块没有有效陀螺样本")
    return p


def layout_problems(ac, eu, bias_col, quat, dtm, yaw_rate_meas, expected_yaw_rate, se_z, sl):
    """通道表自检。

    旧固件/其它发送者的录法通道号可能完全不同，那时 CSV 里的 CH13-15 根本
    不是"生效零偏"、CH10 不是 dt、CH16-19 不是四元数。逐通道对不上就会
    **静默算出错的零偏**，所以宁可拒绝输出，也不能让人粘进 app。
    返回问题列表（空 = 布局可信）。"""
    p = []
    acc_n = np.linalg.norm(ac[sl], axis=1).mean()
    if not 9.0 < acc_n < 10.6:
        p.append(f"|acc| 均值 {acc_n:.2f} m/s² 不像 1g → CH7-9 可能不是加速度")
    # 只要求是 ±π 内的欧拉角：倒装时 roll 会收敛到 ≈π，不能按 ±90° 判
    if np.abs(eu[sl]).max() > np.pi + 0.05:
        p.append(f"CH1-3 超出 ±π 量级（max={np.abs(eu[sl]).max():.2f}）→ 可能不是 euler")
    # ESKF 的 VOFA 布局 CH16-19 是单位四元数（全 0 时跳过）；其它发送者的
    # CH16-19 往往不是四元数，范数不是 1，这一条能把它挡下来。
    if quat is not None:
        qn = np.linalg.norm(quat[sl], axis=1)
        if np.mean(qn > 0.5) > 0.5:
            if not (0.8 < np.median(qn) < 1.2 and np.std(qn) < 0.2):
                p.append(f"CH16-19 不是单位四元数（|q| 中位 {np.median(qn):.2f}, σ {np.std(qn):.2f}）"
                         f" → 不是 ESKF 的 VOFA 布局（通道号错位/别的发送者？）")
    # CH10 是模块的陀螺 dt（ms）；别的布局的 CH10 可能是别的量。
    if dtm is not None:
        dtw = dtm[sl]
        if np.mean((dtw >= 0.0) & (dtw <= 20.0)) < 0.95:
            p.append(f"CH10 dt 有 {100 * np.mean((dtw < 0.0) | (dtw > 20.0)):.1f}% 在 0~20ms 之外"
                     f" → CH10 可能不是 dt（通道号错位/别的布局？）")
        if np.mean((dtw > 0.2) & (dtw < 10.0)) < 0.05:
            p.append(f"CH10 只有 {100 * np.mean((dtw > 0.2) & (dtw < 10.0)):.1f}% 是 0.2~10ms 的有效 dt"
                     f" → 可能不是 dt，或模块没有有效陀螺样本")
    if bias_col is not None:
        sd = bias_col[sl].std(axis=0).max()
        # 已有温漂系数时 CH13-15 会随温度变化（典型 < 1e-3 rad/s），阈值放宽到 1e-2；
        # 真正录错布局时这里通常是 PID 量级。
        if sd > 1e-2:
            p.append(f"CH13-15 录制中变化过大（σ={sd:.1e}）→ 不是'生效零偏'列（老固件布局？）")
    # yaw_rate 应当≈残差在重力方向上的投影（yaw 是校正后角速率的纯积分）。
    # 正装时投影=残差 z，倒装时=-残差 z；通道表不对时这条必然对不上。
    if abs(yaw_rate_meas - expected_yaw_rate) > max(0.3 * abs(expected_yaw_rate), 5 * se_z):
        p.append(f"yaw 速率 {yaw_rate_meas:+.2e} 与残差投影 {expected_yaw_rate:+.2e} rad/s 对不上"
                 f" → CH4-6/CH11 对不上号，或录的不是静止段")
    return p


def robust_keep(x):
    """中位数附近 5σ_MAD 之外的点剔除掩码（防手碰/台面被撞的离群点）。"""
    med = np.median(x)
    mad = np.median(np.abs(x - med))
    sigma = 1.4826 * mad if mad > 0 else x.std()
    return np.abs(x - med) <= OUTLIER_SIGMA * sigma if sigma > 0 else np.ones_like(x, bool)


def robust_mean(x):
    """中位数附近 5σ_MAD 之外的点剔除后再求均值。
    返回 (修剪均值, 剔除数, 原始均值)：两个均值差得远说明分布不对称，
    得回去看分段均值表找原因，别默认哪个都对。"""
    keep = robust_keep(x)
    return x[keep].mean(), int((~keep).sum()), x.mean()


def main():
    ap = argparse.ArgumentParser(description="BMI088 静态数据标定（陀螺零偏）")
    ap.add_argument("csv", help="VOFA+ 录的 CSV")
    ap.add_argument("--skip", type=float, default=0.0, help="丢掉开头 N 秒（上电热漂段）")
    ap.add_argument("--tail", type=float, default=0.0, help="只取末尾 N 秒")
    ap.add_argument("--csv-resid", metavar="OUT", help="输出消掉残差后的 csv（核对用）")
    ap.add_argument("--no-tempco", action="store_true", help="不拟合温度系数（只更新参考温度下的零偏）")
    ap.add_argument("--no-allan", action="store_true", help="跳过 Allan/噪声分析")
    ap.add_argument("--bin", type=float, default=10.0, help="分段均值表的档宽 (s)，默认 10")
    ap.add_argument("--base", type=int, default=26, help="ESKF 块 CH1 对应的 CSV 通道号；新底盘帧 26，旧 25 通道数据 1")
    a = ap.parse_args()

    global BASE_CH
    BASE_CH = a.base
    d, dropped_rows = load(a.csv)
    n, ncol = d.shape
    t = d[:, 0] * 1e-6
    t -= t[0]

    gy = pick(d, "gyro")
    ac = pick(d, "acc")
    eu = pick(d, "euler")
    tp = pick(d, "temp")
    quat = pick(d, "quat")
    yaw_rate_col = pick(d, "yaw_rate")
    dtm = d[:, BASE_CH + 9] if ncol > BASE_CH + 9 else None
    if gy is None or ac is None:
        sys.exit("CSV 通道不足：至少需要 ESKF 块 base+0..8（euler/gyro/acc），确认 APP_IMU_VOFA_ENABLE=1 且 base 正确")

    src_probs = source_problems(quat, dtm)
    if src_probs:
        print(f"文件: {a.csv}")
        print("\n⚠ 这不是 IMU 模块的 VOFA 标定布局 —— 拒绝分析：")
        for x in src_probs:
            print(f"   - {x}")
        print("   请把 APP_IMU_VOFA_ENABLE 置 1 后重录（app 控制帧常发，base 默认 26）；"
              "ESKF 标定块会写在同一帧里。")
        sys.exit(2)

    print(f"文件: {a.csv}")
    print(f"数据: {n} 点 / {t[-1]:.1f}s / {ncol - 1} 通道"
          + (f"（丢弃损坏行 {dropped_rows}）" if dropped_rows else ""))

    # ---- 时间戳与采样连续性 ----
    dt_us = np.diff(d[:, 0])
    bad = np.sum(dt_us <= 0)
    print(f"时间戳 dt: 中位 {np.median(dt_us):.0f}us ({1e6 / np.median(dt_us):.1f}Hz)  "
          f"范围 {dt_us.min():.0f}~{dt_us.max():.0f}us  倒走/重复 {bad} 点"
          + ("  ⚠ 有丢帧或 DMA 挤掉，尽量用后面的判据确认数据可用" if bad else ""))
    if ncol > BASE_CH + 9:
        # 块内 CH10 = 模块按陀螺时间戳差分算的 dt：0 表示这一帧没有新样本（不积分的帧）
        dtm = d[:, BASE_CH + 9]
        print(f"模块 dt(块内 CH10): 中位 {np.median(dtm):.3f}ms  范围 {dtm.min():.3f}~{dtm.max():.3f}ms  "
              f"0 值帧 {int(np.sum(dtm == 0))}（{100 * np.sum(dtm == 0) / n:.1f}%，正常）")

    # ---- 全段分段均值：先看有没有热漂/平台在动，再决定要不要 --skip/--tail ----
    seg_table(t, gy, ac, tp, a.bin, n)

    # ---- 选取分析窗口：--skip 从前面丢，--tail 只留末尾，两者取交集 ----
    i0 = int(np.searchsorted(t, a.skip))
    if a.tail > 0:
        i0 = max(i0, int(np.searchsorted(t, t[-1] - a.tail)))
    i1 = n
    if i1 - i0 < 100:
        sys.exit(f"窗口太短（{i1 - i0} 点），检查 --skip/--tail")
    sl = slice(i0, i1)
    print(f"分析窗口: {t[i0]:.1f}~{t[i1 - 1]:.1f}s（{i1 - i0} 点 / {(t[i1 - 1] - t[i0]):.1f}s）")
    if a.skip > 0:
        print("            （已按 --skip 丢掉上电头段；温度没走平前录的数据会污染零偏，"
              "热漂不是零均值噪声、平均不掉）")

    # ---- 静止判定：姿态/加速度不动才谈得上零偏 ----
    acc_n = np.linalg.norm(ac[sl], axis=1)
    u_rest = up_vector(ac, sl)  # 世界"上"在机体系的方向：正装≈+z，倒装≈−z
    print("\n── 静止判定 ──")
    print(f"  euler roll/pitch σ: {eu[sl, 0].std() * 1e3:.2f} / {eu[sl, 1].std() * 1e3:.2f} mrad"
          f"  yaw 变化 {(eu[i1 - 1, 2] - eu[i0, 2]) * 180 / np.pi:+.4f}°")
    if u_rest[2] < -0.9:
        print("  安装: IMU 倒装（静止 acc z≈−g，世界向上 = 机体系 −z）；"
              "roll 在 ≈π 附近、噪声大，不作静止判据")
    else:
        print(f"  安装: 正装（世界向上 ≈ 机体系 {u_rest.round(3)}）")
    print(f"  |acc| {acc_n.mean():.4f} m/s²  (范围 {acc_n.min():.4f}~{acc_n.max():.4f}，"
          f"σ={acc_n.std():.4f})  理论 9.80665")
    for k, name in enumerate("xyz"):
        g = gy[sl, k]
        print(f"  gyro {name}: 中位 {np.median(g): .6f}  σ {g.std():.6f}  "
              f"峰峰 {(g.max() - g.min()):.4f} rad/s ({np.rad2deg(g.max() - g.min()):.2f} °/s)")
    # 倒装或近万向锁时 roll 的 KF 输出噪声很大，不能拿它判"有没有动"；
    # 用加速度计模长 + pitch + 陀螺噪声判静止（地面轻微不平按 0 处理，不影响零偏）。
    moved = (acc_n.std() > 0.05 or eu[sl, 1].std() > 0.01
             or np.max(gy[sl].std(axis=0)) > 0.05)
    print("  判定: " + ("⚠ 有动作/晃动，均值不可信 —— 重录一段真正静止的" if moved
                        else "OK，静止（轻微倾斜不影响陀螺零偏）"))

    # ---- 温度：本次能不能标温漂 ----
    temp_ok = tp is not None and np.any(np.isfinite(tp[sl]))
    if temp_ok:
        tpw = tp[sl]
        valid_t = np.isfinite(tpw)
        T_ref = float(np.mean(tpw[valid_t]))
        span = float(np.nanmax(tpw) - np.nanmin(tpw))
        print(f"\n温度: {np.nanmin(tpw):.2f}~{np.nanmax(tpw):.2f} ℃（有效 "
              f"{int(valid_t.sum())}/{len(tpw)}，均值 {T_ref:.2f}℃）")
        if span < 3.0:
            print(f"  温差只有 {span:.2f}℃：标不出温度系数（需要 30~60min 自热扫温段）；"
                  "tempco 置 0，只标参考温度下的零偏")
        else:
            print(f"  温差 {span:.2f}℃：够做温漂拟合，将自动拟合 bias_tempco")
    else:
        T_ref = 25.0
        span = 0.0
        print("\n温度: 全为 nan（drv 层还没采到有效温度），本次不涉及温漂，tempco 置 0")

    # ---- 残差 → 新零偏 ----
    print("\n── 陀螺零偏 ──")
    bias_col = pick(d, "bias")
    resid = np.zeros(3)
    plain = np.zeros(3)
    dropped = 0
    for k in range(3):
        resid[k], drop, plain[k] = robust_mean(gy[sl, k])
        dropped += drop
    applied = bias_col[sl].mean(axis=0) if bias_col is not None else None
    if applied is None:
        print("  ⚠ CSV 里没有 CH13-15（生效零偏），无法用残差法；"
              "请把 app 里的 .gyro.bias 清零重录，或手工填入已知值")
        applied = np.zeros(3)
    print(f"  已应用零偏 (CH13-15): {applied[0]: .6f} {applied[1]: .6f} {applied[2]: .6f} rad/s")
    print(f"  残差 (CH4-6 静止均值): {resid[0]: .6f} {resid[1]: .6f} {resid[2]: .6f} rad/s"
          f"   (剔除离群点 {dropped} 个)")
    print(f"  未修剪的原均值:        {plain[0]: .6f} {plain[1]: .6f} {plain[2]: .6f} rad/s"
          + ("   ✓ 一致" if np.max(np.abs(plain - resid)) < 2e-5
             else "   ⚠ 与修剪均值差得远 → 数据里有慢漂/不对称，看上面的分段均值表"))
    new = applied + resid
    print(f"  新零偏 = 旧 + 残差:   {new[0]: .6f} {new[1]: .6f} {new[2]: .6f} rad/s")

    # ---- 温漂：总零偏 = 当前生效零偏(CH13-15) + 残差(CH4-6)，逐样本相加 ----
    # 首次标定时 CH13-15=0，等价于直接拟合 CH4-6；以后若当前标定已有 tempco，
    # CH13-15 会随温度变，必须逐样本相加，不能只用均值。
    n_temp_valid = int(np.sum(np.isfinite(tp[sl]))) if temp_ok else 0
    want_tempco = (not a.no_tempco) and temp_ok and (span >= 3.0) and (n_temp_valid >= 100)
    bias_ref = np.zeros(3)
    tempco = np.zeros(3)
    fit_rms = np.zeros(3)
    print("\n── 零偏温漂（bias_tempco）──")
    for k in range(3):
        applied_k = bias_col[sl, k] if bias_col is not None else 0.0
        y = gy[sl, k] + applied_k
        keep = robust_keep(y)
        if want_tempco:
            T = tp[sl][keep]
            valid = np.isfinite(T)
            T = T[valid]
            yk = y[keep][valid]
            if len(T) < 100:
                bias_ref[k] = y[keep].mean() if keep.sum() else y.mean()
                fit_rms[k] = y[keep].std() if keep.sum() else y.std()
                print(f"  gyro {k}: 有效温度点只有 {len(T)} 个，该轴 tempco 置 0")
                continue
            A = np.vstack([np.ones_like(T), T - T_ref]).T
            coef, *_ = np.linalg.lstsq(A, yk, rcond=None)
            bias_ref[k] = coef[0]
            tempco[k] = coef[1]
            fit_rms[k] = np.std(yk - (coef[0] + coef[1] * (T - T_ref)))
            print(f"  gyro {k}: bias@{T_ref:.2f}℃ = {bias_ref[k]:+.6f} rad/s   "
                  f"tempco = {tempco[k]:+.3e} rad/s/℃   fit_rms = {fit_rms[k]:.2e}")
        else:
            bias_ref[k] = y[keep].mean() if keep.sum() else y.mean()
            fit_rms[k] = y[keep].std() if keep.sum() else y.std()
    if not want_tempco:
        for k in range(3):
            print(f"  gyro {k}: bias@{T_ref:.2f}℃ = {bias_ref[k]:+.6f} rad/s   tempco = 0.000000e+00")
        if temp_ok and span < 3.0:
            print("  ⚠ 若当前标定已有 bias_tempco，本次短温差数据不能把它覆盖成 0；"
                  "要么录足够温差重标，要么手工保留旧系数")
        elif a.no_tempco:
            print("  已用 --no-tempco 跳过温漂拟合：tempco 置 0")
        else:
            print("  温度不可用：tempco 置 0")

    # ---- 精度与效果 ----
    # 白噪声下均值标准误 = σ/√N；z 轴的零偏误差就是 yaw 的漂移速率
    se = np.array([gy[sl, k].std() / np.sqrt(i1 - i0) for k in range(3)])
    sec = (t[i1 - 1] - t[i0])
    print(f"\n  均值标准误: {se[0]:.2e} {se[1]:.2e} {se[2]:.2e} rad/s"
          f"  → z 轴 {np.rad2deg(se[2]) * 3600:5.2f} °/h（录制 {sec:.0f}s）")
    if sec < 60:
        print("  ⚠ 录制不足 60s：零偏估计还没收敛（白噪声按 1/√T 改善），建议重录 90~120s")
    yaw_unw = np.unwrap(eu[sl, 2])  # yaw wrap 到 (-π,π]，展开后再算漂移
    yaw_drift = yaw_unw[-1] - yaw_unw[0]
    yaw_rate_ch3 = yaw_drift / sec
    # CH11 是模块自己算的 yaw_rate：ESKF 为 (R·w)_z，与"残差在重力方向的投影"直接可比；
    # CH3 差分是 Euler ψ̇，大倾角时与 (R·w)_z 多一个交叉项，只作参考/无 CH11 时兜底。
    if yaw_rate_col is not None:
        yaw_rate_meas = float(np.nanmean(yaw_rate_col[sl]))
        yaw_src = "CH11"
    else:
        yaw_rate_meas = yaw_rate_ch3
        yaw_src = "CH3 差分"
    expected_yaw_rate = float(resid @ u_rest)  # 正装 = resid_z，倒装 = −resid_z
    print(f"  yaw 实测漂移 (CH3) {yaw_drift * 180 / np.pi:+.4f}° / {sec:.0f}s = "
          f"{np.rad2deg(yaw_rate_ch3):+.4f} °/s")
    print(f"  yaw_rate ({yaw_src}) 均值 = {np.rad2deg(yaw_rate_meas):+.4f} °/s"
          f"（应≈残差×重力方向 = {np.rad2deg(expected_yaw_rate):+.4f} °/s）")
    print(f"  标定后预期: 残余 yaw 漂移 ≈ {np.rad2deg(se[2]) * 3600:.1f} °/h（零偏估计误差，"
          "受 bias 重复性与温漂限制，不再受本次这块数据的白噪声限制）")

    # ---- 通道表自检：对不上就拒绝出标定值 ----
    probs = layout_problems(ac, eu, bias_col, quat, dtm, yaw_rate_meas, expected_yaw_rate, se[2], sl)
    if probs:
        print("\n⚠ 通道布局自检没通过 —— 拒绝输出标定值（粘进去就是错的）：")
        for x in probs:
            print(f"   - {x}")
        print("   本脚本按 drvlib_bmi088_kalman_eskf.h 的 ESKF 块 CH1~CH19 解析；"
              "旧固件/其它发送者的日志不能用于标定。\n"
              "   请把 APP_IMU_VOFA_ENABLE 置 1 后重录（app 控制帧常发；base 默认 26）。")
        sys.exit(2)

    # ---- 噪声/Allan：回答"该录多久" ----
    if not a.no_allan:
        if want_tempco:
            print("\n  ⚠ 本次拟合了温漂，gyro 里含温度趋势；Allan 偏差会被趋势主导，"
                  "看噪声请用 --no-allan 或另录一段恒温静止。")
        fs = 1e6 / np.median(dt_us)
        allan_report(gy[sl], fs)

    # ---- 输出 C 代码 ----
    temp_note = (f"{np.nanmean(tp[sl]):.1f}℃" if temp_ok else "温度 N/A")
    print("\n── 粘到 robot_def.h 的 CHASSIS_IMU_GYRO_BIAS_* ──")
    print(f"// 数据: {a.csv}，{t[i0]:.0f}~{t[i1 - 1]:.0f}s（{sec:.0f}s 静止），{temp_note}"
          "（换 IMU/拆装/改安装方式必须重标重烧）")
    print(f"// 温漂: {'已拟合 bias_tempco' if want_tempco else '未拟合（tempco=0）'}")
    print("\n// 底盘：app_chassis.c 的 s_bmi088_calib_eskf 用下面三个宏作为 .gyro.bias")
    print(f"#define CHASSIS_IMU_GYRO_BIAS_X ({bias_ref[0]:+.6f}f)")
    print(f"#define CHASSIS_IMU_GYRO_BIAS_Y ({bias_ref[1]:+.6f}f)")
    print(f"#define CHASSIS_IMU_GYRO_BIAS_Z ({bias_ref[2]:+.6f}f)")
    if want_tempco:
        print("\n// 本次拟合了温漂，再把 app_chassis.c 的 s_bmi088_calib_eskf 改成：")
        print(f"//   .gyro.bias_tempco = {{{tempco[0]:+.6e}f, {tempco[1]:+.6e}f, {tempco[2]:+.6e}f}};")
        print(f"//   .temp_ref = {T_ref:.2f}f;")
    else:
        print("\n// tempco=0：app_chassis.c 的 .bias_tempco 保持 0，.temp_ref 可保持 25.0f")

    # ---- 可选：输出消掉残差的 csv，方便在 VOFA 里再确认一遍 ----
    if a.csv_resid:
        out = d.copy()
        if temp_ok:
            T_all = np.where(np.isfinite(tp), tp, T_ref)
            new_bias = bias_ref[None, :] + tempco[None, :] * (T_all - T_ref)[:, None]
        else:
            new_bias = np.tile(bias_ref, (n, 1))
        old_bias = bias_col if bias_col is not None else np.zeros((n, 3))
        out[:, BASE_CH - 1 + 4:BASE_CH - 1 + 7] = gy - (new_bias - old_bias)
        out[:, BASE_CH - 1 + 13:BASE_CH - 1 + 16] = new_bias
        np.savetxt(a.csv_resid, out, delimiter=",", header=",".join(f"I{i}" for i in range(ncol)),
                   comments="", fmt="%.6f")
        print(f"\n已写出残差修正后的数据: {a.csv_resid}（CH4-6 变成 ~0，可直接丢进 VOFA 看图）")


if __name__ == "__main__":
    main()
