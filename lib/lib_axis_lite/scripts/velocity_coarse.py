"""06：单独检查速度环的正反向匀速跟踪，不用位置偏差评价纯速度环。"""

from statistics import mean, pstdev

from common import Frame, tracking_runs


STAGE = 6
NAME = "VELOCITY_COARSE"
TITLE = "基础速度环"


def analyze(frames: list[Frame]) -> int:
    """按规划速度方向统计零参考加速度平台，不把换向或端点停留计入匀速数据。"""
    complete = 0
    for run, finished in tracking_runs(frames, mode=2):
        complete += finished
        for sign, name in ((1, "正向"), (-1, "反向")):
            rows = [frame.channels for frame in run if sign * frame.channels[5] > 0 and frame.channels[6] == 0]
            if not rows:
                print(f"  {name}无参考匀速段。")
                continue
            speeds = [row[2] for row in rows]
            print(f"  {name}匀速 {len(rows)} 帧：参考 {mean(row[5] for row in rows):+.4f}，"
                  f"实测 {mean(speeds):+.4f}，标准差 {pstdev(speeds):.4f} rad/s，"
                  f"平均反馈力矩 {mean(row[10] for row in rows):+.4f} Nm")
    print(f"完整等待→运行→完成：{complete} 轮。匀速统计按参考分段，需核对实测是否稳定。")
    return complete
