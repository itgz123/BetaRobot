"""axis_lite 录波分析入口：选择固件阶段，再输入 CSV 或目录的绝对路径。"""

import argparse
import csv

import position_coarse
import torque_check
import velocity_coarse
from common import load_recording, resolve_csv


STAGES = (torque_check, velocity_coarse, position_coarse)


def main() -> int:
    """交互选择阶段和路径；也接受相同顺序的位置参数，便于重复分析。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", nargs="?", help="固件阶段号或阶段名")
    parser.add_argument("path", nargs="?", help="CSV 文件或录波目录的绝对路径")
    args = parser.parse_args()
    try:
        for stage in STAGES:
            print(f"{stage.STAGE:02}  {stage.NAME}  {stage.TITLE}")
        choice = (args.stage or input("请输入阶段号或名称：")).strip().upper().removeprefix("AXIS_LITE_STAGE_")
        for stage in STAGES:
            if choice in (str(stage.STAGE), f"{stage.STAGE:02}", stage.NAME, stage.TITLE):
                break
        else:
            raise ValueError("尚未实现该阶段，请按上方固件编号或名称选择。")
        path = resolve_csv(args.path or input("请输入 CSV 或目录的绝对路径："), stage.NAME)
        print(f"录波：{path}")
        frames = load_recording(path, stage.STAGE)
        return 0 if stage.analyze(frames) > 0 else 1
    except (OSError, ValueError, csv.Error, EOFError) as error:
        print(f"检查失败：{error}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
