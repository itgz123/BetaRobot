#!/usr/bin/env python3
"""在应用根目录按需初始化 BetaRobot 工程，不覆盖已有文件。"""

import argparse
import locale
from pathlib import Path
import re
import shutil
import subprocess


FRAMEWORK = Path(__file__).resolve().parents[1]
EXAMPLE = FRAMEWORK / "example"
ITEMS = {
    "CMakeLists.txt": "应用构建入口、板型、模块与 JSF AV 规则",
    "CMakePresets.json": "ARM 工具链和 Debug / Release 预设",
    "app": "最小固件入口，供板级 main.c 调用",
    ".vscode": "编译、烧录、调试和代码索引配置",
    ".clang-format": "C/C++ 格式化规则",
    ".editorconfig": "编辑器 UTF-8、LF 和文件末尾换行",
    ".gitattributes": "Git 文本 LF 规范化及二进制例外",
    ".gitignore": "排除构建产物和 Python 缓存",
    "cubemx": "可选：复制所选板的完整 CubeMX 工程，供应用单独修改",
    "bsp_map": "可选：复制所选板的外设枚举和句柄映射，配合自定义 CubeMX",
}


def git(root, *args):
    result = subprocess.run(["git", "-C", str(root), *args], text=True, capture_output=True)
    return result.stdout.strip() if result.returncode == 0 else ""


def report(root):
    print(f"\n{root}：Git 本地 / 全局设置不随提交同步")
    if not (root / ".git").exists():
        print("未初始化 Git 仓库")
        return
    for key in ("core.autocrlf", "core.eol", "core.safecrlf", "core.hooksPath",
                "i18n.commitEncoding", "i18n.logOutputEncoding"):
        print(f"  {key}: {git(root, 'config', '--show-origin', '--get', key) or '未设置'}")
    hooks = git(root, "rev-parse", "--git-path", "hooks")
    if hooks:
        names = [item.name for item in (root / hooks).glob('*') if item.is_file() and not item.name.endswith('.sample')]
        print("  hooks 文件:", ", ".join(sorted(names)) or "无")
    print("  LF 属性:", git(root, "check-attr", "eol", "--", "CMakeLists.txt"))


def choose():
    names = list(ITEMS)
    for number, name in enumerate(names, 1):
        print(f"{number:2}. {name:<21} {ITEMS[name]}")
    answer = input("输入编号（空格或逗号分隔；all 全选，回车选择 1–8，0 退出）：").strip()
    if answer.lower() == "all":
        return names
    if not answer:
        return names[:8]
    if answer == "0":
        return []
    indices = re.split(r"[\s,，]+", answer)
    if not all(index.isdecimal() and 1 <= int(index) <= len(names) for index in indices):
        raise SystemExit("编号无效，未复制文件")
    return [names[int(index) - 1] for index in indices]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=["DM_MC02", "DJI_A", "DJI_C"], default="DM_MC02")
    parser.add_argument("--copy", choices=[*ITEMS, "all"], nargs="+", help="按名称选择模板，all 全选")
    parser.add_argument("--list", action="store_true", help="列出模板及功能")
    parser.add_argument("--check", action="store_true", help="仅检查本地环境")
    parser.add_argument("--git-lf", action="store_true", help="仅对应用仓库设置 core.autocrlf=input 和 core.eol=lf")
    args = parser.parse_args()
    if args.list:
        for name, description in ITEMS.items():
            print(f"{name:<21} {description}")
        return
    root = Path.cwd()
    if (root / "BetaRobot").resolve() != FRAMEWORK:
        parser.error("请在包含 BetaRobot 子模块的应用根目录运行")
    print("系统首选编码：", locale.getpreferredencoding(False))
    print("UTF-8 源码由编辑器和编译选项管理，Git 的 i18n 配置只影响提交信息。")
    if args.check:
        report(root)
        report(FRAMEWORK)
        return
    selected = args.copy or choose()
    if "all" in selected:
        selected = list(ITEMS)
    if not selected:
        return
    if args.git_lf and not (root / ".git").exists():
        parser.error("--git-lf 需要先在应用目录执行 git init")
    board_dir = FRAMEWORK / "board_config" / args.board
    sources = {"cubemx": FRAMEWORK / "cubemx" / args.board, "bsp_map": board_dir}
    values = {"BOARD": args.board}
    for folder, key in (("cubemx", "HAL_DIR"), ("bsp_map", "MAP_DIR")):
        values[key] = "${CMAKE_CURRENT_SOURCE_DIR}/" + folder if folder in selected else ""
    for item in dict.fromkeys(selected):
        source = sources.get(item, EXAMPLE / item)
        destination = root / item
        if destination.exists() or destination.is_symlink():
            print(f"跳过已存在的 {item}（不会合并或覆盖）")
            continue
        if item == "bsp_map":
            destination.mkdir()
            for filename in ("bsp_map.c", "bsp_map.h"):
                shutil.copy2(source / filename, destination / filename)
        elif source.is_dir():
            shutil.copytree(source, destination, ignore=shutil.ignore_patterns(".git", "build", "__pycache__"))
            if item == "cubemx":
                shutil.copy2(board_dir / "main.c", destination / "Core/Src/main.c")
        else:
            shutil.copy2(source, destination)
        if item == "CMakeLists.txt":
            text = destination.read_text(encoding="utf-8")
            for key, value in values.items():
                text = text.replace(f"@{key}@", value)
            destination.write_bytes(text.encode("utf-8"))
        print(f"已复制 {item}：{ITEMS[item]}")
    if args.git_lf:
        for key, value in (("core.autocrlf", "input"), ("core.eol", "lf")):
            subprocess.run(["git", "config", "--local", key, value], check=True)
    report(root)
    report(FRAMEWORK)
    print("不安装 hook，不修改全局设置。已有工程请确认 BETAROBOT_HAL_DIR 和 BETAROBOT_BSP_MAP_DIR。")


if __name__ == "__main__":
    main()
