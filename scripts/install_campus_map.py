"""
把校园地图装进一份已构建好的 CARLA（打包版或源码版都可）。

背景：CARLA 打包版读的是 **cooked** 资源，而且 **.xodr 不是 UE 资源**、
不会被 cook 和 stage 自动带上。所以装一张自定义地图需要两步，缺一不可：

    1. cooked 的 map_package 放进 Content/
    2. LG600.xodr 放进 Content/map_package/Maps/LG600/OpenDrive/

只做第 1 步的症状：地图能被 get_available_maps() 列出来，但 load_world()
报 `unable to parse the OpenDRIVE XML string`，游戏回退到默认地图。

    python scripts/install_campus_map.py --carla-root "D:\\CARLA_0.9.16"
    python scripts/install_campus_map.py --carla-root "D:\\path\\to\\WindowsNoEditor"
    python scripts/install_campus_map.py --carla-root <root> --source <cooked 目录>

脚本会自动探测 Content 目录，所以传打包版根目录或 WindowsNoEditor 目录都行。
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

#: cooked 地图的默认来源（cook 输出）
DEFAULT_COOKED = Path(
    r"D:\carla\map_package_cooked"
)

#: 地图在 Content 下的相对路径
MAP_REL = Path("map_package")


def find_content_root(root: Path) -> Path:
    """在给定的 CARLA 根目录里找 CarlaUE4/Content。"""
    candidates = [
        root / "CarlaUE4" / "Content",
        root / "Content",
        root,
    ]
    for candidate in candidates:
        if (candidate / "Carla").is_dir():
            return candidate
    raise SystemExit(
        f"在 {root} 下找不到 Content/Carla，确认 --carla-root 指向 CARLA 安装目录"
        f"（含 CarlaUE4/Content 的那一层）"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="把校园地图装进 CARLA")
    parser.add_argument("--carla-root", required=True, help="CARLA 安装目录或 WindowsNoEditor 目录")
    parser.add_argument("--source", default=str(DEFAULT_COOKED), help="cooked map_package 目录")
    parser.add_argument("--xodr", default=None, help="LG600.xodr 路径（默认从仓库 maps/ 找）")
    parser.add_argument("--dry-run", action="store_true", help="只打印将要做什么")
    args = parser.parse_args()

    root = Path(args.carla_root).resolve()
    if not root.exists():
        raise SystemExit(f"--carla-root 不存在: {root}")

    content = find_content_root(root)
    print(f"CARLA Content: {content}")

    source = Path(args.source).resolve()
    if not source.is_dir():
        raise SystemExit(f"cooked 地图目录不存在: {source}")

    # xodr：优先用参数，否则从仓库的 maps/ 找
    if args.xodr:
        xodr = Path(args.xodr).resolve()
    else:
        repo_maps = Path(__file__).resolve().parents[1] / "maps"
        xodr = repo_maps / "LG600.xodr"
    if not xodr.is_file():
        raise SystemExit(f"找不到 LG600.xodr: {xodr}")

    dest_map = content / MAP_REL
    dest_xodr = dest_map / "Maps" / "LG600" / "OpenDrive" / "LG600.xodr"

    print(f"  1) {source}  ->  {dest_map}")
    print(f"  2) {xodr}  ->  {dest_xodr}")
    if args.dry_run:
        print("\n[dry-run] 未做任何改动")
        return 0

    if dest_map.exists():
        print("  目标目录已存在，先删除")
        shutil.rmtree(dest_map)
    shutil.copytree(source, dest_map)

    dest_xodr.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(xodr, dest_xodr)

    umap = dest_map / "Maps" / "LG600" / "LG600.umap"
    print("\n=== 校验 ===")
    print(f"  {umap}: {'OK' if umap.is_file() else '缺失'}")
    print(f"  {dest_xodr}: {'OK' if dest_xodr.is_file() else '缺失'}")
    files = sum(1 for _ in dest_map.rglob("*") if _.is_file())
    size_mb = sum(f.stat().st_size for f in dest_map.rglob("*") if f.is_file()) / 1024 / 1024
    print(f"  共 {files} 个文件, {size_mb:.0f} MB")

    print(
        "\n完成。启动方式（打包版）：\n"
        f'  "{root / "CarlaUE4" / "Binaries" / "Win64" / "CarlaUE4-Win64-Shipping.exe"}" '
        "-carla-server -windowed -ResX=960 -ResY=540 -quality-level=Low\n"
        "然后用 Python 切图（命令行参数在打包版里可能不生效）：\n"
        "  client.load_world('LG600')"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
