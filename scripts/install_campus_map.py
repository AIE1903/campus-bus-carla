"""
把校园地图装进一份 CARLA（打包版或源码版都可）。

两件事必须都做，缺一不可：

    1. cooked 的 map_package/ 放进 Content/
    2. LG600.xodr 放进 Content/map_package/Maps/LG600/OpenDrive/
       并把它设成默认地图（打包版不认命令行指定的自定义地图）

少做第 2 步的症状：地图文件都在、get_available_maps() 也能列出 LG600，
但启动后静默回退到默认图（Town10HD），没有任何明显报错。

为什么必须改默认图而不是传命令行参数：
    实测打包版 `CarlaUE4-Win64-Shipping.exe /Game/map_package/...` 会回退到
    GameDefaultMap；而自带的 Town 地图用同样方式能加载。所以对自定义地图，
    最可靠的是直接改 Config/DefaultEngine.ini 的 GameDefaultMap。
    （另一条路是用匹配版本的 Python 客户端调 client.load_world('LG600')。）

    python scripts/install_campus_map.py --carla-root "D:\\CARLA_0.9.16"
    python scripts/install_campus_map.py --carla-root "D:\\path\\to\\WindowsNoEditor"
    python scripts/install_campus_map.py --carla-root <root> --no-set-default  # 只拷文件
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

#: cooked 地图的默认来源（cook 输出）
DEFAULT_COOKED = Path(r"D:\carla\map_package_cooked")

#: 地图在 Content 下的相对目录
MAP_REL = Path("map_package")

#: 我们的地图在 /Game 下的完整路径
MAP_GAME_PATH = "/Game/map_package/Maps/LG600/LG600"

#: 三个要改的 ini 键
MAP_KEYS = ("EditorStartupMap", "GameDefaultMap", "ServerDefaultMap")


def find_content_root(root: Path) -> Path:
    """在给定的 CARLA 根目录里找 CarlaUE4/Content。"""
    for candidate in (root / "CarlaUE4" / "Content", root / "Content", root):
        if (candidate / "Carla").is_dir():
            return candidate
    raise SystemExit(
        f"在 {root} 下找不到 Content/Carla，确认 --carla-root 指向 CARLA 安装目录"
    )


def patch_default_map(ini: Path, game_path: str, dry_run: bool) -> bool:
    """把 DefaultEngine.ini 的默认地图改成我们的地图。返回是否有改动。"""
    if not ini.is_file():
        print(f"  !! 找不到 {ini}，跳过默认图设置")
        return False

    text = ini.read_text(encoding="utf-8", errors="replace")
    original = text
    for key in MAP_KEYS:
        lines = []
        for line in text.splitlines():
            stripped = line.strip()
            if stripped.startswith(f"{key}="):
                lines.append(f"{key}={game_path}.LG600")
            else:
                lines.append(line)
        text = "\n".join(lines) + "\n"

    if text == original:
        print("  默认图已经是校园图，无需修改")
        return False

    print(f"  将修改 {ini}：")
    for line in text.splitlines():
        if any(line.strip().startswith(f"{k}=") for k in MAP_KEYS):
            print(f"    {line.strip()}")
    if dry_run:
        return True

    backup = ini.with_suffix(ini.suffix + ".bak-campus")
    if not backup.exists():
        shutil.copy2(ini, backup)
        print(f"  原文件已备份: {backup.name}")
    ini.write_text(text, encoding="utf-8")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description="把校园地图装进 CARLA")
    parser.add_argument("--carla-root", required=True, help="CARLA 安装目录或 WindowsNoEditor 目录")
    parser.add_argument("--source", default=str(DEFAULT_COOKED), help="cooked map_package 目录")
    parser.add_argument("--xodr", default=None, help="LG600.xodr 路径（默认从仓库 maps/ 找）")
    parser.add_argument("--no-set-default", action="store_true", help="只拷文件，不改默认地图")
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

    if args.xodr:
        xodr = Path(args.xodr).resolve()
    else:
        xodr = Path(__file__).resolve().parents[1] / "maps" / "LG600.xodr"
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
        shutil.rmtree(dest_map)
    shutil.copytree(source, dest_map)
    dest_xodr.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(xodr, dest_xodr)

    if not args.no_set_default:
        # Config 在 Content 的上一级：CarlaUE4/Config
        ini = content.parent / "Config" / "DefaultEngine.ini"
        print(f"  3) 设置默认地图 -> {MAP_GAME_PATH}")
        patch_default_map(ini, MAP_GAME_PATH, dry_run=False)

    print("\n=== 校验 ===")
    umap = dest_map / "Maps" / "LG600" / "LG600.umap"
    print(f"  {umap.name}: {'OK' if umap.is_file() else '缺失'}")
    print(f"  {dest_xodr.name}: {'OK' if dest_xodr.is_file() else '缺失'}")
    files = sum(1 for _ in dest_map.rglob("*") if _.is_file())
    size_mb = sum(f.stat().st_size for f in dest_map.rglob("*") if f.is_file()) / 1024 / 1024
    print(f"  共 {files} 个文件, {size_mb:.0f} MB")

    print("\n启动：直接运行 CarlaUE4-Win64-Shipping.exe，起来就是校园图。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
