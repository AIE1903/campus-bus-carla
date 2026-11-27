"""检查所有 Markdown 里的**相对链接**是否指向真实存在的文件。

为什么需要：
    文档之间互相引用（`[部署](DEPLOY.md)`、`[地图](../maps/README.md)`），
    文件一改名或搬家链接就断了，而 Markdown 渲染出来只是点不动，不会报错。
    本项目已经出现过一次：`roadmap.md` 指向 `proposal.md`，但那个文件在另一个仓库。

用法：
    python scripts/check_links.py            # 检查仓库内所有 md
    python scripts/check_links.py a.md b.md  # 检查指定文件

退出码：0 全部有效；1 有断链。
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

#: 匹配 [文字](目标)，忽略 http(s) 和页内锚点
LINK_RE = re.compile(r"\]\(([^)\s]+?)\)")

SKIP_DIRS = {".git", "__pycache__", ".pytest_cache", "runs", "node_modules"}


def iter_markdown(paths: list[Path]):
    if paths:
        for p in paths:
            if p.is_file():
                yield p
        return
    for p in ROOT.rglob("*.md"):
        if any(part in SKIP_DIRS for part in p.parts):
            continue
        yield p


def check(path: Path) -> list[str]:
    """返回该文件里的断链列表（空 = 全部有效）。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    broken: list[str] = []
    for match in LINK_RE.finditer(text):
        target = match.group(1)
        if target.startswith(("http://", "https://", "mailto:", "#")):
            continue
        # 去掉页内锚点
        target = target.split("#", 1)[0]
        if not target:
            continue
        resolved = (path.parent / target).resolve()
        if not resolved.exists():
            broken.append(target)
    return broken


def main() -> int:
    paths = [Path(a).resolve() for a in sys.argv[1:]]
    total = 0
    bad = 0
    for path in iter_markdown(paths):
        total += 1
        broken = check(path)
        if broken:
            bad += 1
            for target in broken:
                print(f"[断链] {path.relative_to(ROOT)} -> {target}")
    if bad:
        print(f"\n{total} 个文件里有 {bad} 个存在断链。")
        return 1
    print(f"{total} 个 Markdown 文件的相对链接全部有效。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
