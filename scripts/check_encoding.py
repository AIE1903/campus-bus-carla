"""检查文档有没有被错误编码搞坏。

为什么需要这个脚本：
    在 Windows 上用 PowerShell 做「读全文 → 替换 → 写回」很容易把 UTF-8 读成 GBK：
        $t = Get-Content x.md -Raw        # 按系统 ANSI(GBK) 解码，中文全错
        Set-Content x.md -Value $t -Encoding UTF8   # 把错的字再写回去
    文件仍然是「合法 UTF-8」，但内容已经变成乱码字形，git 也看不出异常。
    本仓库的 README 就这样被弄坏过一次（275 个乱码字）。

用法：
    python scripts/check_encoding.py                 # 检查仓库里的文档
    python scripts/check_encoding.py path1 path2     # 检查指定文件

退出码：0 全部正常；1 有文件可疑。
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

#: UTF-8 被当 GBK 读时最常出现的一批字
MOJIBAKE_CHARS = "\u7039\u951b\u9225\u9366\u951f\u93b4\u9428\u93b8\u7ee0"

DEFAULT_TARGETS = [
    "README.md",
    "docs/DEPLOY.md",
    "docs/campus-import-report.md",
    "docs/vla-contract.md",
    "docs/decision-foundation.md",
    "docs/bev-contract.md",
    "docs/mission-agent.md",
    "maps/README.md",
]


def inspect(path: Path) -> tuple[bool, str]:
    """返回 (是否正常, 说明)。"""
    raw = path.read_bytes()
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        return False, f"不是合法 UTF-8: {exc}"

    replacement = text.count(chr(0xFFFD))
    if replacement:
        return False, f"含 {replacement} 个替换字符 (U+FFFD)"

    bad = sum(text.count(c) for c in MOJIBAKE_CHARS)
    if bad:
        return False, f"含 {bad} 个乱码特征字（疑似被 GBK 往返破坏）"

    cjk = sum(1 for ch in text if "\u4e00" <= ch <= "\u9fff")
    if "README" in path.name or path.suffix == ".md":
        # 中文文档应该有相当数量的汉字；纯英文文档不适用，所以只在明显异常时提示
        if cjk == 0 and len(text) > 500:
            return True, "无汉字（可能是纯英文文档，仅提示）"
    return True, f"正常（{len(text)} 字符，含 {cjk} 个汉字）"


def main() -> int:
    args = sys.argv[1:]
    targets = [Path(a) for a in args] if args else [ROOT / t for t in DEFAULT_TARGETS]

    failed = 0
    for path in targets:
        if not path.is_file():
            print(f"[跳过] {path}（不存在）")
            continue
        ok, detail = inspect(path)
        mark = "OK " if ok else "BAD"
        print(f"[{mark}] {path.name:<28} {detail}")
        if not ok:
            failed += 1

    if failed:
        print(f"\n{failed} 个文件可疑。修复办法：git checkout <好版本> -- <文件>，")
        print("然后用编辑器（不要用 PowerShell 做文本替换）重做改动。")
        return 1
    print("\n全部正常。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
