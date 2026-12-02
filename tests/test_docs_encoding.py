"""文档编码守卫。

背景：在 Windows 上用 PowerShell 做「读全文→替换→写回」很容易把 UTF-8
读成 GBK，文件会变成「合法 UTF-8 但内容是乱码字形」，git 看不出异常。
本仓库的 README 就这样被弄坏过一次（275 个乱码字），靠人眼没发现。

这几条测试保证文档不再出现这种情况。
"""

from __future__ import annotations

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

#: UTF-8 被当 GBK 读时最常出现的一批字
MOJIBAKE_CHARS = "\u7039\u951b\u9225\u9366\u951f\u93b4\u9428\u93b8\u7ee0"

DOCS = [
    ROOT / "README.md",
    ROOT / "docs" / "DEPLOY.md",
    ROOT / "docs" / "campus-import-report.md",
    ROOT / "docs" / "vla-contract.md",
    ROOT / "docs" / "decision-foundation.md",
    ROOT / "docs" / "bev-contract.md",
    ROOT / "docs" / "mission-agent.md",
    ROOT / "maps" / "README.md",
]


@pytest.mark.parametrize("path", DOCS, ids=lambda p: p.name)
def test_doc_is_clean_utf8(path: Path) -> None:
    if not path.is_file():
        pytest.skip(f"{path.name} 不存在")
    text = path.read_text(encoding="utf-8")   # 解不开就直接失败
    assert chr(0xFFFD) not in text, f"{path.name} 含替换字符 U+FFFD"
    bad = sum(text.count(c) for c in MOJIBAKE_CHARS)
    assert bad == 0, f"{path.name} 含 {bad} 个乱码特征字，疑似被 GBK 往返破坏"


def test_readme_has_chinese() -> None:
    """README 是中文文档，汉字数量应该正常——乱码时汉字数会骤降。"""
    text = (ROOT / "README.md").read_text(encoding="utf-8")
    cjk = sum(1 for ch in text if "\u4e00" <= ch <= "\u9fff")
    assert cjk > 1000, f"README 汉字数只有 {cjk}，疑似编码损坏"


def test_relative_links_resolve() -> None:
    """文档之间的相对链接必须指向真实存在的文件。

    出过一次：`roadmap.md` 指向 `proposal.md`，但那个文件在另一个仓库，
    Markdown 里看着像链接，点开是 404。
    """
    import subprocess
    import sys

    result = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "check_links.py")],
        capture_output=True, text=True, encoding="utf-8",
    )
    assert result.returncode == 0, f"存在断链：\n{result.stdout}\n{result.stderr}"
