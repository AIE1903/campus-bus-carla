"""冻结当前工作树为可核对的源码快照。

用法::

    python scripts/freeze_source.py --tag agentfix0754
    python scripts/freeze_source.py --tag agentfix0754 --out frozen --force

产物（默认 ``frozen/<tag>/``）::

    source/               源码快照（git 跟踪文件 + 未跟踪但未忽略的文件）
    uncommitted.patch     相对 HEAD 的完整补丁（含未暂存与已暂存改动）
    git-status.txt        git status --porcelain 原文
    git-log.txt           最近 5 条提交
    manifest.json         基线 commit、分支、逐文件 SHA-256、补丁哈希
    README.txt            云端怎么核对

验收前的硬规则（见 ``docs/campus-acceptance.md``）：云端必须用 ``source/`` 里的
内容运行，并用 ``scripts/check_source_manifest.py`` 核对清单，禁止按分支名重新
clone 或自行选择最新 ``main``。
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.source_freeze import (  # noqa: E402
    build_manifest,
    copy_snapshot,
    format_report,
    normalize_relpath,
    summarize,
    verify_snapshot,
    write_manifest,
)

README_TEMPLATE = """# 源码快照 {tag}

- 基线提交：{head}（分支 {branch}）
- 采集时间：{created}
- 文件数：{count}，合计 {size} 字节
- 未提交补丁：uncommitted.patch（SHA-256 {patch}）
- 工作树当时是否为脏：{dirty}

## 云端用法

```text
# 只核对，不改文件
python scripts/check_source_manifest.py --manifest manifest.json

# 核对通过后再跑测试
python -m pytest -q
```

禁止用 ``git clone`` 或 ``git checkout main`` 取代码：本快照的价值就是它包含
未提交修复。若核对失败，先停下并回报差异，不要就地修补后再跑验收。
"""


def git(*args: str, check: bool = True) -> str:
    completed = subprocess.run(
        ["git", "-c", "core.quotepath=false", *args],
        cwd=ROOT,
        capture_output=True,
        check=False,
    )
    if check and completed.returncode != 0:
        message = completed.stderr.decode("utf-8", "replace").strip()
        raise SystemExit(f"git {' '.join(args)} 失败: {message}")
    if completed.returncode != 0:
        return ""
    return completed.stdout.decode("utf-8", "replace")


def collect_relpaths() -> tuple[list[str], list[str]]:
    """返回 (要进快照的路径, 工作树里已被删除的跟踪文件)。"""
    tracked = [line for line in git("ls-files", "-z").split("\0") if line]
    untracked = [
        line
        for line in git("ls-files", "--others", "--exclude-standard", "-z").split("\0")
        if line
    ]
    wanted: list[str] = []
    deleted: list[str] = []
    for raw in [*tracked, *untracked]:
        try:
            rel = normalize_relpath(raw)
        except ValueError:
            print(f"WARN 跳过不合法路径: {raw!r}", file=sys.stderr)
            continue
        if rel in wanted:
            continue
        if not (ROOT / rel).is_file():
            deleted.append(rel)
            continue
        wanted.append(rel)
    return wanted, deleted


def main() -> int:
    parser = argparse.ArgumentParser(description="冻结当前工作树源码快照")
    parser.add_argument("--tag", required=True, help="快照标识，例如 agentfix0754")
    parser.add_argument("--out", default="frozen", help="输出根目录（默认 frozen）")
    parser.add_argument("--force", action="store_true", help="覆盖已存在的同名快照")
    parser.add_argument("--no-verify", action="store_true", help="跳过采集后的自检")
    args = parser.parse_args()

    tag = args.tag.strip()
    if not tag or any(ch in tag for ch in '\\/:*?"<>|'):
        parser.error("tag 不能为空，也不能包含路径字符")
    target = Path(args.out)
    if not target.is_absolute():
        target = ROOT / target
    snapshot_dir = target / tag
    if snapshot_dir.exists():
        if not args.force:
            parser.error(f"快照目录已存在: {snapshot_dir}（要覆盖请加 --force）")
        import shutil

        shutil.rmtree(snapshot_dir)

    head = git("rev-parse", "HEAD").strip()
    branch = git("rev-parse", "--abbrev-ref", "HEAD").strip()
    porcelain = [line for line in git("status", "--porcelain").splitlines() if line.strip()]
    log = [line for line in git("log", "-5", "--oneline").splitlines() if line.strip()]

    wanted, deleted = collect_relpaths()
    if not wanted:
        raise SystemExit("没有任何可冻结的文件（是不是不在仓库根？）")

    source_dir = snapshot_dir / "source"
    print(f"复制 {len(wanted)} 个文件到 {source_dir} ...")
    copy_snapshot(ROOT, source_dir, wanted)

    patch_path = snapshot_dir / "uncommitted.patch"
    patch_text = git("diff", "HEAD", "--binary")
    patch_path.write_text(patch_text, encoding="utf-8")
    (snapshot_dir / "git-status.txt").write_text(
        "\n".join(porcelain) + ("\n" if porcelain else ""), encoding="utf-8"
    )
    (snapshot_dir / "git-log.txt").write_text(
        "\n".join(log) + ("\n" if log else ""), encoding="utf-8"
    )

    manifest = build_manifest(
        source_dir,
        tag=tag,
        git={
            "head": head,
            "branch": branch,
            "dirty": bool(porcelain),
            "status_porcelain": porcelain,
            "log": log,
            "deleted_in_worktree": deleted,
        },
        patch_relpath="uncommitted.patch",
        patch_path=patch_path,
        snapshot_root=snapshot_dir,
        extra={
            "freeze_tool": "scripts/freeze_source.py",
            "snapshot_root": str(snapshot_dir.relative_to(ROOT)).replace("\\", "/"),
            "source_subdir": "source",
            "repo_root_at_freeze": str(ROOT),
        },
    )
    manifest_path = snapshot_dir / "manifest.json"
    write_manifest(manifest_path, manifest)
    (snapshot_dir / "README.txt").write_text(
        README_TEMPLATE.format(
            tag=tag,
            head=head,
            branch=branch,
            created=manifest["created_at_iso"],
            count=manifest["file_count"],
            size=manifest["total_bytes"],
            patch=manifest["patch"]["sha256"],
            dirty=manifest["git"]["dirty"],
        ),
        encoding="utf-8",
    )

    print(summarize(manifest))
    print(f"MANIFEST {manifest_path}")
    print(f"PATCH    {patch_path}  sha256={manifest['patch']['sha256']}")
    print(f"SOURCE   {source_dir}")
    if deleted:
        print(f"注意：{len(deleted)} 个跟踪文件在工作树里不存在，已记录未复制")

    if args.no_verify:
        return 0
    result = verify_snapshot(source_dir, manifest, patch_root=snapshot_dir)
    print(format_report(result))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
