"""源码冻结与核对：把「这一版代码」变成可校验的文件清单。

为什么需要它
------------
校园验收依赖一份**未提交**的工作树（``feature/mission-agent`` + 本地修复）。
如果云端按分支名重新 clone、或只取 HEAD，就会静默丢掉这些修复，而日志里
只会看到一个看起来正常的 commit。所以验收前必须先冻结：

    baseline commit ＋ 未提交补丁 ＋ 工作树逐文件 SHA-256

本模块只做纯文件操作，不调用 git；采集 commit/分支由 ``scripts/freeze_source.py``
完成，测试可以在临时目录里完整往返。核对端（云端）只需要 manifest 和源码目录：

    python scripts/check_source_manifest.py --manifest frozen/<tag>/manifest.json

口径
----
- ``files`` 是**快照里**每个相对路径的 SHA-256 与字节数，路径分隔统一为 ``/``；
- 补丁文件同样进清单（``patch`` 块），避免「补丁被替换、清单还是旧哈希」；
- 多出来的文件、缺失文件、内容不符都算失败，不做「大概一样」判断；
- 清单不记录绝对路径作为身份，只记录采集时的 ``repo_root`` 供排查。
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

#: 清单格式版本；字段语义变化时递增。
MANIFEST_SCHEMA_VERSION = 1

#: 清单里的类型标识，防止把别的 JSON 当清单用。
MANIFEST_KIND = "campus-source-freeze"

#: 快照时跳过的目录名。``.git`` 只在仓库根出现，不进源码快照。
SKIP_DIRS = frozenset({
    ".git", ".pytest_cache", "__pycache__", ".venv", "venv", "runs",
    "frozen", "evidence", ".mypy_cache", ".ruff_cache", "node_modules",
})

#: 快照时跳过的文件名后缀（运行产物 / 缓存）。
SKIP_SUFFIXES = (".pyc", ".pyo")


def sha256_file(path: Path, chunk_size: int = 1 << 20) -> str:
    """分块计算文件 SHA-256；大文件（FBX／地图）不能一次读进内存。"""
    digest = hashlib.sha256()
    with open(path, "rb") as fp:
        while True:
            chunk = fp.read(chunk_size)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def normalize_relpath(path: str) -> str:
    """把 Windows 反斜杠统一成 ``/``，并拒绝绝对路径与上跳。"""
    text = str(path).replace("\\", "/").strip("/")
    if not text:
        raise ValueError("相对路径不能为空")
    if text.startswith("/") or (len(text) > 1 and text[1] == ":"):
        raise ValueError(f"只接受仓库内相对路径，得到 {path!r}")
    parts = text.split("/")
    if any(part in ("", ".", "..") for part in parts):
        raise ValueError(f"路径不合法: {path!r}")
    return text


def walk_source_files(root: Path) -> List[str]:
    """列出 ``root`` 下的源码相对路径，按跳过规则过滤。"""
    base = Path(root)
    found: List[str] = []
    for dirpath, dirnames, filenames in os.walk(base):
        dirnames[:] = sorted(
            name for name in dirnames if name not in SKIP_DIRS and not name.startswith(".")
        )
        for name in sorted(filenames):
            if name.endswith(SKIP_SUFFIXES):
                continue
            full = Path(dirpath) / name
            rel = full.relative_to(base).as_posix()
            found.append(rel)
    return found


def copy_snapshot(root: Path, target_dir: Path, rel_paths: Sequence[str]) -> List[str]:
    """把给定相对路径复制进 ``target_dir``，返回实际写入的相对路径。"""
    base = Path(root)
    target = Path(target_dir)
    written: List[str] = []
    for raw in rel_paths:
        rel = normalize_relpath(raw)
        source = base / rel
        if not source.is_file():
            raise FileNotFoundError(f"快照源文件不存在: {source}")
        destination = target / rel
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
        written.append(rel)
    return written


def build_file_entries(snapshot_dir: Path) -> List[Dict[str, Any]]:
    """对快照目录里的每个文件算 SHA-256 与字节数。"""
    base = Path(snapshot_dir)
    entries: List[Dict[str, Any]] = []
    for rel in sorted(walk_source_files(base)):
        path = base / rel
        entries.append({
            "path": rel,
            "sha256": sha256_file(path),
            "size": int(path.stat().st_size),
        })
    return entries


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def build_manifest(
    source_dir: Path,
    *,
    tag: str,
    git: Optional[Dict[str, Any]] = None,
    patch_relpath: Optional[str] = None,
    patch_path: Optional[Path] = None,
    snapshot_root: Optional[Path] = None,
    extra: Optional[Dict[str, Any]] = None,
    created_at: Optional[float] = None,
) -> Dict[str, Any]:
    """生成清单。

    Args:
        source_dir: 源码快照目录；``files`` 里的路径相对它。
        patch_path: 补丁文件；``patch.path`` 相对 ``snapshot_root``（默认
            ``source_dir`` 的上级目录），云端用同一个根去核对。
        snapshot_root: 快照根（含 ``source/`` 与补丁）；给了就要求补丁在它里面。
    """
    _require(bool(str(tag).strip()), "tag 不能为空")
    base = Path(source_dir)
    _require(base.is_dir(), f"快照目录不存在: {base}")
    files = build_file_entries(base)
    _require(bool(files), "快照目录里没有任何文件")

    root = Path(snapshot_root) if snapshot_root is not None else base.parent
    stamp = time.time() if created_at is None else float(created_at)
    _require(math.isfinite(stamp), "created_at 必须是有限数")
    manifest: Dict[str, Any] = {
        "schema_version": MANIFEST_SCHEMA_VERSION,
        "kind": MANIFEST_KIND,
        "tag": str(tag),
        "created_at": stamp,
        "created_at_iso": time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(stamp)),
        "git": dict(git or {}),
        "python_version": "{}.{}.{}".format(*sys.version_info[:3]),
        "files": files,
        "file_count": len(files),
        "total_bytes": sum(int(item["size"]) for item in files),
    }
    if patch_relpath is not None or patch_path is not None:
        _require(patch_path is not None, "给了 patch_relpath 就必须给 patch_path")
        path = Path(patch_path)
        _require(path.is_file(), f"补丁文件不存在: {path}")
        try:
            rel = path.resolve().relative_to(root.resolve()).as_posix()
        except ValueError as exc:
            raise ValueError(f"补丁必须在快照根 {root} 内: {path}") from exc
        if patch_relpath is not None:
            declared = normalize_relpath(patch_relpath)
            _require(declared == rel, f"patch_relpath={declared!r} 与补丁实际位置 {rel!r} 不一致")
        manifest["patch"] = {
            "path": rel,
            "sha256": sha256_file(path),
            "bytes": int(path.stat().st_size),
        }
    if extra:
        manifest["extra"] = dict(extra)
    return manifest


def write_manifest(path: Path, manifest: Dict[str, Any]) -> None:
    """原子写 JSON（先 tmp 再替换），避免中断留下半个清单。"""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + ".tmp")
    temporary.write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2, sort_keys=False) + "\n",
        encoding="utf-8",
    )
    temporary.replace(target)


def load_manifest(path: Path) -> Dict[str, Any]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    validate_manifest(data)
    return data


def validate_manifest(manifest: Any) -> None:
    """结构校验：错字段直接抛错，不做宽容解析。"""
    if not isinstance(manifest, dict):
        raise ValueError("清单必须是 JSON 对象")
    if manifest.get("kind") != MANIFEST_KIND:
        raise ValueError(f"清单 kind 不是 {MANIFEST_KIND!r}")
    if manifest.get("schema_version") != MANIFEST_SCHEMA_VERSION:
        raise ValueError(
            f"清单 schema_version={manifest.get('schema_version')!r}，"
            f"本工具只认 {MANIFEST_SCHEMA_VERSION}"
        )
    if not str(manifest.get("tag") or "").strip():
        raise ValueError("清单缺 tag")
    files = manifest.get("files")
    if not isinstance(files, list) or not files:
        raise ValueError("清单 files 必须是非空列表")
    seen = set()
    for index, item in enumerate(files):
        if not isinstance(item, dict):
            raise ValueError(f"files[{index}] 必须是对象")
        rel = normalize_relpath(item.get("path") or "")
        if rel in seen:
            raise ValueError(f"files 里路径重复: {rel}")
        seen.add(rel)
        digest = str(item.get("sha256") or "").lower()
        if len(digest) != 64 or any(ch not in "0123456789abcdef" for ch in digest):
            raise ValueError(f"{rel} 的 sha256 不合法: {item.get('sha256')!r}")
        size = item.get("size")
        if not isinstance(size, int) or isinstance(size, bool) or size < 0:
            raise ValueError(f"{rel} 的 size 不合法: {size!r}")
    patch = manifest.get("patch")
    if patch is not None:
        if not isinstance(patch, dict):
            raise ValueError("patch 必须是对象")
        normalize_relpath(patch.get("path") or "")
        digest = str(patch.get("sha256") or "").lower()
        if len(digest) != 64:
            raise ValueError("patch.sha256 不合法")


def verify_snapshot(
    source_dir: Path,
    manifest: Dict[str, Any],
    *,
    patch_root: Optional[Path] = None,
) -> Dict[str, Any]:
    """核对快照内容与清单是否一致。

    Args:
        source_dir: 源码目录（``manifest["files"]`` 的路径相对它）。
        patch_root: 补丁所在根（``manifest["patch"]["path"]`` 相对它）；
            默认取 ``source_dir`` 的上级目录。

    Returns:
        含 ``ok``／``missing``／``modified``／``extra``／``patch``／``checked`` 的字典；
        ``ok`` 只有在全部一致时才为 True。
    """
    validate_manifest(manifest)
    base = Path(source_dir)
    patch_base = Path(patch_root) if patch_root is not None else base.parent
    if not base.is_dir():
        return {
            "ok": False,
            "error": f"快照目录不存在: {base}",
            "missing": [item["path"] for item in manifest["files"]],
            "modified": [],
            "extra": [],
            "checked": 0,
        }
    missing: List[str] = []
    modified: List[Dict[str, Any]] = []
    checked = 0
    expected = {}
    for item in manifest["files"]:
        rel = normalize_relpath(item["path"])
        expected[rel] = item
        path = base / rel
        if not path.is_file():
            missing.append(rel)
            continue
        digest = sha256_file(path)
        size = int(path.stat().st_size)
        checked += 1
        if digest != item["sha256"] or size != item["size"]:
            modified.append({
                "path": rel,
                "expected_sha256": item["sha256"],
                "actual_sha256": digest,
                "expected_size": item["size"],
                "actual_size": size,
            })
    extra = [rel for rel in walk_source_files(base) if rel not in expected]

    patch_report: Optional[Dict[str, Any]] = None
    patch = manifest.get("patch")
    if isinstance(patch, dict):
        rel = normalize_relpath(patch["path"])
        path = patch_base / rel
        if not path.is_file():
            patch_report = {"ok": False, "path": rel, "error": "补丁文件缺失"}
        else:
            digest = sha256_file(path)
            patch_report = {
                "ok": digest == patch["sha256"],
                "path": rel,
                "expected_sha256": patch["sha256"],
                "actual_sha256": digest,
            }

    ok = (
        not missing
        and not modified
        and not extra
        and (patch_report is None or patch_report.get("ok") is True)
    )
    return {
        "ok": bool(ok),
        "root": str(base),
        "tag": manifest.get("tag"),
        "checked": checked,
        "expected_files": len(manifest["files"]),
        "missing": missing,
        "modified": modified,
        "extra": extra,
        "patch": patch_report,
    }


def format_report(result: Dict[str, Any], limit: int = 20) -> str:
    """把 verify_snapshot 结果压成终端可读的几行，长列表截断。"""
    if not result.get("ok") and result.get("error"):
        return f"FAIL {result['error']}"
    lines = [
        "{} 源码清单核对：{}/{} 个文件一致（tag={}）".format(
            "PASS" if result.get("ok") else "FAIL",
            result.get("checked", 0),
            result.get("expected_files", 0),
            result.get("tag"),
        )
    ]
    patch = result.get("patch")
    if patch is not None:
        lines.append(
            "  补丁 {}：{}".format(patch.get("path"), "一致" if patch.get("ok") else "不一致/缺失")
        )
    for key, label in (("missing", "缺失"), ("modified", "内容不符"), ("extra", "多出文件")):
        items = result.get(key) or []
        if not items:
            continue
        names = [item["path"] if isinstance(item, dict) else str(item) for item in items]
        lines.append(f"  {label} {len(names)} 个：")
        for name in names[:limit]:
            lines.append(f"    - {name}")
        if len(names) > limit:
            lines.append(f"    ...（还有 {len(names) - limit} 个）")
    return "\n".join(lines)


def summarize(manifest: Dict[str, Any]) -> str:
    """一行摘要，写进日志／证据索引。"""
    git = manifest.get("git") or {}
    return (
        "tag={tag} commit={commit} branch={branch} dirty={dirty} "
        "files={count} bytes={bytes} patch={patch}"
    ).format(
        tag=manifest.get("tag"),
        commit=str(git.get("head") or "-")[:12],
        branch=git.get("branch") or "-",
        dirty=git.get("dirty"),
        count=manifest.get("file_count"),
        bytes=manifest.get("total_bytes"),
        patch=(manifest.get("patch") or {}).get("sha256", "-")[:12],
    )
