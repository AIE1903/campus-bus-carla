"""校园验收证据打包：把「这次到底跑了什么」收成一个带哈希的 ZIP。

规划 §七要求每轮回传：实际命令、run_id、代码提交与补丁哈希、地图／车辆／场景、
路线库版本与哈希、Qwen 原文与解析、逐帧记录、录屏截图、失败项清单。这些散落在
``runs/<run_id>/``、``runs/batches/<batch_id>/``、冻结源码目录和录屏文件里，
手工收容易漏、也容易把失败 run 删掉。这个模块负责：

1. 按白名单收文件（失败 run 同样保留，不删除、不改写）；
2. 逐文件算 SHA-256 写进 ``index.json``；
3. 写 ``MANIFEST.sha256``；
4. 打 ZIP 并对 ZIP 本身算 SHA-256。

本模块只做文件操作，不启动 CARLA、不读录像内容。
"""

from __future__ import annotations

import hashlib
import json
import shutil
import time
import zipfile
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence

from .source_freeze import MANIFEST_KIND as SOURCE_MANIFEST_KIND
from .source_freeze import sha256_file

#: 每个 run 必须收集的记录文件（存在才收，缺失会写进 ``missing``）。
RUN_FILES = (
    "meta.json",
    "summary.json",
    "frames.jsonl",
    "missions.jsonl",
    "inferences.jsonl",
    "events.jsonl",
)
OPTIONAL_RUN_FILES = ("qwen-worker.log",)

#: 默认收的图片目录：计划依据图必须收；逐帧／推理图默认不收（体积大）。
DEFAULT_IMAGE_DIRS = ("mission_images",)

#: 可选的大体积图片目录（``--include-images`` 时全收）。
EXTRA_IMAGE_DIRS = ("images", "inference_images", "bev")

#: 批次目录里要收的文件。
BATCH_FILES = ("manifest.json",)
BATCH_GLOBS = ("*.log",)


def _rel(path: Path, root: Path) -> str:
    return path.resolve().relative_to(root.resolve()).as_posix()


def _collect_run(run_dir: Path, target_root: Path, include_images: bool) -> Dict[str, Any]:
    """收一个 run 目录；返回记录与「缺了哪些必需文件」。"""
    run_dir = Path(run_dir)
    destination = target_root / "runs" / run_dir.name
    destination.mkdir(parents=True, exist_ok=True)
    missing: List[str] = []
    files: List[str] = []
    for name in (*RUN_FILES, *OPTIONAL_RUN_FILES):
        source = run_dir / name
        if source.is_file():
            shutil.copy2(source, destination / name)
            files.append(name)
        elif name in RUN_FILES and name != "inferences.jsonl":
            # inferences 只在有推理时才有意义；其余缺失都记下来。
            missing.append(name)
    image_dirs = list(DEFAULT_IMAGE_DIRS)
    if include_images:
        image_dirs.extend(EXTRA_IMAGE_DIRS)
    image_counts: Dict[str, int] = {}
    for name in image_dirs:
        source_dir = run_dir / name
        if not source_dir.is_dir():
            continue
        count = 0
        for source in sorted(source_dir.rglob("*")):
            if not source.is_file():
                continue
            relative = source.resolve().relative_to(source_dir.resolve())
            target = destination / name / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
            count += 1
            files.append(f"{name}/{relative.as_posix()}")
        image_counts[name] = count
    summary: Dict[str, Any] = {}
    summary_path = destination / "summary.json"
    if summary_path.is_file():
        try:
            summary = json.loads(summary_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            summary = {}
    mission = summary.get("mission") or {}
    return {
        "run_id": run_dir.name,
        "files": files,
        "missing": missing,
        "images": image_counts,
        "mission_state": mission.get("final_state"),
        "mission_succeeded": mission.get("mission_succeeded"),
        "collision": mission.get("collision"),
        "plan_error": mission.get("plan_error"),
        "stop_reason": mission.get("stop_reason"),
        "map": (summary or {}).get("town"),
        "image_writer": summary.get("image_writer"),
    }


def _collect_batch(batch_dir: Path, target_root: Path) -> Dict[str, Any]:
    batch_dir = Path(batch_dir)
    destination = target_root / "batch" / batch_dir.name
    destination.mkdir(parents=True, exist_ok=True)
    files: List[str] = []
    manifest: Dict[str, Any] = {}
    for name in BATCH_FILES:
        source = batch_dir / name
        if source.is_file():
            shutil.copy2(source, destination / name)
            files.append(name)
    for pattern in BATCH_GLOBS:
        for source in sorted(batch_dir.glob(pattern)):
            if source.is_file():
                shutil.copy2(source, destination / source.name)
                files.append(source.name)
    manifest_path = destination / "manifest.json"
    if manifest_path.is_file():
        try:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            manifest = {}
    return {
        "batch_id": manifest.get("batch_id"),
        "suite": manifest.get("suite"),
        "status": manifest.get("status"),
        "all_ok": manifest.get("all_ok"),
        "files": files,
        "failed_cases": [
            {"id": case.get("id"), "failures": case.get("failures")}
            for case in manifest.get("cases") or []
            if case.get("failures")
        ],
    }


def _collect_source(manifest_path: Path, target_root: Path) -> Dict[str, Any]:
    """只收清单与补丁，不收整棵源码树（源码另有 source/ 目录）。"""
    manifest_path = Path(manifest_path)
    data = json.loads(manifest_path.read_text(encoding="utf-8"))
    if data.get("kind") != SOURCE_MANIFEST_KIND:
        raise ValueError(f"不是源码冻结清单: {manifest_path}")
    destination = target_root / "source"
    destination.mkdir(parents=True, exist_ok=True)
    shutil.copy2(manifest_path, destination / "manifest.json")
    files = ["manifest.json"]
    patch = data.get("patch") or {}
    patch_path = manifest_path.parent / str(patch.get("path") or "")
    if patch and patch_path.is_file():
        shutil.copy2(patch_path, destination / "uncommitted.patch")
        files.append("uncommitted.patch")
    return {
        "tag": data.get("tag"),
        "commit": (data.get("git") or {}).get("head"),
        "dirty": (data.get("git") or {}).get("dirty"),
        "patch_sha256": patch.get("sha256"),
        "files": files,
    }


def _hash_tree(root: Path) -> List[Dict[str, Any]]:
    entries: List[Dict[str, Any]] = []
    for path in sorted(Path(root).rglob("*")):
        if not path.is_file():
            continue
        entries.append({
            "path": _rel(path, root),
            "sha256": sha256_file(path),
            "size": int(path.stat().st_size),
        })
    return entries


def _write_sha_manifest(staging: Path) -> Path:
    lines = [
        "%s  %s" % (entry["sha256"], entry["path"]) for entry in _hash_tree(staging)
        if entry["path"] != "MANIFEST.sha256"
    ]
    path = staging / "MANIFEST.sha256"
    path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
    return path


def pack_evidence(
    *,
    tag: str,
    out_dir: Path,
    run_dirs: Sequence[Path] = (),
    batch_dirs: Sequence[Path] = (),
    batch_dir: Optional[Path] = None,
    source_manifest: Optional[Path] = None,
    preflight_report: Optional[Path] = None,
    video: Optional[Path] = None,
    screenshots: Optional[Path] = None,
    include_images: bool = False,
    notes: Optional[str] = None,
    created_at: Optional[float] = None,
) -> Dict[str, Any]:
    """收齐证据并压成 ``<out_dir>/<tag>.zip``；返回索引与哈希信息。"""
    if not str(tag).strip():
        raise ValueError("tag 不能为空")
    if not run_dirs and batch_dir is None and not batch_dirs:
        raise ValueError("至少要给一个 run 目录或批次目录")
    out = Path(out_dir)
    staging = out / tag
    if staging.exists():
        shutil.rmtree(staging)
    staging.mkdir(parents=True)

    stamp = time.time() if created_at is None else float(created_at)
    index: Dict[str, Any] = {
        "schema_version": 1,
        "kind": "campus-evidence",
        "tag": tag,
        "created_at": stamp,
        "created_at_iso": time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(stamp)),
        "notes": notes,
        "runs": [],
        "source": None,
        "batch": None,
        "batches": [],
        "preflight": None,
        "video": None,
        "screenshots": None,
    }

    for run_dir in run_dirs:
        index["runs"].append(_collect_run(Path(run_dir), staging, include_images))
    all_batches = list(batch_dirs)
    if batch_dir is not None:
        all_batches.append(Path(batch_dir))
    for item in all_batches:
        index["batches"].append(_collect_batch(Path(item), staging))
    if index["batches"]:
        index["batch"] = index["batches"][0]
    if source_manifest is not None:
        index["source"] = _collect_source(Path(source_manifest), staging)
    if preflight_report is not None:
        source = Path(preflight_report)
        if source.is_file():
            (staging / "preflight.json").write_text(
                source.read_text(encoding="utf-8"), encoding="utf-8"
            )
            index["preflight"] = {"file": "preflight.json", "sha256": sha256_file(source)}
    if video is not None:
        source = Path(video)
        if source.is_file():
            target = staging / ("video" + (source.suffix or ".mp4"))
            shutil.copy2(source, target)
            index["video"] = {
                "file": target.name,
                "sha256": sha256_file(target),
                "size": int(target.stat().st_size),
            }
    if screenshots is not None:
        source = Path(screenshots)
        if source.is_dir():
            destination = staging / "screenshots"
            destination.mkdir(parents=True)
            count = 0
            for item in sorted(source.iterdir()):
                if item.is_file():
                    shutil.copy2(item, destination / item.name)
                    count += 1
            index["screenshots"] = {"dir": "screenshots", "count": count}

    index["files"] = _hash_tree(staging)
    (staging / "index.json").write_text(
        json.dumps(index, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    _write_sha_manifest(staging)

    zip_path = out / f"{tag}.zip"
    if zip_path.exists():
        zip_path.unlink()
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(staging.rglob("*")):
            if path.is_file():
                archive.write(path, _rel(path, out))
    digest = sha256_file(zip_path)
    (out / f"{tag}.zip.sha256").write_text(
        f"{digest}  {zip_path.name}\n", encoding="utf-8"
    )
    index["zip"] = {
        "path": str(zip_path),
        "sha256": digest,
        "size": int(zip_path.stat().st_size),
        "files": len(index["files"]) + 2,
    }
    (staging / "index.json").write_text(
        json.dumps(index, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    return index
