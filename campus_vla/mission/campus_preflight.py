"""校园验收预检：把「能不能开始跑」拆成可核对的小项。

拿到 GPU 后的第一件事不是跑任务，而是确认地图、校巴、模型、路线库和录屏工具
都在位。任何一项不对都应停下（规划 §八：预检失败就停止后续测试）。这里尽量把
不依赖 CARLA 的部分做成纯函数，便于离线测试；真实地图／蓝图检查在
``scripts/preflight_campus.py`` 里连接服务端完成。

设计口径
--------
- 每一项返回 ``{name, ok, detail}``，失败不抛错、不短路，一次报全；
- 「权重存在」不等于「能加载」，所以模型项只证明文件在、路径不是空；
- 路线库必须带 ``library_version``、``version``、``source`` 与文件 SHA-256，
  站点库必须给出 ``verified`` 计数——校园验收要 ``--require-verified-stations``。
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import shutil
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

#: 真实 Qwen 规划需要的运行时依赖。
QWEN_DEPENDENCIES = ("torch", "transformers", "qwen_vl_utils")

#: 底层安全层需要的依赖。
SAFETY_DEPENDENCIES = ("numpy", "cv2", "yaml")

#: 录屏／截图工具候选。
SCREEN_TOOLS = ("ffmpeg", "obs64")


def _item(name: str, ok: bool, detail: Any) -> Dict[str, Any]:
    return {"name": name, "ok": bool(ok), "detail": detail}


def check_dependencies(
    names: Sequence[str] = (*QWEN_DEPENDENCIES, *SAFETY_DEPENDENCIES),
) -> Dict[str, Any]:
    """按模块名检查能否 import；返回逐项结果。"""
    found = {}
    for name in names:
        try:
            found[name] = importlib.util.find_spec(name) is not None
        except (ImportError, ValueError, ModuleNotFoundError):
            found[name] = False
    missing = [name for name, ok in found.items() if not ok]
    return _item("python_dependencies", not missing, {"found": found, "missing": missing})


def check_weight_file(path: Optional[str], label: str, min_bytes: int = 1) -> Dict[str, Any]:
    """权重文件必须存在且非空；返回大小与 SHA-256 前缀便于写入证据。"""
    if not path:
        return _item(label, False, {"path": None, "reason": "未提供路径"})
    file = Path(path)
    if not file.is_file():
        return _item(label, False, {"path": str(file), "reason": "文件不存在"})
    size = int(file.stat().st_size)
    if size < max(1, int(min_bytes)):
        return _item(label, False, {"path": str(file), "size": size, "reason": "文件过小"})
    digest = hashlib.sha256()
    with open(file, "rb") as fp:
        for chunk in iter(lambda: fp.read(1 << 20), b""):
            digest.update(chunk)
    return _item(
        label,
        True,
        {"path": str(file), "size": size, "sha256": digest.hexdigest()},
    )


def check_model_cache(path: Optional[str], model_id: str) -> Dict[str, Any]:
    """本地模型目录／缓存：禁止运行时静默联网换模型。"""
    if not path:
        return _item(
            "qwen_model_cache",
            False,
            {"model_id": model_id, "path": None, "reason": "未提供本地权重目录"},
        )
    base = Path(path)
    if not base.exists():
        return _item("qwen_model_cache", False, {"path": str(base), "reason": "目录不存在"})
    has_config = (base / "config.json").is_file()
    has_weights = any(
        child.suffix in (".safetensors", ".bin") for child in base.glob("*")
    )
    return _item(
        "qwen_model_cache",
        has_config and has_weights,
        {
            "path": str(base),
            "model_id": model_id,
            "config_json": has_config,
            "weights": has_weights,
        },
    )


def check_screen_tool() -> Dict[str, Any]:
    """检查录屏工具；没有就必须人工开录，不能写成「录屏完成」。"""
    found = {name: shutil.which(name) or shutil.which(name + ".exe") for name in SCREEN_TOOLS}
    available = {name: path for name, path in found.items() if path}
    return _item(
        "screen_recorder",
        bool(available),
        {
            "available": available,
            "hint": None if available else "没有 ffmpeg/OBS：必须人工开始录屏并记录",
        },
    )


def check_registry_files(
    routes_path: str,
    stations_path: str,
    required_plan_path: Optional[str] = None,
) -> Dict[str, Any]:
    """加载路线／站点库与必需计划，核对版本、来源、哈希与 verified 状态。"""
    from ..traj import RouteLibrary, StationLibrary
    from .schema import MissionPlanParser

    details: Dict[str, Any] = {}
    ok = True
    try:
        raw = Path(routes_path).read_bytes()
        data = json.loads(raw.decode("utf-8"))
        routes = RouteLibrary.from_dict(data)
        describe = routes.describe()
        route_rows = describe.get("routes") or {}
        missing_source = [
            route_id for route_id, item in route_rows.items() if not item.get("source")
        ]
        details["routes"] = {
            "path": str(routes_path),
            "sha256": hashlib.sha256(raw).hexdigest(),
            "library_version": describe.get("library_version"),
            "route_ids": list(routes.ids()),
            "routes_without_source": missing_source,
        }
        if missing_source:
            ok = False
    except (OSError, ValueError, TypeError, UnicodeError) as exc:
        ok = False
        details["routes"] = {"path": routes_path, "error": f"{type(exc).__name__}: {exc}"}
        routes = None

    try:
        raw = Path(stations_path).read_bytes()
        data = json.loads(raw.decode("utf-8"))
        stations = StationLibrary.from_dict(data, routes)
        station_rows = (stations.describe() or {}).get("stations") or {}
        verified = [sid for sid, item in station_rows.items() if item.get("verified")]
        details["stations"] = {
            "path": str(stations_path),
            "sha256": hashlib.sha256(raw).hexdigest(),
            "count": len(station_rows),
            "verified": verified,
            "require_verified": stations.require_verified,
        }
        if stations.require_verified and len(verified) != len(station_rows):
            ok = False
    except (OSError, ValueError, TypeError, UnicodeError, KeyError) as exc:
        ok = False
        details["stations"] = {"path": stations_path, "error": f"{type(exc).__name__}: {exc}"}

    if required_plan_path:
        try:
            raw = Path(required_plan_path).read_bytes()
            parsed = MissionPlanParser().parse(raw.decode("utf-8"))
            details["required_plan"] = {
                "path": str(required_plan_path),
                "sha256": hashlib.sha256(raw).hexdigest(),
                "plan": parsed.canonical(),
            }
        except (OSError, ValueError, UnicodeError) as exc:
            ok = False
            details["required_plan"] = {
                "path": required_plan_path,
                "error": f"{type(exc).__name__}: {exc}",
            }
    return _item("route_station_libraries", ok, details)


def check_source_manifest(manifest_path: Optional[str], source_dir: Optional[str] = None) -> Dict[str, Any]:
    """核对冻结源码清单；云端第一道闸门。"""
    if not manifest_path:
        return _item("source_manifest", False, {"reason": "未提供冻结源码清单"})
    from ..source_freeze import format_report, load_manifest, verify_snapshot

    try:
        manifest = load_manifest(Path(manifest_path))
    except (OSError, ValueError, UnicodeError) as exc:
        return _item(
            "source_manifest", False,
            {"path": manifest_path, "error": f"{type(exc).__name__}: {exc}"},
        )
    root = Path(source_dir) if source_dir else Path(manifest_path).parent / "source"
    result = verify_snapshot(root, manifest, patch_root=Path(manifest_path).parent)
    return _item(
        "source_manifest",
        bool(result.get("ok")),
        {
            "tag": manifest.get("tag"),
            "commit": (manifest.get("git") or {}).get("head"),
            "report": format_report(result),
            "missing": result.get("missing"),
            "modified": result.get("modified"),
            "extra": result.get("extra"),
            "patch": result.get("patch"),
        },
    )


def check_scenario_files(names: Sequence[str], root: Optional[Path] = None) -> Dict[str, Any]:
    """校园场景文件是否存在（名字写错时在预检就暴露）。"""
    base = Path(root) if root is not None else Path(__file__).resolve().parents[2] / "scenarios"
    missing = [name for name in names if not (base / f"{name}.yaml").is_file()]
    return _item("scenario_files", not missing, {"root": str(base), "missing": missing})


def run_all(checks: Sequence[Dict[str, Any]]) -> bool:
    return all(item.get("ok") for item in checks)


def format_checks(checks: Sequence[Dict[str, Any]]) -> str:
    lines = []
    for item in checks:
        mark = "PASS" if item.get("ok") else "FAIL"
        lines.append(f"[{mark}] {item['name']}")
        detail = item.get("detail")
        if not item.get("ok") and isinstance(detail, dict):
            for key, value in detail.items():
                lines.append(f"       {key}: {value}")
    return "\n".join(lines)
