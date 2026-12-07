"""场景文件的读取。

场景是「考卷」：定义在什么路况下、放什么障碍物、期望系统表现如何。
评估按 run 的 meta.json 里的 scenario 名找到对应文件，比对 expect 块。
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Optional

from .config import SCENARIOS_DIR


def load(name: str, root: Path = SCENARIOS_DIR) -> Dict[str, Any]:
    """读 scenarios/<name>.yaml。

    Raises:
        FileNotFoundError: 场景不存在（不静默当成「没有期望」）。
        ValueError: 文件里的 name 与文件名不一致。
    """
    import yaml

    path = Path(root) / f"{name}.yaml"
    if not path.exists():
        raise FileNotFoundError(f"找不到场景文件: {path}")

    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if data.get("name") != name:
        raise ValueError(f"{path.name} 里的 name={data.get('name')!r} 与文件名不一致")
    return data


def expect_of(name: str, root: Path = SCENARIOS_DIR) -> Optional[Dict[str, Any]]:
    """只取 expect 块；场景不存在时返回 None（评估照算，只是没有期望校验）。"""
    try:
        return load(name, root).get("expect")
    except FileNotFoundError:
        return None


def _split_path(path: str):
    """把 "targets[1].offset_m" 拆成 ["targets", 1, "offset_m"]。"""
    parts = []
    for chunk in path.split("."):
        if not chunk:
            continue
        name, _, rest = chunk.partition("[")
        if name:
            parts.append(name)
        if rest:
            index = rest.rstrip("]")
            parts.append(int(index))
    return parts


def apply_overrides(spec: dict, overrides) -> dict:
    """按点号路径就地改场景 dict；返回同一个 dict。

    支持 ``targets[1].trigger_ego_progress_m=25`` 这种写法，值按 YAML 解析
    （整数/浮点/布尔/字符串），方便验收矩阵复用同一份场景文件。
    """
    import copy

    import yaml

    spec = copy.deepcopy(spec)
    for item in overrides or []:
        key, _, raw = item.partition("=")
        if not key or not _:
            raise ValueError("override 需要 key=value 形式：%r" % item)
        value = yaml.safe_load(raw)
        parts = _split_path(key)
        node = spec
        for part in parts[:-1]:
            node = node[part]
        node[parts[-1]] = value
    return spec


def load_with_overrides(name: str, overrides, root: Path = SCENARIOS_DIR) -> dict:
    return apply_overrides(load(name, root), overrides)
