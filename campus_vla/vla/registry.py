"""适配器注册表：换模型 = 改一个字符串。

用法：

    # my_model.py
    from .registry import register

    @register("my_model")
    class MyVLA:
        name = "my_model"
        ...

    # 命令行
    python scripts/run_demo.py --adapter my_model

新增模型不需要改任何既有文件——除了这里加一行 import（见 _load_builtin）。
"""

from __future__ import annotations

from typing import Any, Callable, Dict, List

_REGISTRY: Dict[str, type] = {}
_LOADED = False


def register(name: str) -> Callable[[type], type]:
    """把适配器类登记到名字下。"""

    def _deco(cls: type) -> type:
        if name in _REGISTRY:
            raise ValueError(f"适配器名重复: {name!r}")
        cls.name = name
        _REGISTRY[name] = cls
        return cls

    return _deco


def _load_builtin() -> None:
    """导入内置适配器以触发注册。

    ★ 新写的适配器如果放在 campus_vla/vla/ 下，记得在这里加一行 import，
      否则 --adapter <名字> 会报「没有这个适配器」。
    """
    global _LOADED
    if _LOADED:
        return
    from . import mock  # noqa: F401  导入即注册
    from . import rule_yolo  # noqa: F401  YOLO + 固定规则
    from . import rule_temporal  # noqa: F401  YOLO + 多目标短窗 Track + 固定规则
    # 端到端轨迹模型：需要注入 planner 才能跑（模型在 GPU 环境里），
    # 但 import 是安全的——不在构造期加载权重。
    from . import unidrivevla  # noqa: F401  UniDriveVLA 轨迹 → Action

    _LOADED = True


def available() -> List[str]:
    """列出所有可用适配器名。"""
    _load_builtin()
    return sorted(_REGISTRY)


def build(name: str, **kwargs: Any):
    """按名字构造适配器。未知名字直接报错并列出可选项。"""
    _load_builtin()
    if name not in _REGISTRY:
        raise KeyError(f"没有名为 {name!r} 的适配器，可选: {available()}")
    return _REGISTRY[name](**kwargs)
