"""NOTE(vla-patch): deformable_aggregation 扩展的**空壳**，不是编译产物。

``ops/__init__.py`` 在导入期就 ``from .deformable_aggregation import ...``，后者又
``from . import deformable_aggregation_ext`` —— 于是没有编译扩展时，连
``from ...ops import feature_maps_format``（ego/instance_bank.py 用的纯 Python 工具）
都会失败，而这跟用不用算子毫无关系。

本垫片让导入通过；``use_deformable_func=False`` 时这些 kernel 永远不会被调用，
一旦真调用就抛错并说明该改哪个开关。
"""


def __getattr__(name):
    def _not_compiled(*args, **kwargs):
        raise RuntimeError(
            "deformable_aggregation_ext.%s 未编译（当前环境没有 CUDA 扩展）。"
            "config 里 use_deformable_func 应为 False；若为 True 请改用纯 torch 分支。" % name
        )

    _not_compiled.__name__ = name
    return _not_compiled
