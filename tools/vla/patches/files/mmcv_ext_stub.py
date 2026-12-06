"""NOTE(vla-patch): mmcv._ext 的**空壳**，不是编译产物。

mmcv 1.x 的 ops 在导入期就断言扩展符号存在；而 mmdet 的部分模块
（例如 ``core/bbox/samplers/score_hlr_sampler.py``）会 ``from mmcv.ops import nms_match``，
所以没有 CUDA 扩展时**连 import mmdet 都会失败**，尽管推理路径从不调用这些算子。

本垫片让导入期的 ``hasattr`` 全部通过；一旦真被调用就抛 ``RuntimeError``。
宁可炸得响，也不要静默给出没算过的结果。
"""


def __getattr__(name):
    def _not_compiled(*args, **kwargs):
        raise RuntimeError(
            "mmcv._ext.%s 未编译（当前环境没有 CUDA 扩展）。"
            "推理路径不应调用 mmcv 算子；走到这里说明需要真正的 mmcv-full 构建。" % name
        )

    _not_compiled.__name__ = name
    return _not_compiled
