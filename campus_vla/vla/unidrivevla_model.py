"""把 UniDriveVLA 的 mmdet 模型包成 ``Planner``，供 ``UniDriveVLAAdapter`` 注入。

分工：``unidrivevla.py`` 只负责「轨迹 → Action」的契约转换，**不在构造期加载权重**；
真模型只存在于有 GPU 与权重的机器上，所以这里把 ``torch`` / ``mmcv`` / 项目仓库的
import 全部推迟到第一次 ``plan()``。

用法：

    from campus_vla.vla.unidrivevla_model import UniDriveVLAPlanner
    from campus_vla.vla.registry import build

    planner = UniDriveVLAPlanner(
        repo=r"C:\\vla\\unidrivevla",
        vlm=r"C:\\vla\\unidrivevla\\qwenvl3",
        ckpt=r"C:\\vla\\ckpt\\UniDriveVLA_Stage3_Bench2drive_2B.pt",
        device="cuda",
    )
    adapter = build("unidrivevla", planner=planner)

踩过的坑（都在 ``tools/vla/probe_forward.py`` 里验过，这里照抄）：

* **不能**直接 ``import projects.mmdet3d_plugin``：顶层 ``__init__`` 会
  ``from .datasets import *``，那条链硬 import ``deepspeed`` / ``IPython`` 等与建模
  无关的包，整个 import 会炸。塞两个「假父包」，让 ``__path__`` 存在但 ``__init__``
  不执行，然后只 import ``projects.mmdet3d_plugin.models`` 触发注册。
* 官方 ckpt 是 DeepSpeed 格式，权重在 ``ckpt["module"]``（也可能包成 ``state_dict``）。
  不解包的话 mmcv 只打一行 missing keys 就继续，planning head 静默保持随机。
  ``torch.load`` 用 ``mmap=True, weights_only=False``：5.6 GB 的 ckpt 不开 mmap 会多占
  同样多的常驻内存。
* 混合精度：VLM bf16、其余 fp32，必须 ``torch.autocast``；``ego_status`` 要留 fp32，
  否则运动头报 ``mat1 and mat2 must have the same dtype``。
* **输入是 BGR 不是 RGB**：模型内部会做 ``imgs[:, :, [2, 1, 0], :, :]`` 把 BGR 翻成
  RGB，官方 agent 也显式 ``cv2.cvtColor(..., COLOR_RGB2BGR)``；本仓库传感器给的是
  RGB，所以进模型前必须自己翻一次，否则红蓝互换。
* 输出取 ``out[0]["img_bbox"]["final_planning"]``，形状 ``(6, 2)``，累计点，
  y 前向 / x 侧向。

已经接上（12-12）：

* ``projection_mat`` 用 ``sim.camera_specs`` 的真实内外参算成 lidar2img，见
  ``camera_projection``。不传 ``camera_specs`` 才退回单位阵，且会在
  ``load_report["projection"]`` 里标出来。
* ``ego_status`` 按 Bench2Drive 训练口径填
  ``[speed, acc_x, acc_y, angvel_x, angvel_y, steer]``。前三项会以文本形式进
  prompt，所以「车在动却报 0 m/s」是实打实的错误条件，不是中性默认值。

已知边界（写进验收口径，不要当成精度结论）：

* ``ego_motion`` / ``T_global`` / ``T_global_inv`` 仍是单位阵。官方 agent 给的是
  带历史帧间位姿增量的版本，这条还没接。
* 相机 rig 本身与 Bench2Drive 训练分布差异较大（自定义六机位、FOV 110°、
  640×360 升采样到 960×544），投影矩阵接对不等于视觉先验对得上。
* 当前用途是**打通闭环链路并逐项消除明显的 conditioning 缺陷**，不是复现官方指标。
"""

from __future__ import annotations

import math
import os
import sys
import time
import types
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from .camera_projection import projection_matrices

#: 官方六路在自车系里的位置名，按模型输入通道顺序排列。
#: 直接复用适配器侧的常量，避免这里和那里各写一份、漂移了没人发现。
from .unidrivevla import DEFAULT_CAMERA_ORDER as CAMERA_ORDER
from .unidrivevla import UNIDRIVEVLA_CAMERA_MAP

#: 上一次在 RTX 5060 Ti 上实测的输出形状，用来自检。
EXPECTED_SHAPE: Tuple[int, int] = (6, 2)

#: 缺失张量超过这个数说明整块没载入，直接拒跑 —— 宁可报错也不要开着一辆
#: planning head 随机的车去撞东西。
MAX_MISSING_KEYS = 100

#: 配置在仓库里的相对路径（相对 ``<repo>/Bench2Drive``）。
DEFAULT_CONFIG = "projects/configs/unidrivevla_b2d_stage2_unified_2b.py"

#: ``gt_ego_fut_cmd`` 是 6 维 one-hot，语义取自模型侧 ``idx2cmd``：
#: 0=TURN LEFT, 1=TURN RIGHT, 2=GO STRAIGHT。固定路线直行取 index 2。
#: 注意：写成 index 0 会被读成「左转」，planning head 会照着转弯生成轨迹。
GO_STRAIGHT_CMD_INDEX = 2


def unwrap_checkpoint(raw: Any) -> Dict[str, Any]:
    """把各种包装拆成顶层 state_dict，并统一去掉 ``module.`` 前缀。"""
    if isinstance(raw, dict) and "state_dict" in raw:
        sd = raw["state_dict"]
    elif isinstance(raw, dict) and "module" in raw:
        sd = raw["module"]
    else:
        sd = raw
    if isinstance(sd, dict):
        sd = {
            (k[len("module."):] if k.startswith("module.") else k): v
            for k, v in sd.items()
        }
    return sd


def _coerce_ego_status(ego_status: Optional[Sequence[float]]) -> List[float]:
    """把外部给的 ego_status 规整成 6 维 float 列表。

    长度不对**直接抛**：6 维是模型契约，少一维会让 planning head 的形状校验
    或 prompt 格式化出错；静默补 0 会把「接错了」伪装成「车停着」，那是最难
    查的一类错。
    """
    if ego_status is None:
        return [0.0] * 6
    values = [float(value) for value in ego_status]
    if len(values) != 6:
        raise ValueError("ego_status 必须是 6 维，得到 %d 维" % len(values))
    for index, value in enumerate(values):
        if not math.isfinite(value):
            raise ValueError("ego_status[%d] 不是有限数：%r" % (index, value))
    return values


def _install_fake_projects_packages(projects_dir: str) -> None:
    """让 ``projects.mmdet3d_plugin.models`` 可 import，但不执行顶层 ``__init__``。

    顶层 ``__init__`` 会 ``from .datasets import *`` / ``from .apis import *``，那条链
    需要 ``deepspeed``、``IPython``、``nuscenes-devkit`` 等与建模无关的包。塞两个只有
    ``__path__`` 的假模块，import 只落到 ``models`` 子包上。
    """
    if "projects" not in sys.modules:
        proj = types.ModuleType("projects")
        proj.__path__ = [projects_dir]
        sys.modules["projects"] = proj
    if "projects.mmdet3d_plugin" not in sys.modules:
        plugin = types.ModuleType("projects.mmdet3d_plugin")
        plugin.__path__ = [os.path.join(projects_dir, "mmdet3d_plugin")]
        sys.modules["projects.mmdet3d_plugin"] = plugin


class UniDriveVLAPlanner:
    """``Planner`` 协议的真模型实现。

    Args:
        repo: UniDriveVLA 仓库根（其下有 ``Bench2Drive/``）。相对路径会先 abspath。
        vlm: Qwen3-VL 权重目录，会写进 ``VLM_PRETRAINED_PATH``。
        ckpt: Stage3 checkpoint。``None`` 时只有在 ``allow_random=True`` 下才继续，
            且那种模式下的轨迹不能进任何成绩表。
        device: ``cuda`` 或 ``cpu``。CPU 单帧实测 438 s，闭环里不可用。
        height / width: 送进模型的图像尺寸。默认 544×960，与 12-07 那次前向一致。
        allow_random: 没给 ckpt 时是否允许继续。默认 False。
    """

    def __init__(
        self,
        repo: str,
        vlm: str = "",
        ckpt: Optional[str] = None,
        *,
        device: str = "cuda",
        height: int = 544,
        width: int = 960,
        allow_random: bool = False,
        seed: Optional[int] = 0,
        config: str = DEFAULT_CONFIG,
        camera_specs: Optional[Sequence[Any]] = None,
    ) -> None:
        # 全部 abspath：加载过程会 chdir 到 Bench2Drive，相对路径届时会按新 cwd 解析。
        self._repo = os.path.abspath(repo)
        self._vlm = os.path.abspath(vlm) if vlm else ""
        self._ckpt = os.path.abspath(ckpt) if ckpt else None
        self._device = device
        self._height = int(height)
        self._width = int(width)
        self._config = config
        self._allow_random = bool(allow_random)
        #: 每次前向之前重设的随机种子。**这个 checkpoint 在 eval 模式下前向
        #: 仍有 RNG 消费**：不设种子时同一输入连跑 4 次，末点纵向坐标极差
        #: 3.05 m；每次前向之前 ``manual_seed(0)`` 后极差降到 0.059 m（残余
        #: 来自 CuBLAS 的非确定性）。
        #:
        #: 固定种子不是"修好模型"，只是把评测从**不可复现**变成可复现——
        #: 我们每次抽同一个样本。没有这一步，任何 conditioning 改动的效果都会
        #: 被 3 m 量级的抖动淹没。设成 ``None`` 可以关掉（回到原始行为）。
        self._seed = None if seed is None else int(seed)
        #: 六路相机安装参数。给了才算得出真实 ``projection_mat``；不给就退回
        #: 单位阵（等于告诉模型「六路都在原点直看前方」），只在纯结构自检时用。
        self._camera_specs = tuple(camera_specs) if camera_specs else ()
        self._projection_cache: Optional[Any] = None
        self._model = None
        self._torch = None
        self._load_report: Dict[str, Any] = {}
        #: 加载失败的异常。缓存它，避免每一步都重试一次（历史上会每帧重插 sys.path）。
        self._load_error: Optional[BaseException] = None
        #: 最近一次 ``plan()`` 的耗时（秒），诊断用。
        self.last_seconds: float = 0.0
        #: 累计调用次数。
        self.calls: int = 0

    # ------------------------------------------------------------------ 加载
    @property
    def load_report(self) -> Dict[str, Any]:
        """加载自检结果。没加载过就是空字典。"""
        return dict(self._load_report)

    def _ensure_loaded(self) -> None:
        if self._model is not None:
            return
        if self._load_error is not None:
            # 已经失败过一次：原样抛出，不重试。否则 700 帧会重试 700 次。
            raise self._load_error

        try:
            self._load()
        except BaseException as exc:
            self._load_error = exc
            raise

    def _load(self) -> None:
        root = os.path.join(self._repo, "Bench2Drive")
        if not os.path.isdir(root):
            raise RuntimeError(
                "找不到 Bench2Drive：%s（--vla-repo 应指向 unidrivevla 根目录）" % root
            )

        # cfg 里用的是相对路径，必须先把工作目录切过去；结束后切回来。
        # 注意：这是进程级副作用，模型构建期间主线程的 cwd 也会被改，所以
        # ``__init__`` 已经把 ckpt/vlm 全 abspath 了，不依赖这里。
        prev_cwd = os.getcwd()
        if self._vlm:
            os.environ["VLM_PRETRAINED_PATH"] = self._vlm
        os.environ["PROJECT_DIR"] = root
        if root not in sys.path:
            sys.path.insert(0, root)
        os.chdir(root)
        try:
            import torch
            from mmcv import Config
            from mmdet.models import build_detector

            _install_fake_projects_packages(os.path.join(root, "projects"))
            import projects.mmdet3d_plugin.models  # noqa: F401  触发注册

            cfg = Config.fromfile(self._config)
            model = build_detector(cfg.model, train_cfg=None, test_cfg=cfg.get("test_cfg"))
            n_params = sum(p.numel() for p in model.parameters()) / 1e6

            missing: List[str] = []
            unexpected: List[str] = []
            if self._ckpt is None:
                if not self._allow_random:
                    raise RuntimeError(
                        "没有 checkpoint。闭环里不能用随机权重的 planning head —— "
                        "要只验形状请显式传 allow_random=True。"
                    )
            else:
                if not os.path.isfile(self._ckpt):
                    raise RuntimeError("checkpoint 不存在：%s" % self._ckpt)
                raw = torch.load(
                    self._ckpt, map_location="cpu", mmap=True, weights_only=False
                )
                sd = unwrap_checkpoint(raw)
                incompatible = model.load_state_dict(sd, strict=False)
                missing = list(incompatible.missing_keys)
                unexpected = list(incompatible.unexpected_keys)
                del raw, sd
                if len(missing) > MAX_MISSING_KEYS:
                    raise RuntimeError(
                        "缺失 %d 个张量，planning head 很可能没载入（历史事故）。"
                        "前几个：%r" % (len(missing), missing[:5])
                    )

            model = model.to(self._device).eval()
            self._torch = torch
            self._model = model
            # 没给 ckpt 时 missing/unexpected 记为 None —— 0 会被误读成「权重全载入」。
            loaded = self._ckpt is not None
            self._load_report = {
                "params_M": round(n_params, 1),
                "missing": len(missing) if loaded else None,
                "unexpected": len(unexpected) if loaded else None,
                "weights": "checkpoint" if loaded else "random",
                "device": self._device,
                "img_wh": [self._width, self._height],
                "config": self._config,
                "ckpt": self._ckpt,
                # "specs" 才代表 projection_mat 是真实投影；"identity" 是降级态，
                # 验收记录里必须能一眼看出来跑的是哪一种。
                "projection": "specs" if self._camera_specs else "identity",
                # 非 None 表示每次前向都重设了这个种子，结果可复现。
                "seed": self._seed,
            }
        finally:
            os.chdir(prev_cwd)

    # ------------------------------------------------------------------ 推理
    def _stack(self, frame: Mapping[str, np.ndarray]) -> np.ndarray:
        """一帧六路 → ``(1, 6, 3, H, W)`` 的 float32，**通道顺序 BGR**。"""
        import cv2

        missing = [k for k in CAMERA_ORDER if k not in frame]
        if missing:
            raise ValueError("缺相机：%r（模型要六路齐全）" % missing)
        planes = []
        for key in CAMERA_ORDER:
            img = np.asarray(frame[key])
            if img.ndim == 2:
                img = np.stack([img] * 3, axis=-1)
            if img.shape[2] < 3:
                raise ValueError("相机 %s 只有 %d 个通道" % (key, img.shape[2]))
            # 本仓库传感器给 RGB，模型要 BGR（内部会再翻一次 RGB）。
            img = np.ascontiguousarray(img[..., 2::-1])
            if img.shape[0] != self._height or img.shape[1] != self._width:
                img = cv2.resize(
                    img, (self._width, self._height), interpolation=cv2.INTER_LINEAR
                )
            planes.append(np.ascontiguousarray(img, dtype=np.float32))
        arr = np.stack(planes, axis=0)              # (6, H, W, 3)
        arr = np.transpose(arr, (0, 3, 1, 2))       # (6, 3, H, W)
        return arr[None, ...]                       # (1, 6, 3, H, W)

    def _projection_mat(self) -> Any:
        """``(1, 6, 4, 4)`` 的 lidar2img，按模型通道顺序排好。

        没给 ``camera_specs`` 时退回单位阵，并在 ``load_report`` 里标明
        ``projection="identity"``，别让「忘了接」和「投影就是单位阵」混在一起。
        """
        torch = self._torch
        if self._projection_cache is None:
            if not self._camera_specs:
                # 形状必须是 (1, N, 4, 4)。写成 ``np.eye(4).repeat(N, axis=0)``
                # 会得到 (1, 4N, 4)，模型侧 matmul 直接报错。
                matrix = np.broadcast_to(
                    np.eye(4, dtype=np.float64),
                    (len(CAMERA_ORDER), 4, 4),
                ).copy()[None, ...]
            else:
                matrix = projection_matrices(
                    self._camera_specs,
                    camera_order=CAMERA_ORDER,
                    camera_id_map=UNIDRIVEVLA_CAMERA_MAP,
                    output_width=self._width,
                    output_height=self._height,
                )
            # 连张量一起缓存：每帧重建一次等于每帧做一次 H2D 拷贝，
            # 20 Hz 下白白占 PCIe 带宽。
            self._projection_cache = torch.from_numpy(
                np.ascontiguousarray(matrix)
            ).to(self._device, dtype=torch.float32)
        return self._projection_cache

    def plan(
        self,
        cameras: Sequence[Mapping[str, np.ndarray]],
        *,
        instruction: str = "",
        ego_status: Optional[Sequence[float]] = None,
    ) -> np.ndarray:
        """取**最新一帧**跑一次前向，返回 ``(N, 2)`` 自车系累计轨迹。

        模型输入没有时间维，历史帧在此取最后一帧；历史语义由适配器侧的
        ``select_history`` 负责（多帧时序是另一条线）。

        Args:
            cameras: 六路历史帧（旧→新），每帧「位置名 → RGB」。
            instruction: 当前不参与计算（这个 checkpoint 用 ``gt_ego_fut_cmd``
                做条件），留着形参是为了对齐 ``Planner`` 协议。
            ego_status: 6 维自车状态，顺序与 Bench2Drive 训练口径一致
                ``[speed, ax, ay, angvel_x, angvel_y, steer]``。**前三项会以
                文本形式进 prompt**（"Ego speed: {speed:.2f} m/s,
                acceleration: ({ax:.2f}, {ay:.2f}) m/s^2"），所以填 0 不是"中
                性默认值"，而是明确告诉模型"车停着"。不给时按全 0 处理以保持
                向后兼容。
        """
        if not cameras:
            raise ValueError("cameras 为空：至少需要一帧六路图像")
        self._ensure_loaded()
        torch = self._torch

        img = torch.from_numpy(self._stack(cameras[-1])).to(self._device)
        c = len(CAMERA_ORDER)
        cmd = [0.0] * 6
        cmd[GO_STRAIGHT_CMD_INDEX] = 1.0
        ego_vector = _coerce_ego_status(ego_status)
        inputs = dict(
            img=img,
            img_metas=[{"ego_motion": np.eye(4), "T_global": np.eye(4),
                        "T_global_inv": np.eye(4)}],
            projection_mat=self._projection_mat(),
            # ego_status 留在 fp32：转 bf16 会让运动头 dtype 不匹配
            ego_status=torch.tensor(
                [ego_vector], dtype=torch.float32, device=self._device
            ),
            gt_ego_fut_cmd=torch.tensor([cmd], device=self._device),
            image_wh=torch.tensor(
                [[[self._width, self._height]] * c],
                dtype=torch.float32,
                device=self._device,
            ),
            timestamp=torch.zeros(1, device=self._device),
            rescale=True,
            return_loss=False,
        )

        t0 = time.time()
        # 前向里有 RNG 消费（见 __init__ 里 seed 的说明）。前向之前重设种子，
        # 让同一输入给出同一条轨迹；否则闭环评测不可复现。
        if self._seed is not None:
            torch.manual_seed(self._seed)
            if self._device == "cuda":
                torch.cuda.manual_seed_all(self._seed)
        with torch.no_grad(), torch.autocast(self._device, dtype=torch.bfloat16):
            out = self._model(**inputs)
        if self._device == "cuda":
            torch.cuda.synchronize()
        self.last_seconds = time.time() - t0
        self.calls += 1

        traj = out[0]["img_bbox"]["final_planning"]
        traj = traj.detach().float().cpu().numpy()
        traj = np.asarray(traj, dtype=np.float64)
        if traj.shape != EXPECTED_SHAPE:
            raise ValueError(
                "轨迹形状异常：%r（期望 %r）。形状不对说明 head 没载入或输入契约变了，"
                "不要拿它去开车。" % (traj.shape, EXPECTED_SHAPE)
            )
        return traj


__all__ = [
    "CAMERA_ORDER",
    "DEFAULT_CONFIG",
    "EXPECTED_SHAPE",
    "GO_STRAIGHT_CMD_INDEX",
    "UniDriveVLAPlanner",
    "unwrap_checkpoint",
]
