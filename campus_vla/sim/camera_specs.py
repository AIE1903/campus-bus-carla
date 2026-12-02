"""校巴六路环视相机的**提案**规格，供 CARLA 实测后替换。

为什么单独一个模块
------------------
``campus_vla.bev.rig.placeholder_specs()`` 是 C 侧为了跑通接线写的占位值，
没有按校巴尺寸推导。12-01 阶段报告要求仿真侧提供**真实、版本化**的
``CameraSpec``：本模块把「按 12 m × 2.55 m × 3.2 m 校巴推导出来的提案值」
固化成可审查的一版，``config_version="bus-proposed-v1"``。

⚠️ 这些是**提案值，不是标定结果**。装车后必须用
``scripts/verify_bev_rig.py`` 在 CARLA 里核对画面、测量安装位，然后：

1. 用新版本号（例如 ``bus-measured-2026-12-08``）写入本模块或新的规格函数；
2. 不要复用 ``bus-proposed-v1``——版本号一变，历史记录才能区分「提案」和「实测」；
3. 只要有一个安装位、角度或 FOV 变化，就必须换版本号。

坐标约定（与 ``campus_vla.bev.contracts.EGO_COORDINATE_FRAME`` 一致）
--------------------------------------------------------------------
- 自车系：+x 前、+y 右、+z 上；原点在车辆 actor 原点（地面、车身水平中心）。
- 长度单位米，角度单位度。
- ``yaw=0`` 指向 +x，``yaw=90`` 指向 +y（CARLA 约定）。
- ``pitch`` 负值表示低头；共享测量模型只支持 ``roll=0``。

为什么是「车顶环视」
--------------------
六路 = 前、后 + 左右各一对。按 11-30 确认的朝向约定：

- ``front`` 朝前，``rear`` 朝后；
- 左前／右前两个**朝后**，左后／右后两个**朝前**——
  同一侧的前后相机对向安装，才能在 12 m 长的车身中段形成重叠覆盖，
  而不用把 FOV 拉到会产生严重畸变的程度。

本模块只做「提案例子 + 校验」；真正 spawn 相机在
``scripts/verify_bev_rig.py``（以及既有的 ``CarlaEnv(bev_rig=True)``）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Iterable, Sequence, Tuple

try:  # 同包内直接用 config，保证分辨率/前视 FOV 与既有单目链路一致
    from ..config import CAMERA_FOV, CAMERA_HEIGHT, CAMERA_PITCH_DEG, CAMERA_WIDTH
except ImportError:  # pragma: no cover - 只在把本文件单独拷出去时走到
    CAMERA_WIDTH = 640
    CAMERA_HEIGHT = 360
    CAMERA_FOV = 110
    CAMERA_PITCH_DEG = -19.0

#: 提案版本的标识。看到它就说明**不是**实测标定结果。
PROPOSED_VERSION = "bus-proposed-v2"

#: 校巴外形尺寸（米）：长 × 宽 × 高。提案的安装位由它推导。
BUS_LENGTH_M = 12.0
BUS_WIDTH_M = 3.1477  # 包围盒宽度（含后视镜）；车身本体约 2.55
BUS_HEIGHT_M = 3.5875  # 真实校巴资产包围盒高度（含顶置设备）

#: 安装平面高度（米，相对地面／车辆原点）。
#: 车顶 3.2 m + 支架 0.10 m；实际高度要扣掉悬挂压缩与载重，必须实测。
ROOF_MOUNT_Z_M = 3.95  # 车顶 3.5875 + 支架 0.36；避免车顶/空调遮挡


@dataclass(frozen=True)
class FallbackCameraSpec:
    """``bev.contracts.CameraSpec`` 的字段兼容后备实现。

    正常情况下 ``camera_specs`` 直接复用契约里的类；只有 import 不到契约
    （例如把本文件单独拷出去给别的工具用）时才用这个 dataclass。
    字段名、默认值、校验与契约保持一致，序列化也保持同一 schema。
    """

    camera_id: str
    mount_role: str
    width: int
    height: int
    fov_deg: float
    x_m: float
    y_m: float
    z_m: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    config_version: str = "v1"

    def __post_init__(self) -> None:
        if not self.camera_id or not self.mount_role or not self.config_version:
            raise ValueError("camera_id、mount_role 和 config_version 不能为空")
        if self.width <= 0 or self.height <= 0:
            raise ValueError("图像宽高必须为正数")
        values = (
            self.fov_deg,
            self.x_m,
            self.y_m,
            self.z_m,
            self.roll_deg,
            self.pitch_deg,
            self.yaw_deg,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("相机内外参必须为有限数")
        if not 0.0 < self.fov_deg < 180.0:
            raise ValueError("fov_deg 必须在 (0, 180) 内")
        if self.z_m <= 0.0:
            raise ValueError("相机高度 z_m 必须为正数")

    def as_dict(self) -> dict:
        return {
            "camera_id": self.camera_id,
            "mount_role": self.mount_role,
            "width": self.width,
            "height": self.height,
            "fov_deg": self.fov_deg,
            "translation_m": [self.x_m, self.y_m, self.z_m],
            "rotation_deg": [self.roll_deg, self.pitch_deg, self.yaw_deg],
            "config_version": self.config_version,
            "coordinate_frame": "ego_x_forward_y_right_z_up",
            "angle_convention": "CARLA degrees; negative pitch looks down",
        }


#: 契约不可用时的兜底布局，内容与 ``bev.contracts.CAMERA_LAYOUT`` 一致。
_FALLBACK_LAYOUT = (
    ("front", "front_roof", "forward"),
    ("rear", "rear_roof", "backward"),
    ("left_front", "left_front_roof", "backward"),
    ("right_front", "right_front_roof", "backward"),
    ("left_rear", "left_rear_roof", "forward"),
    ("right_rear", "right_rear_roof", "forward"),
)

try:  # 优先复用 BEV 契约，避免出现第二套字段定义
    from ..bev.contracts import (
        CAMERA_LAYOUT as _CAMERA_LAYOUT,
        DEFAULT_CAMERA_IDS as _DEFAULT_CAMERA_IDS,
        CameraSpec,
    )
except ImportError:  # pragma: no cover - 只在契约模块缺失时走到
    CameraSpec = FallbackCameraSpec  # type: ignore[assignment,misc]
    _CAMERA_LAYOUT = _FALLBACK_LAYOUT
    _DEFAULT_CAMERA_IDS = tuple(item[0] for item in _FALLBACK_LAYOUT)
    BEV_CONTRACT_AVAILABLE = False
else:
    BEV_CONTRACT_AVAILABLE = True

#: 对外暴露，便于调用方不用再 import 一次契约。
CAMERA_LAYOUT = _CAMERA_LAYOUT
DEFAULT_CAMERA_IDS = _DEFAULT_CAMERA_IDS


#: 提案安装位：camera_id -> (x, y, z, yaw, pitch, fov)。
#: 纵向位置：车头／车尾各留约 1 m 余量（保险杠与支架之间），
#: 侧面相机放在车顶纵梁上、距车尾／车头约 1.8 m 处，前后对向。
#: ⚠️ CARLA 0.9.16 没有 12 m 校巴蓝图，最长替身 european_hgv 只有 7.94 m；
#: 在替身车上 x=±5.0 会超出车头/车尾，verify_bev_rig.py 会在 mount_fit 报警告。
#: 横向位置：车身本体约 2.55 m，侧向支架外移到 y=±1.50（仍在外后视镜包围盒内）。
#: 俯仰：front 沿用 config 的 -19°（单目测距标定值）；rear -15°；
#: 侧面 -12°（更接近水平，保证 12 m 车身中段仍能看到地面）。
_PROPOSED_MOUNTS: Dict[str, Tuple[float, float, float, float, float, float]] = {
    "front": (5.0, 0.0, ROOF_MOUNT_Z_M, 0.0, CAMERA_PITCH_DEG, CAMERA_FOV),
    "rear": (-5.0, 0.0, ROOF_MOUNT_Z_M, 180.0, -15.0, 110.0),
    "left_front": (4.2, -1.50, ROOF_MOUNT_Z_M, 180.0, -12.0, 110.0),
    "right_front": (4.2, 1.50, ROOF_MOUNT_Z_M, 180.0, -12.0, 110.0),
    "left_rear": (-4.2, -1.50, ROOF_MOUNT_Z_M, 0.0, -12.0, 110.0),
    "right_rear": (-4.2, 1.50, ROOF_MOUNT_Z_M, 0.0, -12.0, 110.0),
}

#: 朝向判定容差（度）。与 ``bev.rig.validate_rig`` 保持一致。
YAW_TOLERANCE_DEG = 60.0

#: roll 判定为 0 的容差（度）。共享测量只支持 roll=0。
ROLL_TOLERANCE_DEG = 1e-9


def _facing_for_role(mount_role: str) -> str:
    """按 mount_role（如 ``front_roof``）取契约里的朝向约定。"""
    for _camera_id, mount, facing in CAMERA_LAYOUT:
        if mount == mount_role:
            return facing
    raise ValueError("未知的 mount_role: %s" % mount_role)


def bus_camera_specs(
    width: int = CAMERA_WIDTH,
    height: int = CAMERA_HEIGHT,
    config_version: str = PROPOSED_VERSION,
    spec_cls: Any = None,
) -> Tuple[Any, ...]:
    """按契约顺序返回六路提案规格。

    Args:
        width/height: 图像分辨率；默认与 ``config.CAMERA_WIDTH/HEIGHT`` 一致。
        config_version: 版本号；真实标定后必须换成新版本。
        spec_cls: 规格类工厂，默认用契约 ``CameraSpec``；
            测试后备实现时可传 ``FallbackCameraSpec``。
    """
    factory = spec_cls or CameraSpec
    specs = []
    for camera_id, mount_role, _facing in CAMERA_LAYOUT:
        x, y, z, yaw, pitch, fov = _PROPOSED_MOUNTS[camera_id]
        specs.append(
            factory(
                camera_id=camera_id,
                mount_role=mount_role,
                width=int(width),
                height=int(height),
                fov_deg=float(fov),
                x_m=float(x),
                y_m=float(y),
                z_m=float(z),
                roll_deg=0.0,
                pitch_deg=float(pitch),
                yaw_deg=float(yaw),
                config_version=config_version,
            )
        )
    return tuple(specs)


def validate_specs(
    specs: Sequence[Any],
    yaw_tolerance_deg: float = YAW_TOLERANCE_DEG,
) -> Tuple[Any, ...]:
    """复刻 ``bev.rig.validate_rig`` 的检查，并补上 roll=0、z>0。

    检查项：
    - 六路 id 齐全、不重复、没有契约外的相机；
    - ``mount_role`` 必须是契约里的角色；
    - ``roll_deg`` 必须为 0（共享测量模型限制）；
    - ``z_m`` 必须为正（相机在车体原点上方）；
    - yaw 朝向必须与 ``CAMERA_LAYOUT`` 约定的 forward/backward 一致。

    Returns:
        按契约顺序排好的元组。

    Raises:
        ValueError: 任一项不满足。错误信息会指出是哪一路相机。
    """
    if not specs:
        raise ValueError("相机配置为空")

    by_id: Dict[str, Any] = {}
    for spec in specs:
        camera_id = str(spec.camera_id)
        if camera_id in by_id:
            raise ValueError("重复的 camera_id: %s" % camera_id)
        by_id[camera_id] = spec

    missing = [cid for cid in DEFAULT_CAMERA_IDS if cid not in by_id]
    extra = [cid for cid in by_id if cid not in DEFAULT_CAMERA_IDS]
    if missing:
        raise ValueError("缺少相机: %s" % ", ".join(missing))
    if extra:
        raise ValueError("契约外的相机: %s" % ", ".join(extra))

    for camera_id in DEFAULT_CAMERA_IDS:
        spec = by_id[camera_id]
        facing = _facing_for_role(str(spec.mount_role))

        if abs(float(spec.roll_deg)) > ROLL_TOLERANCE_DEG:
            raise ValueError(
                "%s 的 roll 必须是 0，得到 %s 度（共享测量只支持 roll=0）"
                % (camera_id, spec.roll_deg)
            )
        if not float(spec.z_m) > 0.0:
            raise ValueError(
                "%s 的 z_m 必须为正（相机在车体原点上方），得到 %s"
                % (camera_id, spec.z_m)
            )

        yaw = float(spec.yaw_deg) % 360.0
        # 容差内判定朝向，避免 yaw=359 被判成「朝后」
        forward_ok = min(yaw, 360.0 - yaw) <= yaw_tolerance_deg
        backward_ok = abs(yaw - 180.0) <= yaw_tolerance_deg
        if facing == "forward" and not forward_ok:
            raise ValueError(
                "%s 的角色是 %s，yaw 却是 %s 度（应在 0 度附近）"
                % (camera_id, facing, spec.yaw_deg)
            )
        if facing == "backward" and not backward_ok:
            raise ValueError(
                "%s 的角色是 %s，yaw 却是 %s 度（应在 180 度附近）"
                % (camera_id, facing, spec.yaw_deg)
            )

    return tuple(by_id[cid] for cid in DEFAULT_CAMERA_IDS)


def specs_as_dicts(specs: Iterable[Any]) -> Tuple[dict, ...]:
    """把规格转成可 JSON 序列化的字典元组（记录／报告用）。"""
    return tuple(spec.as_dict() for spec in specs)


__all__ = [
    "BEV_CONTRACT_AVAILABLE",
    "BUS_HEIGHT_M",
    "BUS_LENGTH_M",
    "BUS_WIDTH_M",
    "CAMERA_LAYOUT",
    "DEFAULT_CAMERA_IDS",
    "FallbackCameraSpec",
    "PROPOSED_VERSION",
    "ROOF_MOUNT_Z_M",
    "bus_camera_specs",
    "specs_as_dicts",
    "validate_specs",
]
