"""六相机挂载几何与同帧帧组组装的纯函数；这里不 import carla。

分工边界（与本文件强相关）：

- **C（本文件负责）**：六个挂载位的代码骨架、身份/顺序校验、同帧帧组组装。
- **仿真侧负责**：真实安装位、外参、`sensor_frame`/`sim_timestamp` 语义。
  在拿到实测值之前，`PLACEHOLDER_SPECS` 只是**占位**，`config_version` 明确标着
  `placeholder-v1`，任何记录里都能一眼看出这不是标定结果。
- **B 负责**：契约与测量语义审查；**D 负责**：评估字段口径。

占位值与真实值混用会让"真实六路覆盖"这类结论失效，所以默认关闭
（`CarlaEnv(bev_rig=False)`），必须显式打开才会 spawn 六路相机。
"""

from __future__ import annotations

from typing import Iterable, Mapping, Optional, Sequence, Tuple

from .contracts import (
    CAMERA_LAYOUT,
    DEFAULT_CAMERA_IDS,
    CameraFrame,
    CameraSpec,
    EgoPose,
    MultiCameraFrame,
)

#: 占位外参的版本号。看到它就说明**不是**标定结果。
PLACEHOLDER_VERSION = "placeholder-v1"

#: 车顶六路的占位安装位：(x, y, z) 米 + yaw 度。
#: 坐标系与契约一致：+x 前、+y 右、+z 上；CARLA 的 yaw 0 指向 +x。
#: 左右前部朝后、左右后部朝前——这是 11-30 确认的环视朝向，用于补两侧与尾部盲区。
#: ⚠️ 数值是占位：真实安装位、俯仰微调、离地高度都必须由仿真侧给实测值后替换。
_PLACEHOLDER_MOUNTS = {
    "front": (0.9, 0.0, 2.20, 0.0),
    "rear": (-0.9, 0.0, 2.20, 180.0),
    "left_front": (0.9, -1.0, 2.20, 180.0),
    "right_front": (0.9, 1.0, 2.20, 180.0),
    "left_rear": (-0.9, -1.0, 2.20, 0.0),
    "right_rear": (-0.9, 1.0, 2.20, 0.0),
}

#: 挂载角色的朝向约定，用于校验 yaw 没写反
_ROLE_FORWARD = "forward"
_ROLE_BACKWARD = "backward"

#: 判定"朝前/朝后"允许的夹角误差（度）
_YAW_TOLERANCE_DEG = 60.0


def _facing_for_role(mount_role: str) -> str:
    """按 mount_role（如 front_roof）取朝向约定；不按 camera_id 猜。"""
    for _camera_id, mount, facing in CAMERA_LAYOUT:
        if mount == mount_role:
            return facing
    raise KeyError("未知的 mount_role: %s" % mount_role)


def placeholder_specs(
    width: int = 640,
    height: int = 360,
    fov_deg: float = 110.0,
    pitch_deg: float = -19.0,
) -> Tuple[CameraSpec, ...]:
    """按契约顺序生成六个占位 CameraSpec。

    roll 固定 0：共享测量只支持 roll=0，非零 roll 需先扩测量模型。
    """
    specs = []
    for camera_id, mount_role, _facing in CAMERA_LAYOUT:
        x, y, z, yaw = _PLACEHOLDER_MOUNTS[camera_id]
        specs.append(
            CameraSpec(
                camera_id=camera_id,
                mount_role=mount_role,
                width=width,
                height=height,
                fov_deg=fov_deg,
                x_m=x,
                y_m=y,
                z_m=z,
                roll_deg=0.0,
                pitch_deg=pitch_deg,
                yaw_deg=yaw,
                config_version=PLACEHOLDER_VERSION,
            )
        )
    return tuple(specs)


def validate_rig(specs: Sequence[CameraSpec]) -> Tuple[CameraSpec, ...]:
    """检查六路齐全、id 不重复、朝向与角色一致。返回按契约顺序排好的元组。"""
    if not specs:
        raise ValueError("相机配置为空")
    by_id = {}
    for spec in specs:
        if spec.camera_id in by_id:
            raise ValueError("重复的 camera_id: %s" % spec.camera_id)
        by_id[spec.camera_id] = spec

    missing = [cid for cid in DEFAULT_CAMERA_IDS if cid not in by_id]
    extra = [cid for cid in by_id if cid not in DEFAULT_CAMERA_IDS]
    if missing:
        raise ValueError("缺少相机: %s" % ", ".join(missing))
    if extra:
        raise ValueError("契约外的相机: %s" % ", ".join(extra))

    for camera_id in DEFAULT_CAMERA_IDS:
        spec = by_id[camera_id]
        facing = _facing_for_role(spec.mount_role)
        yaw = spec.yaw_deg % 360.0
        # 容差内判定朝向，避免 yaw=359 被判成"朝后"
        forward_ok = min(yaw, 360.0 - yaw) <= _YAW_TOLERANCE_DEG
        backward_ok = abs(yaw - 180.0) <= _YAW_TOLERANCE_DEG
        if facing == _ROLE_FORWARD and not forward_ok:
            raise ValueError(
                "%s 的角色是 %s，yaw 却是 %s 度（应在 0 度附近）"
                % (camera_id, facing, spec.yaw_deg)
            )
        if facing == _ROLE_BACKWARD and not backward_ok:
            raise ValueError(
                "%s 的角色是 %s，yaw 却是 %s 度（应在 180 度附近）"
                % (camera_id, facing, spec.yaw_deg)
            )
    return tuple(by_id[cid] for cid in DEFAULT_CAMERA_IDS)


def assemble_multi_camera_frame(
    target_frame: int,
    sim_timestamp: float,
    captured: Mapping[str, CameraFrame],
    ego_pose: Optional[EgoPose] = None,
) -> MultiCameraFrame:
    """把各相机"最新一帧"组装成一个候选帧组，交给 sync 去做同帧选择。

    这里**不做**同帧筛选、也不补帧：缺哪个相机就是缺，由 sync/fusion 判定
    该帧是否可用。补伪造帧会让"实际覆盖"这件事失去意义。
    """
    frames = []
    for camera_id in DEFAULT_CAMERA_IDS:
        frame = captured.get(camera_id)
        if frame is None:
            continue
        if frame.camera_id != camera_id:
            raise ValueError(
                "帧的 camera_id 与键不一致：%s vs %s" % (frame.camera_id, camera_id)
            )
        frames.append(frame)
    return MultiCameraFrame(
        target_frame=int(target_frame),
        sim_timestamp=float(sim_timestamp),
        frames=tuple(frames),
        ego_pose=ego_pose,
    )


def missing_camera_ids(captured: Mapping[str, CameraFrame]) -> Tuple[str, ...]:
    """本帧缺哪些相机——记录里必须体现，否则无法区分"没目标"和"没画面"。"""
    return tuple(cid for cid in DEFAULT_CAMERA_IDS if cid not in captured)
