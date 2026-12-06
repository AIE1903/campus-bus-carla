"""六路环视相机的**唯一挂载入口**。

为什么单独一个模块
------------------
以前想挂六路相机，只能从 ``scripts/verify_bev_rig.py`` 里抄一段
``world.spawn_actor(... attach_to=vehicle)``。抄的人一多，就会出现三份
略有差异的安装位，谁也说不清哪份是「实测」。

本模块把「规格 → Transform → spawn → 回调」收成一个函数，CLI 在
``scripts/mount_cameras.py``，文档在 ``docs/camera_mount.md``。

用法（CARLA 里）::

    from campus_vla.sim.mount import attach_six_cameras
    cameras = attach_six_cameras(world, vehicle)
    # ... 采集 ...
    from campus_vla.sim.mount import detach_cameras
    detach_cameras(cameras)

为什么不做 Skeleton Socket
--------------------------
UE4 的 Python API 写不了 Skeleton Socket（属性 protected），而 CARLA 官方
的相机本来就是运行时按 Transform 挂到 actor 上的——这是生态惯例，不是
偷懒。真正的复现性来自「规格版本化 + 一个函数」，不是资产里的 socket。

没有 CARLA 也能用
----------------
``mounts_from_specs()`` 是纯计算，不 import carla，可以在本机单测；
只有 ``attach_six_cameras()`` 才需要传入 carla 模块。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Dict, Iterable, Mapping, Optional, Sequence, Tuple

from .camera_specs import CameraSpec, bus_camera_specs, validate_specs

#: 默认传感器蓝图 id（RGB 相机）。
DEFAULT_SENSOR_BLUEPRINT = "sensor.camera.rgb"


@dataclass(frozen=True)
class CameraMount:
    """一台相机的完整挂载参数（自车系，米 / 度）。"""

    camera_id: str
    x_m: float
    y_m: float
    z_m: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    fov_deg: float
    width: int
    height: int
    config_version: str = "v1"


def mounts_from_specs(
    specs: Optional[Sequence[CameraSpec]] = None,
    *,
    image_size: Optional[Tuple[int, int]] = None,
) -> Tuple[CameraMount, ...]:
    """把 ``CameraSpec`` 列表转成挂载参数；``image_size`` 可覆盖分辨率。"""

    chosen = tuple(specs) if specs is not None else tuple(bus_camera_specs())
    validate_specs(chosen)
    width, height = image_size if image_size is not None else (None, None)
    mounts = []
    for spec in chosen:
        mounts.append(
            CameraMount(
                camera_id=spec.camera_id,
                x_m=float(spec.x_m),
                y_m=float(spec.y_m),
                z_m=float(spec.z_m),
                roll_deg=float(spec.roll_deg),
                pitch_deg=float(spec.pitch_deg),
                yaw_deg=float(spec.yaw_deg),
                fov_deg=float(spec.fov_deg),
                width=int(width if width is not None else spec.width),
                height=int(height if height is not None else spec.height),
                config_version=getattr(spec, "config_version", "v1"),
            )
        )
    return tuple(mounts)


def camera_transform(carla: Any, mount: CameraMount) -> Any:
    """挂载参数 → ``carla.Transform``（相对父 actor）。"""

    return carla.Transform(
        carla.Location(x=mount.x_m, y=mount.y_m, z=mount.z_m),
        carla.Rotation(roll=mount.roll_deg, pitch=mount.pitch_deg, yaw=mount.yaw_deg),
    )


def attach_six_cameras(
    world: Any,
    vehicle: Any,
    *,
    specs: Optional[Sequence[CameraSpec]] = None,
    carla: Any = None,
    blueprints: Any = None,
    image_size: Optional[Tuple[int, int]] = None,
    sensor_tick: float = 0.0,
    on_image: Optional[Callable[[str, Any], None]] = None,
    sensor_blueprint: str = DEFAULT_SENSOR_BLUEPRINT,
) -> Dict[str, Any]:
    """给 ``vehicle`` 挂上六路相机，返回 ``{camera_id: actor}``。

    ``on_image`` 收到 ``(camera_id, carla.Image)``；不传就不监听（只挂不采）。
    ``carla`` 不传时尝试 import；``blueprints`` 不传时用 ``world.get_blueprint_library()``。
    """

    if carla is None:  # pragma: no cover - 单测不会走到
        import carla as carla_module  # type: ignore[no-redef]

        carla = carla_module
    if blueprints is None:  # pragma: no cover
        blueprints = world.get_blueprint_library()

    mounts = mounts_from_specs(specs, image_size=image_size)
    base_bp = blueprints.find(sensor_blueprint)
    attached: Dict[str, Any] = {}
    for mount in mounts:
        # 每路取一份 blueprint：CARLA 的 blueprint 是共享对象，循环里复用同一个再反复
        # set_attribute，在 0.9.16 上实测会让客户端崩（0xC0000409）。逐路重取最稳。
        bp = blueprints.find(sensor_blueprint)
        bp.set_attribute("image_size_x", str(mount.width))
        bp.set_attribute("image_size_y", str(mount.height))
        bp.set_attribute("fov", str(mount.fov_deg))
        bp.set_attribute("sensor_tick", str(float(sensor_tick)))
        camera = world.spawn_actor(bp, camera_transform(carla, mount), attach_to=vehicle)
        if on_image is not None:
            camera.listen(lambda image, cid=mount.camera_id: on_image(cid, image))
        attached[mount.camera_id] = camera
    return attached


def detach_cameras(cameras: Mapping[str, Any]) -> int:
    """停掉并销毁相机；返回成功销毁的数量。"""

    destroyed = 0
    for camera in cameras.values():
        try:
            camera.stop()
        except Exception:
            pass
        try:
            camera.destroy()
            destroyed += 1
        except Exception:
            pass
    return destroyed
