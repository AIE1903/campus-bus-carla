"""CARLA 侧：同步世界、自车、相机、真值、目标生成。

三条约束（违反任何一条，评估结果就不可信）：

1. **同步模式 + 固定步长**：同一份代码两次跑必须得到同一条轨迹。
   异步模式下结果无法复现，也就无法归因。
2. **相机 sensor_tick 与步长一致**：一帧图像严格对应一次 tick，
   否则图像和车辆状态会错位，延迟指标直接失真。
3. **距离/速度取 CARLA 真值**：评估关心「实际发生了什么」，
   不是「感知以为发生了什么」。

``carla`` 是延迟导入的：没装 CARLA 也能 import 本包、跑纯 Python 单测。
"""

from __future__ import annotations

import os

import math
import queue
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from ..bev.contracts import CameraFrame, EgoPose
from ..bev.history import CameraHistory
from ..bev.rig import (
    assemble_multi_camera_frame,
    missing_camera_ids,
    placeholder_specs,
    validate_rig,
)
from .ego_state import EgoState, ego_state_from_actor
from ..config import (
    CAMERA_BACK_FROM_FRONT_M,
    CAMERA_FOV,
    CAMERA_HEIGHT,
    CAMERA_HEIGHT_FRACTION,
    CAMERA_MOUNT,
    CAMERA_PITCH_DEG,
    CAMERA_ROOF_ABOVE_M,
    CAMERA_WIDTH,
    CAMERA_X,
    CAMERA_Z,
    CARLA_HOST,
    CARLA_PORT,
    CARLA_TIMEOUT_S,
    CORRIDOR_HALF_WIDTH_M,
    EXPECTED_MAP,
    FIXED_DELTA_S,
    OBSTACLE_HORIZON_M,
    TOWN,
)

#: 我们自己 spawn 的 actor 都打上 role_name，方便下一次运行时清理
ROLE_EGO = "carla_vla_ego"
ROLE_TARGET = "carla_vla_target"
#: 交给 Traffic Manager 的背景交通（traffic.py 用）
ROLE_TRAFFIC = "carla_vla_traffic"

#: CARLA 服务端的物理子步时长默认值（秒）
DEFAULT_SUBSTEP_DT_S = 0.01
#: CARLA 硬限制的物理子步数上界，越界服务端会拒绝接受
MAX_SUBSTEPS_LIMIT = 16

#: spawn 落点被判碰撞时依次试探的偏移（纵向, 垂直），单位米
SPAWN_NUDGES = ((0.0, 0.0), (0.0, 0.5), (1.5, 0.5), (-1.5, 0.5),
                (3.0, 0.5), (-3.0, 0.5), (0.0, 1.5))


def spawn_with_nudges(world: Any, carla: Any, blueprint: Any, location: Any,
                      rotation: Any, forward: Any,
                      nudges: "tuple[tuple[float, float], ...]" = SPAWN_NUDGES) -> Any:
    """``spawn_actor`` 在落点被判碰撞时沿前向/垂直小步试探。

    ``_settle()`` 之后自车位姿仍会轻微抖动，``offset_m`` 那个落点偶尔会压到
    路缘或建筑，抛 ``RuntimeError: Spawn failed because of collision at spawn
    position``。它是概率性的 —— 同一条 case 有时能跑、有时不能，靠重启 CARLA
    硬躲不划算，所以这里按小偏移重试，成功即返回。

    偏移量刻意取得小（≤3 m 纵向、≤1.5 m 垂直），避免把场景几何改到另一件事。
    """
    for dy, dz in nudges:
        loc = carla.Location(x=location.x + forward.x * dy,
                             y=location.y + forward.y * dy,
                             z=location.z + dz)
        transform = carla.Transform(loc, rotation) if rotation is not None else carla.Transform(loc)
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is not None:
            if (dy, dz) != (0.0, 0.0):
                print("⚠️  spawn 落点碰撞，偏移 (%+.1f, %+.1f) m 后成功" % (dy, dz), flush=True)
            return actor
    raise RuntimeError(
        "Spawn failed because of collision at spawn position"
        "（已沿前向/垂直试探 %d 个偏移，全部失败）" % len(nudges)
    )


def fit_substepping(settings: Any, delta_s: float) -> bool:
    """让同步模式**同时**满足 CARLA 的两条约束。

    CARLA 对 ``max_substeps`` 有两条并行要求，只满足一条会换个警告继续跑：

    1. ``1 <= max_substeps <= 16``（硬限制）
    2. ``fixed_delta_seconds <= max_substep_delta_time * max_substeps``

    默认子步长 0.01 s 时，上界是 ``16 * 0.01 = 0.16 s``。而 ``--fps 5`` 对应
    ``delta_s = 0.2 s``，**两条约束在这个子步长下无法同时成立**。所以要分两种情形：

    * ``ceil(delta_s / max_dt) <= 16``：子步数放得下，保持细粒度子步长不动；
    * 否则：子步数顶到 16，把子步长放宽到 ``delta_s / 16``（fps 5 时 0.0125 s，
      只比默认粗 25%），这是同时满足两条约束的最小让步。

    两条约束都违反时，CARLA 只打 WARNING 就照跑，物理时间步长不再保证 ——
    实测表现是跑几个 tick 之后某次 tick 卡死到 RPC 超时。返回是否改动了设置。
    """
    if not getattr(settings, "substepping", False):
        return False
    max_dt = float(getattr(settings, "max_substep_delta_time", 0.0) or 0.0)
    if max_dt <= 0.0:
        max_dt = DEFAULT_SUBSTEP_DT_S
    needed = int(math.ceil(float(delta_s) / max_dt - 1e-9))
    current = int(getattr(settings, "max_substeps", 0) or 0)
    changed = False
    if needed > MAX_SUBSTEPS_LIMIT:
        steps = MAX_SUBSTEPS_LIMIT
        max_dt = float(delta_s) / MAX_SUBSTEPS_LIMIT
    else:
        # 够用就别动：一律抬到 needed 会平白降精度；超过 16 的现值（服务端默认 20）
        # 则要压回合法区间，否则会换来 "number of substeps ... range [1-16]" 警告。
        steps = min(MAX_SUBSTEPS_LIMIT, max(1, needed, min(current, MAX_SUBSTEPS_LIMIT)))
    if int(getattr(settings, "max_substeps", 0) or 0) != steps:
        settings.max_substeps = steps
        changed = True
    if abs(float(getattr(settings, "max_substep_delta_time", 0.0) or 0.0) - max_dt) > 1e-12:
        settings.max_substep_delta_time = max_dt
        changed = True
    return changed



@dataclass
class TickResult:
    """一次 tick 的观测 + 真值。

    真值字段是 proposal §4.2 的口径：**前保险杠中点 → 目标包围盒最近点**。
    只用于记录与评估，不进模型输入（模型只看 ``frame``）。
    """

    timestamp: float
    frame: np.ndarray
    speed_mps: float
    #: 前保险杠中点到最近目标**表面**的距离（米）；前方无目标时为 None
    truth_distance_m: Optional[float]
    #: 最近目标的类型 id（vehicle.xxx / walker.pedestrian.xxxx …）
    truth_target: Optional[str]
    #: 目标是否落在行驶走廊内（|横向偏移| <= CORRIDOR_HALF_WIDTH_M）
    truth_in_corridor: bool
    collision: bool
    #: 沿起始朝向走过的距离（米），用于判断任务完成
    progress_m: float
    #: 可选真实自车位姿；路线跟随使用，旧 FakeEnv 无需提供
    ego_state: Optional[EgoState] = None


class CarlaEnv:
    """一个同步模式的 CARLA 世界 + 一辆自车 + 一台前视相机。"""

    def __init__(
        self,
        host: str = CARLA_HOST,
        port: int = CARLA_PORT,
        town: Optional[str] = TOWN,
        fps: Optional[float] = None,
        render: bool = True,
        ego_blueprint: Optional[str] = None,
        ego_spawn: Optional[Dict[str, Any]] = None,
        timeout_s: float = CARLA_TIMEOUT_S,
        ego_waypoint: Optional[Tuple[int, int, float]] = None,
        bev_rig: bool = False,
        bev_specs: Optional[Any] = None,
    ) -> None:
        import carla  # 延迟导入，见模块 docstring

        self._carla = carla
        self.delta_s = 1.0 / fps if fps else FIXED_DELTA_S
        self.horizon_m = OBSTACLE_HORIZON_M

        self.client = carla.Client(host, port)
        self.client.set_timeout(timeout_s)
        self.world = self.client.load_world(town) if town else self.client.get_world()
        self._check_map()
        spawn_transform = None
        if ego_waypoint is not None:
            waypoint = self.world.get_map().get_waypoint_xodr(*ego_waypoint)
            if waypoint is None or waypoint.lane_type != carla.LaneType.Driving:
                raise RuntimeError(f"地图上没有指定的可驾驶出生点 {ego_waypoint}")
            spawn_transform = waypoint.transform
            spawn_transform.location.z += 0.5

        self._images: "queue.Queue[Any]" = queue.Queue()  # 存 CARLA 原始 Image，主线程再转 numpy
        self._collided = False
        self._ego = None
        #: 自车包围盒缓存。下院地图 + 相机每 tick 出图时，循环里再调
        #: ``self._ego.bounding_box`` 这个 RPC 会死锁（0.9.16 客户端 bug），
        #: 所以 spawn 时先取一次缓存，后面只用缓存。
        self._ego_bbox = None
        #: 目标 actor 包围盒缓存，按 actor.id 存；同上避免循环内 RPC 死锁。
        self._cached_bboxes: Dict[int, Any] = {}
        self._camera = None
        #: 六路环视（BEV）相机；默认空，只有 bev_rig=True 才会有内容
        self._bev_specs_input = bev_specs
        self._bev_cameras: Dict[str, Any] = {}
        self._bev_specs: Dict[str, Any] = {}
        #: 每个相机"最新一帧"的 CameraFrame（含身份与图像）
        self._bev_latest: Dict[str, Any] = {}
        #: 每路最近若干帧的环形缓冲。`_bev_latest` 只够融合用；录制要能回看 1–2 帧
        #: 才能凑齐"同一 CARLA 帧的六路"（各路到达延迟不同步）。
        self._bev_history: Any = None
        self._collision_sensor = None
        #: 本 env 自己 spawn 的障碍物（行人、目标车），距离计算必须算进去
        self._obstacles: list[Any] = []
        #: 任务起点。mark_start() 之前为 None，progress_m 返回 0
        self._start_location: Any = None
        self._start_forward: Any = None
        #: 相机相对车体原点的安装位置（米），以及离地高度
        self.camera_offset: Tuple[float, float] = (0.0, 0.0)
        self.camera_height_m: float = 1.6

        self._apply_settings(render)
        # ★ 先清掉上一次运行残留的 actor。CARLA 服务器不会在客户端退出时
        #   自动回收 actor；残留车辆会挤在新自车的出生点上，导致「车原地不动、
        #   真值量到别人」。
        self._cleanup_stale_actors()
        self._spawn_ego(ego_blueprint, ego_spawn, spawn_transform)
        self._attach_camera()
        self._chase = None
        self._attach_chase_camera()
        if bev_rig:
            self._attach_bev_cameras()
        self._attach_collision_sensor()

        # 第一帧不计分：让传感器先出一次数据，避免首帧拿空图
        self.world.tick()

    # ------------------------------------------------------------ 构造

    def _check_map(self) -> None:
        """确认服务端在项目期望的地图上；不对就主动切过去，切不过去就报错。

        **历史教训**：这个 build 会忽略服务端命令行里的地图参数，永远起在默认图
        （``undergarden_real``，即真实校园地图）上。而八条验收用例是按测试直道
        ``LG600`` 校准的。早期本方法只打印一句 ⚠️ 就继续跑，于是整批验收都在不适
        用这批用例的图上完成——自车从默认 spawn point 出不去、速度掉到 0.01 m/s、
        场景交互永不触发，而屏幕上那行告警被当成噪声读过去，没人再回头看。
        **代码喊了，人不听。**

        现在改成：先 ``client.load_world(短名)`` 切图，切不过去直接抛错。宁可跑不
        起来，也不要产出看起来正常的假数据。

        ★ 这层保护是给直道用例的。跑**真实下院路线**时必须显式放行
        （``CAMPUS_ALLOW_OTHER_MAP=1``），否则会被静默拉回测试直道。
        """
        if not EXPECTED_MAP:
            return
        name = str(self.world.get_map().name)
        if EXPECTED_MAP in name:
            return
        if os.environ.get("CAMPUS_ALLOW_OTHER_MAP") == "1":
            print(
                f"⚠️  当前地图是 {name}，不是预期的 {EXPECTED_MAP}。\n"
                f"    CAMPUS_ALLOW_OTHER_MAP=1 已设，按只告警处理（结果不可用于正式评估）。"
            )
            return
        # 自定义图的短名同样能被 load_world 认出来（实测 LG600 2.6 s 完成）：
        # 早先注释里「只能用服务端启动参数指定」的说法已被证伪。
        short = EXPECTED_MAP.rsplit("/", 1)[-1]
        print(f"⚠️  当前地图是 {name}，不是预期的 {EXPECTED_MAP}；尝试 load_world({short!r})…",
              flush=True)
        try:
            self.world = self.client.load_world(short)
        except RuntimeError as exc:
            raise RuntimeError(
                f"地图不对且无法自动切换：服务端在 {name}，期望 {EXPECTED_MAP}，"
                f"load_world({short!r}) 失败：{exc}"
            ) from exc
        name = str(self.world.get_map().name)
        if EXPECTED_MAP not in name:
            raise RuntimeError(
                f"地图不对且无法自动切换：load_world({short!r}) 之后仍在 {name}，"
                f"期望 {EXPECTED_MAP}"
            )
        print(f"✅ 已切到 {name}", flush=True)

    def _apply_settings(self, render: bool) -> None:
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = self.delta_s
        fit_substepping(settings, self.delta_s)
        # 集群上跑批时关掉渲染可以显著提速；相机数据仍然会出
        settings.no_rendering_mode = not render
        self.world.apply_settings(settings)

    def _cleanup_stale_actors(self) -> None:
        """销毁上一次运行遗留的 actor（按 role_name 识别）。"""
        removed = 0
        for actor in self.world.get_actors():
            try:
                role = actor.attributes.get("role_name")
            except RuntimeError:
                continue
            if role in (ROLE_EGO, ROLE_TARGET, ROLE_TRAFFIC):
                try:
                    actor.destroy()
                    removed += 1
                except RuntimeError:
                    pass
        if removed:
            self.world.tick()   # 让销毁生效，避免新 actor 撞到旧位置

    @staticmethod
    def _resolve_spawn_point(
        carla: Any,
        road_map: Any,
        spawn_points: List[Any],
        spawn: Optional[Dict[str, Any]],
    ) -> Any:
        if not spawn:
            if not spawn_points:
                raise RuntimeError("地图没有可用出生点")
            return spawn_points[0]
        road_id = int(spawn["road_id"])
        lane_id = int(spawn["lane_id"])
        s_m = float(spawn["s"])
        height_m = float(spawn.get("height_m", 0.0))
        if not math.isfinite(s_m) or s_m < 0.0 or not math.isfinite(height_m) or height_m < 0.0:
            raise ValueError("spawn_xodr 的 s/height_m 必须是非负有限数")
        waypoint = road_map.get_waypoint_xodr(road_id, lane_id, s_m)
        if waypoint is None:
            raise ValueError("找不到 spawn_xodr: road=%s lane=%s s=%s" % (road_id, lane_id, s_m))
        transform = waypoint.transform
        return carla.Transform(
            carla.Location(
                x=float(transform.location.x),
                y=float(transform.location.y),
                z=float(transform.location.z) + height_m,
            ),
            transform.rotation,
        )

    def _spawn_ego(
        self,
        blueprint_id: Optional[str],
        spawn: Optional[Dict[str, Any]] = None,
        spawn_transform: Any = None,
    ) -> None:
        bps = self.world.get_blueprint_library()
        bp = bps.find(blueprint_id) if blueprint_id else self._pick_vehicle(bps)
        bp.set_attribute("role_name", ROLE_EGO)

        if spawn_transform is not None:
            point = spawn_transform
        else:
            road_map = self.world.get_map()
            point = self._resolve_spawn_point(
                self._carla, road_map, road_map.get_spawn_points(), spawn
            )
        try:
            self._ego = self.world.spawn_actor(bp, point)
        except RuntimeError:
            self._clear_near(point.location, radius=8.0)
            self._ego = self.world.spawn_actor(bp, point)

        self._ego.set_autopilot(False)
        # ★ 先静置几帧。车刚生成时可能还在下落/悬挂回弹，这段时间油门无效，
        #   表现为「给了油门车不动」，很容易误判成控制 bug。
        self._settle()
        # 相机还没挂上，此刻取 bounding_box 不会死锁；后面循环只用缓存。
        self._ego_bbox = self._ego.bounding_box

    @staticmethod
    def _pick_vehicle(bps: Any) -> Any:
        """挑「校巴替身」。

        CARLA 0.9.16 的蓝图库里**没有 bus**，实测最长的几辆是：
            mitsubishi.fusorosa   10.27 x 3.94 x 4.25 m  ← 太宽，塞不进 3.5 m 车道
            carlamotors.european_hgv  7.94 x 2.89 x 3.46 m  ← 比例最像公交
        所以优先 european_hgv 当校巴，找不到再退到 fusorosa / 任意车辆。
        """
        for pattern in ("vehicle.*bus*", "vehicle.*european_hgv*",
                        "vehicle.*fusorosa*", "vehicle.*"):
            found = bps.filter(pattern)
            if found:
                return found[0]
        raise RuntimeError("蓝图库里没有可用车辆，检查 CARLA 是否启动完成")

    def _clear_near(self, location: Any, radius: float = 8.0) -> int:
        """销毁某个位置附近的车辆/行人。用于清理占住出生点的残留 actor。"""
        removed = 0
        for actor in list(self.world.get_actors().filter("*")):
            try:
                if not actor.is_alive:
                    continue
                distance = actor.get_transform().location.distance(location)
            except RuntimeError:
                continue
            if distance <= radius:
                try:
                    actor.destroy()
                    removed += 1
                except RuntimeError:
                    pass
        if removed:
            self.world.tick()
        return removed

    def _settle(self, ticks: int = 20) -> None:
        """空转若干帧，让车落地、悬挂稳定下来。不产生记录。"""
        carla = self._carla
        for _ in range(ticks):
            self._ego.apply_control(carla.VehicleControl(brake=1.0))
            self.world.tick()


    def _attach_chase_camera(self) -> None:
        """可选追车相机：车后上方第三视角，DSH_CHASE_DIR 指定输出目录时启用。"""
        out_dir = os.environ.get("DSH_CHASE_DIR")
        if not out_dir:
            return
        os.makedirs(out_dir, exist_ok=True)
        carla = self._carla
        bps = self.world.get_blueprint_library()
        bp = bps.find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", "1280")
        bp.set_attribute("image_size_y", "720")
        bp.set_attribute("fov", "70")
        bp.set_attribute("sensor_tick", "0.5")
        extent = self._ego.bounding_box.extent
        transform = carla.Transform(
            carla.Location(x=-float(extent.x) - 9.0, z=float(extent.z) * 2.0 + 6.5),
            carla.Rotation(pitch=-14.0),
        )
        self._chase = self.world.spawn_actor(bp, transform, attach_to=self._ego)

        def _save(image: Any) -> None:
            image.save_to_disk(os.path.join(out_dir, "%06d.jpg" % int(image.frame)))

        self._chase.listen(_save)

    def _attach_camera(self) -> None:
        carla = self._carla
        bps = self.world.get_blueprint_library()
        bp = bps.find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", str(CAMERA_WIDTH))
        bp.set_attribute("image_size_y", str(CAMERA_HEIGHT))
        bp.set_attribute("fov", str(CAMERA_FOV))
        bp.set_attribute("sensor_tick", "0.2")  # 5 Hz：0.0 在本机会让客户端 0xC0000409

        # 相机位置按车辆包围盒算，不写死常数——写死的话换车型就会拍到自己
        # 驾驶室内部（第一次试跑就拍到了仪表台和方向盘）。
        #
        # 默认 "windshield"：前挡风玻璃上方，自动驾驶的惯用布置。
        # ★ 相机高度必须一路传到感知层：单目测距公式 d = f*H/(v-v_horizon)
        #   里的 H 就是它，只在仿真侧改会让距离算错同样的倍数。
        bbox = self._ego.bounding_box
        extent = bbox.extent
        if CAMERA_MOUNT == "bumper":
            x = float(CAMERA_X) if CAMERA_X is not None else (extent.x + 0.5)
            z = float(CAMERA_Z)
        elif CAMERA_MOUNT == "windshield":
            x = extent.x - CAMERA_BACK_FROM_FRONT_M
            # ★ 只用车高比例，不要再加 bbox.location.z ——
            #   车辆的 bbox.location.z 本来就等于 extent.z（原点在包围盒底部），
            #   加两次会把相机抬到 4.3 m（实测），盲区大得离谱。
            z = extent.z * 2.0 * CAMERA_HEIGHT_FRACTION
        else:  # roof —— 车顶前缘「额头」，激光雷达的常见位置
            x = extent.x - CAMERA_BACK_FROM_FRONT_M
            z = extent.z * 2.0 + CAMERA_ROOF_ABOVE_M

        self.camera_offset = (x, z)
        self.camera_height_m = z
        self.camera_pitch_deg = float(CAMERA_PITCH_DEG)

        # 低头一点：挡风玻璃位置高（约 2.7 m），垂直视场只有 ±29.5°，
        # 不俯视的话约 5 m 以内的路面会掉出画面下缘——那正好是停车线，
        # 车会「看不见」前方目标然后恢复巡航。
        transform = carla.Transform(
            carla.Location(x=x, z=z),
            carla.Rotation(pitch=float(CAMERA_PITCH_DEG)),
        )
        self._camera = self.world.spawn_actor(bp, transform, attach_to=self._ego)
        self._camera.listen(self._on_image)

    def _attach_bev_cameras(self) -> None:
        """按给定配置（默认占位）spawn 六路环视相机。

        这一层只负责**采集与身份**：给每个相机保留它是谁、第几帧、什么时刻。
        同帧筛选在 ``bev.sync``，融合在 ``bev.fusion``——这里不补帧、不猜帧，
        补出来的帧会让"实际覆盖"这个结论失去意义。
        """
        carla = self._carla
        specs = validate_rig(self._bev_specs_input or placeholder_specs())
        bps = self.world.get_blueprint_library()
        for spec in specs:
            bp = bps.find("sensor.camera.rgb")
            bp.set_attribute("image_size_x", str(spec.width))
            bp.set_attribute("image_size_y", str(spec.height))
            bp.set_attribute("fov", str(spec.fov_deg))
            bp.set_attribute("sensor_tick", "0.2")  # 5 Hz：0.0 在本机会让客户端 0xC0000409
            transform = carla.Transform(
                carla.Location(x=spec.x_m, y=spec.y_m, z=spec.z_m),
                carla.Rotation(
                    roll=spec.roll_deg, pitch=spec.pitch_deg, yaw=spec.yaw_deg
                ),
            )
            camera = self.world.spawn_actor(bp, transform, attach_to=self._ego)
            camera.listen(self._make_bev_callback(spec))
            self._bev_cameras[spec.camera_id] = camera
            self._bev_specs[spec.camera_id] = spec
        # 历史环容量 8：相机延迟实测 1–2 帧，8 足以覆盖抖动
        self._bev_history = CameraHistory(tuple(self._bev_specs.values()), max_frames=8)

    def _make_bev_callback(self, spec: Any):
        """每个相机一个回调，闭包绑定自己的 camera_id——否则分不清是谁的图。"""

        def _on_bev_image(image: Any) -> None:
            # 只存原始 CARLA Image：0.9.16 在 sensor 回调线程里做
            # np.frombuffer(image.raw_data) 会崩。转 RGB 延迟到消费端
            # （bev.contracts.frame_image_to_rgb）。
            frame = CameraFrame(
                camera_id=spec.camera_id,
                sensor_frame=int(image.frame),
                # CARLA 0.9.16 的 image.timestamp 可能是普通 float（老 API 是 Timestamp），
                # 这里与 ego_state 的写法保持一致，两种都吃
                sim_timestamp=float(getattr(image.timestamp, "elapsed_seconds", image.timestamp)),
                config_version=spec.config_version,
                image=image,
            )
            self._bev_latest[spec.camera_id] = frame
            if self._bev_history is not None:
                self._bev_history.push(frame)

        return _on_bev_image

    def multi_camera_frame_at(self, target_frame: int, target_timestamp: float) -> Any:
        """按 CARLA 帧号**精确**组装六路（录制用）。

        与 ``multi_camera_frame()`` 的区别：那个用"每路最新帧"，够融合用；
        这个允许回看历史，凑"同一帧的六路"，凑不齐时 ``result.complete`` 为 False。

        返回 ``bev.sync.SyncResult``（含 ``excluded`` 原因），不抛错 —— 录制端要统计丢帧原因。
        """
        if self._bev_history is None:
            raise RuntimeError("未启用 bev_rig：需要 CarlaEnv(bev_rig=True)")
        return self._bev_history.select(target_frame, target_timestamp)

    def assemblable_frames(self) -> list:
        """当前缓冲里**能凑齐六路**的帧号（升序）。录制端按它逐个取。"""
        if self._bev_history is None:
            return []
        return self._bev_history.complete_frame_ids()

    def multi_camera_frame(self) -> Any:
        """本 tick 的六路候选帧组。未启用六路时抛错，避免静默拿到空帧。"""
        if not self._bev_cameras:
            raise RuntimeError("未启用 bev_rig：需要 CarlaEnv(bev_rig=True)")
        return assemble_multi_camera_frame(
            target_frame=int(self.world.get_snapshot().frame),
            sim_timestamp=self.world_time,
            captured=dict(self._bev_latest),
            ego_pose=self.ego_pose(),
        )

    def ego_pose(self) -> EgoPose:
        """自车位姿。和障碍物真值分开：位姿是传感器伙伴，真值只用于评估。"""
        transform = self._ego.get_transform()
        rotation = transform.rotation
        return EgoPose(
            sensor_frame=int(self.world.get_snapshot().frame),
            sim_timestamp=self.world_time,
            x_m=float(transform.location.x),
            y_m=float(transform.location.y),
            z_m=float(transform.location.z),
            roll_deg=float(rotation.roll),
            pitch_deg=float(rotation.pitch),
            yaw_deg=float(rotation.yaw),
        )

    def bev_capture_report(self) -> Dict[str, Any]:
        """给记录用：本帧哪些相机有画面、哪些缺。

        缺帧必须写进记录——不然"没检出目标"和"压根没图"会被混为一谈。
        """
        return {
            "enabled": bool(self._bev_cameras),
            "captured": sorted(self._bev_latest),
            "missing": list(missing_camera_ids(self._bev_latest)),
            "config_versions": sorted(
                {spec.config_version for spec in self._bev_specs.values()}
            ),
        }

    def _attach_collision_sensor(self) -> None:
        carla = self._carla
        bps = self.world.get_blueprint_library()
        bp = bps.find("sensor.other.collision")
        self._collision_sensor = self.world.spawn_actor(
            bp, carla.Transform(), attach_to=self._ego
        )
        self._collision_sensor.listen(self._on_collision)

    # ------------------------------------------------------------ 回调

    def _on_image(self, image: Any) -> None:
        # 只入队原始 Image，绝不在 sensor 回调线程里碰 raw_data / numpy：
        # 0.9.16 在回调线程里 np.frombuffer(image.raw_data) 会让 libcarla
        # 原生崩溃（下院地图尤其明显，0xC0000409 / 段错误）。转换统一放到
        # 主线程的 _next_image() 里做。
        self._images.put(image)

    def _on_collision(self, event: Any) -> None:
        self._collided = True

    @staticmethod
    def _image_to_rgb(image: Any) -> np.ndarray:
        """CARLA 原始 BGRA → RGB 副本。只在主线程调用。"""
        raw = np.frombuffer(image.raw_data, dtype=np.uint8)
        bgra = raw.reshape((image.height, image.width, 4))
        return bgra[:, :, :3][:, :, ::-1].copy()

    def _next_image(self, timeout_s: float = 5.0) -> np.ndarray:
        """取本 tick 对应的那一帧。丢掉积压的旧帧，只留最新的。"""
        try:
            frame = self._images.get_nowait()
        except queue.Empty:
            last = getattr(self, "_last_image", None)
            if last is not None:  # sensor_tick>0 时并非每 tick 都有新图，立即沿用上一帧
                return last
            try:
                frame = self._images.get(timeout=timeout_s)
            except queue.Empty as exc:
                raise RuntimeError("等不到相机图像：检查 CARLA 是否在渲染、sensor_tick 设置") from exc
        while not self._images.empty():
            frame = self._images.get_nowait()
        self._last_image = self._image_to_rgb(frame)
        return self._last_image

    # ------------------------------------------------------------ 主循环接口

    @property
    def world_time(self) -> float:
        """CARLA 仿真时间（秒）。所有对齐都用它，不用 time.time()。"""
        ts = self.world.get_snapshot().timestamp
        return float(getattr(ts, "elapsed_seconds", ts))

    @property
    def speed_mps(self) -> float:
        v = self._ego.get_velocity()
        return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)

    @property
    def ego(self) -> Any:
        return self._ego

    @property
    def carla(self) -> Any:
        """carla 模块句柄，场景搭建时要用（构造 Vector3D / Transform）。"""
        return self._carla

    def set_ego_speed(self, speed_mps: float) -> None:
        """把自车初始速度设成给定值（proposal 的 3 / 5 / 8 m/s 扫描轴）。

        CARLA 没有「直接设速度」的稳定接口，先试 set_target_velocity，
        失败再退回一小段油门爬升。两种方式都会推进仿真，所以要在
        ``mark_start()`` 之前调用。
        """
        if speed_mps <= 0:
            return
        carla = self._carla
        fwd = self._ego.get_transform().get_forward_vector()
        try:
            self._ego.set_target_velocity(
                carla.Vector3D(x=fwd.x * speed_mps, y=fwd.y * speed_mps, z=0.0)
            )
            self.world.tick()
            return
        except (AttributeError, RuntimeError):
            pass

        for _ in range(int(3.0 / self.delta_s)):
            if self.speed_mps >= speed_mps * 0.95:
                break
            self._ego.apply_control(carla.VehicleControl(throttle=0.75))
            self.world.tick()

    def mark_start(self) -> None:
        """把当前位置记为任务起点。场景搭完之后调用一次。"""
        tf = self._ego.get_transform()
        self._start_location = tf.location
        self._start_forward = tf.get_forward_vector()

    @property
    def progress_m(self) -> float:
        """沿起始朝向走过的距离（米）。弯道上不适用，本项目是直道。"""
        if self._start_location is None:
            return 0.0
        loc = self._ego.get_transform().location
        dx, dy = loc.x - self._start_location.x, loc.y - self._start_location.y
        return max(dx * self._start_forward.x + dy * self._start_forward.y, 0.0)

    def tick(self, action: Any) -> TickResult:
        """应用一次控制并推进一个仿真步。"""
        carla = self._carla
        self._collided = False
        self._ego.apply_control(
            carla.VehicleControl(
                throttle=float(action.throttle),
                brake=float(action.brake),
                steer=float(action.steer),
            )
        )
        self.world.tick()
        truth_distance, truth_target, truth_lateral = self.truth_distance_m()
        truth_in_corridor = (
            truth_lateral is not None and abs(truth_lateral) <= CORRIDOR_HALF_WIDTH_M
        )

        snapshot = self.world.get_snapshot()
        timestamp = float(snapshot.timestamp.elapsed_seconds)
        return TickResult(
            timestamp=timestamp,
            frame=self._next_image(),
            speed_mps=self.speed_mps,
            truth_distance_m=truth_distance,
            truth_target=truth_target,
            truth_in_corridor=truth_in_corridor,
            collision=self._collided,
            progress_m=self.progress_m,
            ego_state=ego_state_from_actor(
                self._ego,
                frame=int(snapshot.frame),
                timestamp=timestamp,
                # 本 tick 刚施加的方向盘量。模型侧 ego_status[5] 就是它，
                # 不传的话训练口径的转向维永远是 0。
                steer=float(action.steer),
            ),
        )

    # ------------------------------------------------------------ 真值

    def bumper_location(self) -> Any:
        """前保险杠中点的世界坐标（proposal §4.2 的真值基准点）。"""
        bbox = self._ego_bbox if self._ego_bbox is not None else self._ego.bounding_box
        return self._ego.get_transform().transform(
            self._carla.Location(x=bbox.location.x + bbox.extent.x, y=bbox.location.y, z=0.0)
        )

    def nearest_candidates(
        self, limit: Optional[int] = None
    ) -> List[Tuple[float, str, float, int]]:
        """保险杠前方所有候选目标的 (距离, 类型, 横向偏移, actor id)，按距离排序。

        距离的口径是 proposal §4.2 的「前保险杠中点 → 最近目标点」：
        把保险杠点变换到目标本地坐标系、夹到包围盒上再变换回来，得到的就是
        包围盒表面上的最近点。这样测出来的是真正的间隔（clearance），
        而不是到目标原点的中心距。

        横向偏移是目标中心相对自车朝向的侧向距离，用于判断它在不在行驶走廊内
        ——比图像像素 ROI 可靠得多：3 m 的偏在 60 m 外只差十几像素。

        调试接口：调不通「真值到底在量谁」的时候直接把它打出来。
        """
        carla = self._carla
        point = self.bumper_location()
        ego_transform = self._ego.get_transform()
        ego_fwd = ego_transform.get_forward_vector()
        ego_right = ego_transform.get_right_vector()
        ego_loc = ego_transform.location

        rows: List[Tuple[float, str, float, int]] = []
        seen: set[int] = set()

        for actor in self._candidate_actors():
            if actor.id == self._ego.id or actor.id in seen:
                continue
            seen.add(actor.id)

            try:
                if not actor.is_alive:      # 可能已被销毁
                    continue
                tf = actor.get_transform()
                # 目标包围盒优先走缓存：循环里调 bounding_box RPC 在下院地图上
                # 会与相机流死锁（0.9.16 客户端 bug）。缓存未命中再回退到 RPC。
                bbox = self._cached_bboxes.get(actor.id)
                if bbox is None:
                    bbox = actor.bounding_box
                    self._cached_bboxes[actor.id] = bbox
            except RuntimeError:
                continue

            dx, dy = tf.location.x - ego_loc.x, tf.location.y - ego_loc.y
            # 只算正前方：用目标中心相对自车的朝向判断，避免把车后的目标算进来
            if dx * ego_fwd.x + dy * ego_fwd.y <= 0.0:
                continue
            lateral = dx * ego_right.x + dy * ego_right.y

            # ★ 必须传一个**全新的** Location。
            #   carla.Transform.inverse_transform() 会原地修改传入的 Location
            #   对象再返回它；直接传 point 的话，第一次循环就把 point 改成了
            #   目标本地坐标，之后再算世界距离用的是被污染的局部坐标——
            #   表现就是「真值永远不跟着目标走」。
            try:
                local = tf.inverse_transform(
                    carla.Location(x=point.x, y=point.y, z=point.z)
                )
            except RuntimeError:
                continue
            lx = min(max(local.x, bbox.location.x - bbox.extent.x), bbox.location.x + bbox.extent.x)
            ly = min(max(local.y, bbox.location.y - bbox.extent.y), bbox.location.y + bbox.extent.y)
            lz = min(max(local.z, bbox.location.z - bbox.extent.z), bbox.location.z + bbox.extent.z)
            nearest = tf.transform(carla.Location(x=lx, y=ly, z=lz))

            distance = math.dist(
                (point.x, point.y, point.z), (nearest.x, nearest.y, nearest.z)
            )
            if distance <= self.horizon_m:
                rows.append((distance, str(actor.type_id), lateral, actor.id))

        rows.sort(key=lambda row: row[0])
        return rows[:limit] if limit else rows

    def truth_distance_m(self) -> Tuple[Optional[float], Optional[str], Optional[float]]:
        """前保险杠中点 → 最近目标表面的间隔，以及它的横向偏移。"""
        rows = self.nearest_candidates(limit=1)
        if not rows:
            return None, None, None
        distance, type_id, lateral, _ = rows[0]
        return distance, type_id, lateral

    def _candidate_actors(self) -> List[Any]:
        """所有可能挡路的东西：地图自带车辆、行人、以及我们 spawn 的目标。"""
        actors: List[Any] = []
        for pattern in ("vehicle.*", "walker.*"):
            actors.extend(self.world.get_actors().filter(pattern))
        actors.extend(self._obstacles)
        return actors

    # ------------------------------------------------------------ 目标生成

    def spawn_obstacle(
        self,
        offset_m: float = 50.0,
        blueprint_id: str = "vehicle.audi.tt",
        lateral_m: float = 0.0,
    ) -> Any:
        """在自车前方放一个目标，返回该 actor。

        Args:
            offset_m: 纵向距离（沿自车朝向）。
            blueprint_id: CARLA 蓝图 id。
            lateral_m: 横向偏移（米，正=右侧）。>0 时目标在车道外，
                用来构造 ``obstacle_off_lane`` 场景。

        默认用一辆车而不是货柜：预训练 YOLO 只认 COCO 80 类，
        ``static.prop.container`` 不在里面，检测器会「看不见」它。
        """
        carla = self._carla
        bps = self.world.get_blueprint_library()
        bp = bps.find(blueprint_id)
        bp.set_attribute("role_name", ROLE_TARGET)

        transform = self._ego.get_transform()
        fwd = transform.get_forward_vector()
        right = transform.get_right_vector()
        location = carla.Location(
            x=transform.location.x + fwd.x * offset_m + right.x * lateral_m,
            y=transform.location.y + fwd.y * offset_m + right.y * lateral_m,
            z=transform.location.z + 0.5,
        )

        # 把 z 和朝向对齐到路面：否则道具会悬空，车辆会横在路上
        rotation = None
        try:
            waypoint = self.world.get_map().get_waypoint(location, project_to_road=True)
            location.z = waypoint.transform.location.z + 0.1
            rotation = waypoint.transform.rotation
        except RuntimeError:
            pass  # 不在路上（比如停到人行道），保持原样

        actor = spawn_with_nudges(self.world, carla, bp, location, rotation, fwd)
        # ★ 必须登记，否则真值距离看不到它
        self._obstacles.append(actor)
        return actor

    def spawn_walker(self, forward_m: float, lateral_m: float) -> Any:
        """在自车前方放一个行人，返回该 actor。

        只负责摆到位置上；让它动是 scenario.py 的事。
        """
        carla = self._carla
        bps = self.world.get_blueprint_library()
        candidates = bps.filter("walker.pedestrian.*")
        if not candidates:
            raise RuntimeError("蓝图库里没有行人，检查 CARLA 版本")
        walker_bp = candidates[0]
        walker_bp.set_attribute("role_name", ROLE_TARGET)

        transform = self._ego.get_transform()
        fwd = transform.get_forward_vector()
        right = transform.get_right_vector()
        location = carla.Location(
            x=transform.location.x + fwd.x * forward_m + right.x * lateral_m,
            y=transform.location.y + fwd.y * forward_m + right.y * lateral_m,
            z=transform.location.z + 0.5,
        )
        try:
            waypoint = self.world.get_map().get_waypoint(location, project_to_road=True)
            location.z = waypoint.transform.location.z + 0.1
        except RuntimeError:
            pass

        actor = spawn_with_nudges(self.world, carla, walker_bp, location, None, fwd)
        # 行人由 scenario.py 用 set_transform 推动；保留物理会让 0.9.16 客户端
        # 在收尾阶段原生崩溃（0xC0000409），这里关掉。
        try:
            actor.set_simulate_physics(False)
        except RuntimeError:
            pass
        self._obstacles.append(actor)
        return actor

    # ------------------------------------------------------------ 清理

    def close(self) -> None:
        # ★ 先停传感器再销毁：0.9.16 客户端在收尾阶段销毁仍在 listen 的
        #   传感器，回调线程（_on_image 等）还在跑，会让 libcarla 原生崩溃
        #   （0xC0000409，abort）。正确顺序和 mount.detach_cameras 一致：
        #   stop() 之后回调不再进入，再 destroy() 才安全。
        for sensor in [
            *self._bev_cameras.values(),
            self._camera,
            self._chase,
            self._collision_sensor,
        ]:
            if sensor is not None:
                try:
                    sensor.stop()
                except RuntimeError:
                    pass
        for actor in [
            *self._obstacles,
            *self._bev_cameras.values(),
            self._camera,
            self._chase,
            self._collision_sensor,
            self._ego,
        ]:
            if actor is not None:
                try:
                    actor.destroy()
                except RuntimeError:
                    pass
        self._obstacles.clear()
        self._bev_cameras.clear()
        self._bev_latest.clear()
        self._cached_bboxes.clear()
        self._ego_bbox = None
        self._camera = self._collision_sensor = self._ego = None
        self._chase = None

        if self.world is not None:
            settings = self.world.get_settings()
            settings.synchronous_mode = False
            settings.fixed_delta_seconds = None
            settings.no_rendering_mode = False
            self.world.apply_settings(settings)

    def __enter__(self) -> "CarlaEnv":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

