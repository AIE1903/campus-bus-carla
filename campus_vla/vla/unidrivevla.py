"""UniDriveVLA 适配器：六路图像 + 2 Hz 历史 → 轨迹 → ``Action``。

为什么这一层不是「又一个模型文件」
----------------------------------
仓库的 ``VLAAdapter`` 契约要三样东西：``act(Observation) -> Action``、能懒加载、
``latency_hint_s`` 说实话。而 UniDriveVLA 的输出**不是动作**，是一条未来轨迹
``(N, 2)``（官方短路线实测 N=6，2 Hz 下覆盖 3.0 s）。也就是说它和契约之间
差了三件事，全部塞在这里，上层看不见：

1. **输入**：``Observation`` 只带**一帧单相机**图像，模型要**六路 + 历史帧**；
2. **输出**：模型给轨迹，契约要 ``Action`` —— 用 ``traj.PurePursuitFollower``
   把轨迹跟成 ``Action``，不自己发明一套控制律；
3. **语义**：轨迹来源必须标成 ``source="unidrivevla"``，否则记录里会被读成
   几何规则生成的 ``route_trajectory``，模型成绩也就无从对比。

坐标与符号（**最容易错的地方**）
--------------------------------
模型输出是**自车系**：``y`` 向前、``x`` 侧向（官方 2 Hz 口径，累计点，不是增量）。
转成 ``EgoTrajectory`` 时：

- 车体系 → ``carla_world``：``world = ego + forward * y + right * x``，
  ``forward=(cosθ, sinθ)``，``right=(-sinθ, cosθ)``（与 ``docs/ego-trajectory.md``
  的右向量一致，CARLA 是左手系，yaw 顺时针为正）；
- **``x`` 的正方向还没有实测确认**。这里用 ``lateral_sign=+1.0`` 表示「``x`` 正 =
  行进方向右侧」，可以通过参数翻转。校准时拿一条右转弯道对比 CARLA 真值 yaw 变化，
  错了就改这个符号 —— 这是唯一一个从代码里看不出对错的量，所以单独提出来。

当前边界（不掩饰）
------------------
- 六路相机是**从 ``Observation.extra`` 里取的**，因为契约里的 ``Observation`` 只有
  单帧单相机。走 ``extra`` 是权宜；正式解决要扩 ``Observation``（见
  ``docs/vla-adapter.md`` 的 A/B 讨论）；
- **模型推理本身不在本模块**：通过 ``planner`` 注入。没有注入时 ``act()`` 会抛
  ``RuntimeError`` 并指向 GPU 环境；这样仓库里不会有任何未验证的 CUDA 代码；
- ``history_len`` 与相机名顺序是**待核对项**，默认值来自官方 agent，
  学校平台恢复后要用真实输入对齐（见文档「待核对」一节）。
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Any, Dict, List, Mapping, Optional, Protocol, Sequence, Tuple, runtime_checkable

import numpy as np

from ..traj import EgoTrajectory, PurePursuitFollower, TrajectoryPoint
from ..traj import geometry
from ..traj.generator import _pose_of
from .base import Action, Observation
from .registry import register

#: 适配器写入 ``EgoTrajectory.source`` 的值。**不许复用几何轨迹的默认值**。
TRAJECTORY_SOURCE = "unidrivevla"

#: 适配器配置版本，进 ``EgoTrajectory.config_version``。
ADAPTER_CONFIG_VERSION = "unidrivevla-adapter-v1"

#: 单次推理耗时（秒）。实测值：Linux 5090 单卡、六路 1600×900、bf16，中位数 0.905 s。
#: 换卡必须重测，不要沿用。dispatch 会照它决定异步策略。
DEFAULT_LATENCY_S = 0.905

#: 轨迹点之间的时间间隔（秒）。2 Hz = 0.5 s；官方的 ``5hz`` 头是 0.2 s。
DEFAULT_INTERVAL_S = 0.5

#: 官方六路在自车系里的**位置名**，按模型输入顺序排列。
#: 前侧两路朝后、后侧两路朝前 —— 对位必须按朝向对，不能按名字对。
DEFAULT_CAMERA_ORDER: Tuple[str, ...] = (
    "front",
    "front_left",
    "front_right",
    "back",
    "back_left",
    "back_right",
)

#: 「位置名 → 本仓库 ``sim.camera_specs`` 的 ``camera_id``」。
#:
#: 左边是官方 rig 的位置语义（``FRONT_LEFT`` = 装在车头左侧、朝后看），
#: 右边是校巴的 ``camera_id``（``left_front`` = 装在左前方、朝后看）。
#: 两边名字长得像但语义不同，按位置对齐才不会接错。
UNIDRIVEVLA_CAMERA_MAP: Dict[str, str] = {
    "front": "front",
    "front_left": "left_front",
    "front_right": "right_front",
    "back": "rear",
    "back_left": "left_rear",
    "back_right": "right_rear",
}

#: 每个位置名**应该**看到的朝向，用来校验 ``UNIDRIVEVLA_CAMERA_MAP`` 没被接反。
#: 与 ``sim.camera_specs.CAMERA_LAYOUT`` 的第三个字段同源。
EXPECTED_FACING: Dict[str, str] = {
    "front": "forward",
    "front_left": "backward",
    "front_right": "backward",
    "back": "backward",
    "back_left": "forward",
    "back_right": "forward",
}

#: 相邻轨迹点允许的最小间距（米）。低于它认为是重复点（车停着时模型会输出同一位置）。
MIN_POINT_STEP_M = 1e-3

#: 单个预测步长的上限（米）。超过说明模型输出离谱或间隔口径错了，按失败处理。
DEFAULT_MAX_STEP_M = 15.0

#: 模型 ``ego_status`` 的通道语义（Bench2Drive 训练口径）。
#:
#: 定义在 ``Bench2Drive/projects/mmdet3d_plugin/datasets/bench2drive_dataset.py``::
#:
#:     ego_status[0]   = info['ego_vel'][0]               # speed
#:     ego_status[1:3] = info['ego_accel'][:2]            # acceleration
#:     ego_status[3:5] = info['ego_rotation_rate'][:2]    # angular_velocity
#:     ego_status[5]   = info['steer']
#:
#: **前三项会以文本形式进 prompt**（见 ``models/vla/constants.py`` 的
#: ``B2D_USER_PROMPT_TEMPLATE``），所以「车在动却报 0 m/s」等于给模型一个
#: 与图像矛盾的显式条件，不是无害的默认值。
EGO_STATUS_ORDER = (
    "speed_mps",
    "accel_long_mps2",
    "accel_lat_mps2",
    "angvel_roll_radps",
    "angvel_pitch_radps",
    "steer",
)


def ego_status_from_state(state: Any) -> Optional[np.ndarray]:
    """``sim.ego_state.EgoState`` → 6 维 ``ego_status``（float32）。

    符号约定沿用官方 converter：``ego_accel = [acc_x, -acc_y]``、
    ``ego_rotation_rate = -angular_velocity`` —— 那是把 CARLA 左手系的横轴
    翻成右手系。``EgoState.lateral_accel_mps2`` 是**车体右为正**，所以这里取
    负号转成官方的「左为正」。

    ``angvel_roll`` / ``angvel_pitch`` 固定填 0，理由是**口径**而不是偷懒：训练
    数据里这两维来自 IMU 陀螺仪绕车体 x/y 轴的分量，平路上恒为 0；我们只有
    绕 z 的偏航角速度（记在 ``EgoState.yaw_rate_radps`` 里用于诊断），把它填进
    roll/pitch 维会让一个训练时几乎恒零的通道突然出现大值。真正的修法是加
    车体三轴角速度，那是另一项工作。

    返回 ``None`` 的语义是「这一帧没有可信自车状态」，交给调用方按全 0 处理
    并记事件，而不是在这里硬造一个「车停着」。
    """
    if state is None:
        return None
    try:
        speed = float(getattr(state, "speed_mps", 0.0))
        accel_long = float(getattr(state, "accel_mps2", 0.0))
        accel_lat = float(getattr(state, "lateral_accel_mps2", 0.0))
        steer = float(getattr(state, "steer", 0.0))
    except (TypeError, ValueError):
        return None
    values = np.array(
        [speed, accel_long, -accel_lat, 0.0, 0.0, steer], dtype=np.float32
    )
    if not np.all(np.isfinite(values)):
        return None
    return values


@runtime_checkable
class Planner(Protocol):
    """模型推理的可注入接口。

    把「跑模型」和「接契约」分开的好处：本模块可以用假 planner 在纯 CPU 上
    全量单测，仓库里不留未验证的 CUDA 代码；等 GPU 环境回来，只补一个实现。
    """

    def plan(
        self,
        cameras: Sequence[Mapping[str, np.ndarray]],
        *,
        instruction: str,
        ego_status: Optional[Sequence[float]] = None,
    ) -> np.ndarray:
        """``cameras`` 是历史帧（旧→新），每帧是「位置名 → uint8 RGB」。

        ``ego_status`` 是 6 维自车状态，顺序对齐 Bench2Drive 训练口径
        ``[speed, ax, ay, angvel_x, angvel_y, steer]``。实现可以忽略它（假
        planner 就不需要），但**真模型必须吃**：前三项会进 prompt 文本。

        返回 ``(N, 2)`` 的**自车系累计轨迹**：``y`` 向前、``x`` 侧向，单位米。
        """
        ...


# --------------------------------------------------------------------- 六路


def map_cameras(images: Mapping[str, np.ndarray]) -> Dict[str, np.ndarray]:
    """把本仓库的 ``camera_id`` 图像换成官方的位置名。

    Raises:
        ValueError: 缺相机、或给了映射表里没有的 id（说明 rig 变了，
            静默忽略会让模型悄悄少一路视图）。
    """
    unknown = sorted(set(images) - set(UNIDRIVEVLA_CAMERA_MAP.values()))
    if unknown:
        raise ValueError(
            "收到未登记的相机 id：%s；本适配器只认 %s。rig 变了要同步改 "
            "UNIDRIVEVLA_CAMERA_MAP 与 EXPECTED_FACING"
            % (", ".join(unknown), ", ".join(sorted(UNIDRIVEVLA_CAMERA_MAP.values())))
        )
    mapped: Dict[str, np.ndarray] = {}
    missing: List[str] = []
    for position_name, camera_id in UNIDRIVEVLA_CAMERA_MAP.items():
        image = images.get(camera_id)
        if image is None:
            missing.append("%s(=%s)" % (position_name, camera_id))
            continue
        array = np.asarray(image)
        if array.ndim != 3 or array.shape[2] != 3:
            raise ValueError(
                "相机 %s 的图像应为 (H, W, 3)，得到 %r" % (camera_id, array.shape)
            )
        mapped[position_name] = array
    if missing:
        raise ValueError("六路图像不全，缺：%s" % ", ".join(missing))
    return mapped


def _images_from_multi_camera(multi: Any) -> Dict[str, np.ndarray]:
    """从 ``bev.contracts.MultiCameraFrame`` 取图。"""
    from ..bev.contracts import frame_image_to_rgb

    frames = getattr(multi, "frames", None)
    if frames is None:
        raise ValueError("extra['multi_camera'] 没有 frames 字段")
    images: Dict[str, np.ndarray] = {}
    for frame in frames:
        camera_id = getattr(frame, "camera_id", None)
        image = getattr(frame, "image", None)
        if camera_id is None or image is None:
            continue
        images[str(camera_id)] = np.asarray(frame_image_to_rgb(image))
    return images


def collect_cameras(obs: Observation) -> Dict[str, np.ndarray]:
    """从 ``Observation`` 取六路图像，并映射成官方位置名。

    取法按优先级：

    1. ``obs.cameras``（**契约以后加字段时**的首选，当前不存在）；
    2. ``obs.extra["multi_camera"]``（``CarlaEnv.multi_camera_frame()`` 的返回值）；
    3. ``obs.extra["cameras"]``（``camera_id -> ndarray``）。

    Raises:
        ValueError: 一样都没有，或图像不全。这是接线错误，要炸得响。
    """
    raw = getattr(obs, "cameras", None)
    if raw is not None:
        return map_cameras(dict(raw))

    multi = obs.extra.get("multi_camera")
    if multi is not None:
        return map_cameras(_images_from_multi_camera(multi))

    cameras = obs.extra.get("cameras")
    if cameras is not None:
        return map_cameras(dict(cameras))

    raise ValueError(
        "Observation 里没有六路图像。UniDriveVLA 需要六路，而契约的 Observation.frame "
        "只有单帧单相机；接入时请把六路放进 extra['multi_camera']（推荐，"
        "用 CarlaEnv(bev_rig=True).multi_camera_frame()）或 extra['cameras']。"
        "相关讨论见 docs/vla-adapter.md"
    )


# ------------------------------------------------------------------- 历史帧


def select_history(
    samples: Sequence[Tuple[float, Mapping[str, np.ndarray]]],
    now: float,
    *,
    interval_s: float,
    count: int,
    tolerance_s: Optional[float] = None,
) -> List[Mapping[str, np.ndarray]]:
    """按 ``interval_s`` 从缓存里挑 ``count`` 帧，返回**旧→新**。

    模型要的是固定张数，而仿真不一定给得齐（刚开始跑时没有历史）。策略是
    「取最接近目标时刻的一帧；实在没有就用已有最旧的一帧顶替」，并把这件事
    留给调用方在 ``meta`` 里说明，不假装历史是满的。

    Args:
        samples: ``[(sim_timestamp, cameras), ...]``，按时间无序也可。
        now: 当前时刻，用于算 ``now - k * interval_s``。
        interval_s: 相邻历史帧的目标间隔（秒）。
        count: 需要几帧（含当前帧）。
        tolerance_s: 允许离目标时刻多远，默认 ``2 * interval_s``。
    """
    if interval_s <= 0.0:
        raise ValueError("interval_s 必须为正数，得到 %r" % (interval_s,))
    if count < 1:
        raise ValueError("count 至少为 1，得到 %r" % (count,))
    if not samples:
        raise ValueError("没有可用的历史帧")

    tol = 2.0 * interval_s if tolerance_s is None else float(tolerance_s)
    ordered = sorted(samples, key=lambda item: float(item[0]))
    oldest = ordered[0][1]

    chosen: List[Mapping[str, np.ndarray]] = []
    for k in range(count):
        target = now - k * interval_s
        best = min(ordered, key=lambda item: abs(float(item[0]) - target))
        if abs(float(best[0]) - target) <= tol:
            chosen.append(best[1])
        else:
            chosen.append(oldest)
    chosen.reverse()  # 旧 → 新
    return chosen


# --------------------------------------------------------------- 轨迹转换


def _world_from_ego_frame(
    local: np.ndarray, pose: Tuple[float, float, float], lateral_sign: float
) -> np.ndarray:
    """``(x 侧向, y 前向)`` 的车体系点 → ``carla_world``。

    右向量取 ``(-sinθ, cosθ)``：CARLA 是左手系，yaw 增大朝向右手边，
    与 ``docs/ego-trajectory.md`` 约定一致。
    """
    x0, y0, yaw_deg = pose
    theta = math.radians(yaw_deg)
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    lateral = local[:, 0] * lateral_sign
    forward = local[:, 1]
    world_x = x0 + forward * cos_t + lateral * (-sin_t)
    world_y = y0 + forward * sin_t + lateral * (cos_t)
    return np.stack([world_x, world_y], axis=1)


def ego_points_to_trajectory(
    points: Any,
    *,
    pose: Optional[Tuple[float, float, float]],
    speed_mps: float = 0.0,
    interval_s: float = DEFAULT_INTERVAL_S,
    lateral_sign: float = 1.0,
    max_step_m: float = DEFAULT_MAX_STEP_M,
    source: str = TRAJECTORY_SOURCE,
    config_version: str = ADAPTER_CONFIG_VERSION,
) -> Optional[EgoTrajectory]:
    """模型的自车系轨迹 → ``EgoTrajectory``。

    自车位置作为 ``s_m=0`` 的起点插入，所以 ``length_m`` 是「还要走多远」，
    与 ``EgoTrajectory`` 的既有口径一致。

    Args:
        points: ``(N, 2)`` 累计轨迹，``y`` 前向、``x`` 侧向（正负见 ``lateral_sign``）。
        pose: ``(x, y, yaw_deg)``；``None`` 时输出 ``frame="ego_local"``、自车在原点。
        lateral_sign: ``+1`` 表示 ``x`` 正 = 右侧；校准时可能是 ``-1``。
        max_step_m: 单步上限，超了抛 ``ValueError``。

    Returns:
        ``EgoTrajectory``；若所有预测点都和自车重合（模型说「别动」），返回 ``None``，
        由调用方决定怎么停车。

    Raises:
        ValueError: 形状不对、含非有限数、或单步超上限。
    """
    array = np.asarray(points, dtype=float)
    if array.ndim != 2 or array.shape[1] != 2:
        raise ValueError("轨迹应为 (N, 2)，得到 %r" % (array.shape,))
    if array.shape[0] < 1:
        raise ValueError("轨迹至少要有 1 个点")
    if not np.all(np.isfinite(array)):
        raise ValueError("轨迹含非有限数")
    if interval_s <= 0.0:
        raise ValueError("interval_s 必须为正数，得到 %r" % (interval_s,))

    pose_used = pose if pose is not None else (0.0, 0.0, 0.0)
    frame = "carla_world" if pose is not None else "ego_local"
    world = _world_from_ego_frame(array, pose_used, lateral_sign)

    steps = np.linalg.norm(np.diff(np.vstack([np.zeros((1, 2)), array]), axis=0), axis=1)
    if float(steps.max()) > max_step_m:
        raise ValueError(
            "模型输出单步 %.3f m 超过上限 %.3f m，检查 interval_s 与单位"
            % (float(steps.max()), float(max_step_m))
        )

    # 重复点（车停着时模型会把同一个位置重复 N 次）直接丢掉，但要记住它原属
    # 第几步 —— 速度是「位移 / 经过的时间」，下标差就是经过了几个 interval。
    kept: List[Tuple[int, float, float]] = []
    for index in range(array.shape[0]):
        if float(steps[index]) <= MIN_POINT_STEP_M:
            continue
        kept.append((index, float(world[index, 0]), float(world[index, 1])))

    if not kept:
        return None

    ego_x, ego_y = float(pose_used[0]), float(pose_used[1])
    trajectory_points: List[TrajectoryPoint] = [
        TrajectoryPoint(
            s_m=0.0,
            x=ego_x,
            y=ego_y,
            # 起点航向用自车当前航向。若改用「到第一个预测点的方向」，s=0 处的
            # yaw 会在每帧被首段方向重写，纯追踪会在直道上也跟着抖。
            yaw_deg=float(pose_used[2]),
            v_mps=max(0.0, float(speed_mps)),
        )
    ]

    previous_index = -1
    previous_xy = (ego_x, ego_y)
    s_m = 0.0
    max_step = 0.0
    for index, x, y in kept:
        ds = math.hypot(x - previous_xy[0], y - previous_xy[1])
        elapsed = interval_s * float(index - previous_index)
        s_m += ds
        trajectory_points.append(
            TrajectoryPoint(
                s_m=s_m,
                x=x,
                y=y,
                yaw_deg=geometry.heading_deg(previous_xy, (x, y)),
                v_mps=max(0.0, ds / elapsed) if elapsed > 0.0 else 0.0,
            )
        )
        max_step = max(max_step, ds)
        previous_index = index
        previous_xy = (x, y)

    return EgoTrajectory(
        points=tuple(trajectory_points),
        frame=frame,
        source=source,
        config_version=config_version,
        # 允许的相邻点间距必须覆盖模型真实步长（高速下一个 0.5 s 步可能 > 5 m），
        # 否则 EgoTrajectory 会拿「重采样漏段」的理由拒绝一条合法轨迹。
        max_gap_m=max(5.0, max_step * 1.05),
    )


# ------------------------------------------------------------------- 适配器


def _describe_map() -> Dict[str, Any]:
    return {
        "camera_map": dict(UNIDRIVEVLA_CAMERA_MAP),
        "camera_order": list(DEFAULT_CAMERA_ORDER),
        "trajectory_source": TRAJECTORY_SOURCE,
        "adapter_config_version": ADAPTER_CONFIG_VERSION,
    }


@register("unidrivevla")
class UniDriveVLAAdapter:
    """把 UniDriveVLA 接进 ``VLAAdapter`` 契约。

    Args:
        planner: 注入的推理实现（见 ``Planner``）。为 ``None`` 时不在这里建模型，
            第一次 ``act()`` 才报错并指向 GPU 环境 —— 契约要求不在 ``__init__``
            里加载权重，和「别把显存挤爆」是同一件事。
        history_len: 送进模型的历史帧数（含当前帧）。
        interval_s: 相邻轨迹点与相邻历史帧的时间间隔（秒）。
        lateral_sign: 模型 ``x`` 正方向对应的侧向符号，``+1`` = 右侧。
        max_step_m: 单步上限（米），超过按模型输出非法处理。
        follower: 轨迹 → ``Action`` 的跟随器，默认 ``PurePursuitFollower()``。
        latency_hint_s: 实测单次推理耗时（秒），老实填。
    """

    name = "unidrivevla"

    def __init__(
        self,
        planner: Optional[Planner] = None,
        *,
        history_len: int = 4,
        interval_s: float = DEFAULT_INTERVAL_S,
        lateral_sign: float = 1.0,
        max_step_m: float = DEFAULT_MAX_STEP_M,
        follower: Optional[PurePursuitFollower] = None,
        latency_hint_s: float = DEFAULT_LATENCY_S,
        max_buffered: int = 16,
        plan_every_n: int = 1,
    ) -> None:
        if history_len < 1:
            raise ValueError("history_len 至少为 1，得到 %r" % (history_len,))
        if lateral_sign not in (1.0, -1.0):
            raise ValueError("lateral_sign 只接受 +1.0 或 -1.0，得到 %r" % (lateral_sign,))
        self._planner = planner
        self._history_len = int(history_len)
        self._interval_s = float(interval_s)
        self._lateral_sign = float(lateral_sign)
        self._max_step_m = float(max_step_m)
        self._follower = follower or PurePursuitFollower()
        self._latency_s = float(latency_hint_s)
        self._max_buffered = max(int(max_buffered), self._history_len + 1)
        #: 每 N 个控制步才真跑一次模型，中间沿用上一条**世界系**轨迹。
        #: 模型输出本来就是 6 点 × interval_s 的前瞻（默认 3 s），没必要每 50 ms 重算；
        #: 闭环里单帧推理 4 s，每步都调会把一趟 35 s 场景拖成 40 分钟。
        #: 1 = 保持旧行为（每步都调）。
        self._plan_every_n = max(1, int(plan_every_n))
        self._cached_trajectory: Any = None
        self._reuse_left = 0
        self._instruction = ""
        self._samples: List[Tuple[float, Dict[str, np.ndarray]]] = []
        #: 拿不到 ``extra['ego_state']`` 而退回全 0 的次数。非 0 说明这批记录里
        #: 模型看到的是「速度 0 m/s」，解读结果时要先扣掉这个前提。
        self.ego_status_missing: int = 0

    # ---- 契约要求的三个成员 -----------------------------------------
    @property
    def latency_hint_s(self) -> float:
        return self._latency_s

    def reset(self, instruction: str) -> None:
        self._instruction = str(instruction)
        self._samples.clear()
        self._cached_trajectory = None
        self._reuse_left = 0

    def act(self, obs: Observation) -> Action:
        cameras = collect_cameras(obs)  # 接线错误要炸，不要静默返回停车
        self._remember(float(obs.timestamp), cameras)
        history = select_history(
            self._samples,
            float(obs.timestamp),
            interval_s=self._interval_s,
            count=self._history_len,
        )
        history_complete = len(self._samples) >= self._history_len

        reused = False
        ego_status: Optional[np.ndarray] = None
        if self._cached_trajectory is not None and self._reuse_left > 0:
            # 沿用上一条轨迹。它在世界系里，所以车往前走了也不用重算，
            # Pure Pursuit 拿当前位姿照样能跟。
            self._reuse_left -= 1
            trajectory = self._cached_trajectory
            pose = self._pose_of(obs)
            reused = True
        else:
            planner = self._require_planner()
            ego_status = ego_status_from_state(obs.extra.get("ego_state"))
            if ego_status is None:
                # 没有自车状态就按全 0 传，但记一笔：模型会看到「速度 0 m/s」
                # 而图像在动，这种矛盾不能被静默吞掉。
                self.ego_status_missing += 1
            raw = planner.plan(
                history, instruction=self._instruction, ego_status=ego_status
            )
            try:
                pose = self._pose_of(obs)
                trajectory = ego_points_to_trajectory(
                    raw,
                    pose=pose,
                    speed_mps=float(obs.speed_mps),
                    interval_s=self._interval_s,
                    lateral_sign=self._lateral_sign,
                    max_step_m=self._max_step_m,
                )
            except ValueError as exc:
                return self._fail_safe("模型轨迹不可用：%s" % exc)
            self._cached_trajectory = trajectory
            self._reuse_left = self._plan_every_n - 1

        if trajectory is None:
            return self._fail_safe("模型预测位移为 0（全部点与自车重合）")

        action = self._follower.compute(
            trajectory,
            pose if pose is not None else (0.0, 0.0, 0.0),
            current_speed_mps=float(obs.speed_mps),
        )
        meta = dict(action.meta)
        meta.update(
            {
                "adapter": self.name,
                "adapter_config_version": ADAPTER_CONFIG_VERSION,
                "trajectory_source": trajectory.source,
                "trajectory_frame": trajectory.frame,
                "trajectory_points": len(trajectory.points),
                "trajectory_length_m": trajectory.length_m,
                "latency_hint_s": self._latency_s,
                "history_len": len(history),
                "history_complete": history_complete,
                "trajectory_reused": reused,
                "plan_every_n": self._plan_every_n,
                "lateral_sign": self._lateral_sign,
                # 让记录能区分「这个 checkpoint 拿到了真实自车状态」和
                # 「又退回了全 0」。前者才代表 conditioning 是完整的；
                # 沿用上一条轨迹的那几步压根没调模型，记 "skipped"，
                # 不然会被误读成「模型看到的是 0 速度」。
                "ego_status_source": (
                    "skipped"
                    if reused
                    else ("ego_state" if ego_status is not None else "zeros")
                ),
            }
        )
        return replace(action, meta=meta)

    # ---- 其余 -------------------------------------------------------
    def describe(self) -> Dict[str, Any]:
        info = _describe_map()
        info.update(
            {
                "history_len": self._history_len,
                "interval_s": self._interval_s,
                "lateral_sign": self._lateral_sign,
                "max_step_m": self._max_step_m,
                "latency_hint_s": self._latency_s,
                "planner": None if self._planner is None else type(self._planner).__name__,
                "follower": type(self._follower).__name__,
            }
        )
        return info

    def _remember(self, timestamp: float, cameras: Dict[str, np.ndarray]) -> None:
        self._samples.append((timestamp, cameras))
        if len(self._samples) > self._max_buffered:
            del self._samples[: len(self._samples) - self._max_buffered]

    def _require_planner(self) -> Planner:
        if self._planner is not None:
            return self._planner
        raise RuntimeError(
            "UniDriveVLAAdapter 没有注入 planner。模型推理要在有 GPU 与 UniDriveVLA 的"
            "环境里跑（学校算力平台），本仓库只保留接口与转换逻辑；"
            "参见 tools/vla/setup_env.sh 与 docs/vla-adapter.md"
        )

    @staticmethod
    def _pose_of(obs: Observation) -> Optional[Tuple[float, float, float]]:
        """从 ``extra`` 取自车位姿；没有就退化成 ``ego_local``。

        位姿是「传感器伙伴」而不是真值，所以放在 ``extra`` 里不违反
        「模型不许吃真值」那条。给了位姿，轨迹才能进 ``carla_world``，
        recorder 与重放才有意义。
        """
        for key in ("ego_pose", "ego_state", "ego"):
            raw = obs.extra.get(key)
            if raw is not None:
                return _pose_of(raw)
        return None

    @staticmethod
    def _fail_safe(reason: str) -> Action:
        """模型给了不能用的东西时的兜底：刹停，并把原因写进 ``meta``。

        不在 ``act()`` 里抛异常，因为契约要求它必须返回一个 ``Action``；
        上层 ``AgentLoop`` 另有 watchdog 处理超时，这里只负责「别把垃圾送进控制」。
        """
        return Action(
            throttle=0.0,
            brake=1.0,
            steer=0.0,
            intent="STOP",
            meta={"adapter": "unidrivevla", "fail_safe": True, "reason": reason},
        )
