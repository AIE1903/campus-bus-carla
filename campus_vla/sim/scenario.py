"""场景搭建与运行时。

一个场景 = 一份 yaml（考卷）+ 这里的一段搭建逻辑：

    route_length_m   任务长度，用来判断「任务完成」
    ego.initial_speed_mps  初始车速（proposal 的 3 / 5 / 8 m/s 扫描轴）
    targets[]        目标列表，逐个 spawn
        kind            vehicle | pedestrian
        blueprint       仅 vehicle：CARLA 蓝图 id
        offset_m        纵向距离（米）
        lateral_m       横向偏移（米，正=右侧）
        trigger_time_s  仅 pedestrian：第几秒开始横穿
        speed_mps       仅 pedestrian：横穿速度
        cross_to_lateral_m  仅 pedestrian：横穿到哪一侧

行人不用 CARLA 的 AI 控制器，而是**逐帧脚本移动**：
    - 不依赖地图的导航网格（换了地图也能跑）
    - 触发时刻、速度完全可控，实验可复现
代价是行人不会避让、也不会绕障碍——对「定时横穿」这个场景正好够用。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from .traffic import TrafficFlow


@dataclass
class CrossingWalker:
    """定时横穿的行人。由 ScenarioRuntime.update() 逐帧推进。"""

    actor: Any
    direction_x: float
    direction_y: float
    speed_mps: float
    trigger_s: float
    target_lateral_m: float
    carla: Any
    travelled_m: float = 0.0
    _last_t: Optional[float] = None

    @property
    def started(self) -> bool:
        return self._last_t is not None

    def update(self, sim_time: float) -> None:
        if sim_time < self.trigger_s:
            return
        if self._last_t is None:
            self._last_t = sim_time
            return

        dt = sim_time - self._last_t
        self._last_t = sim_time
        if dt <= 0:
            return

        step = self.speed_mps * dt
        self.travelled_m += step
        transform = self.actor.get_transform()
        location = transform.location
        location.x += self.direction_x * step
        location.y += self.direction_y * step
        self.actor.set_transform(self.carla.Transform(location, transform.rotation))


class ScenarioRuntime:
    """把一份场景 yaml 变成实际存在于世界里的目标，并在每帧推进。"""

    def __init__(self, env: Any, spec: Dict[str, Any], routes: Any = None) -> None:
        self.env = env
        self.spec = spec
        self.carla = env.carla
        self.routes = routes
        self.route_length_m = float(spec.get("route_length_m") or 0.0)
        self.targets: List[Any] = []
        self.walkers: List[CrossingWalker] = []
        self.traffic: Optional[TrafficFlow] = None
        self._start_time: float = 0.0
        self._build()

    # ------------------------------------------------------------ 搭建

    def _build(self) -> None:
        ego = self.spec.get("ego") or {}
        initial_speed = float(ego.get("initial_speed_mps") or 0.0)
        if initial_speed > 0:
            self.env.set_ego_speed(initial_speed)

        for target in self.spec.get("targets") or []:
            kind = str(target.get("kind", "vehicle"))
            offset_m = float(target.get("offset_m") or 0.0)
            lateral_m = float(target.get("lateral_m") or 0.0)

            if kind == "pedestrian":
                self._spawn_pedestrian(target, offset_m, lateral_m)
            elif target.get("route_id"):
                # 校园场景：按「路线 + 弧长」摆目标，而不是 ego 正前方若干米。
                # 弯道上正前方 40 m 可能已经在路外，只有路线弧长保证在车道内。
                actor = self._spawn_on_route(target)
                self.targets.append(actor)
            else:
                actor = self.env.spawn_obstacle(
                    offset_m=offset_m,
                    blueprint_id=str(target.get("blueprint") or "vehicle.audi.tt"),
                    lateral_m=lateral_m,
                )
                self.targets.append(actor)

        # 背景动态交通（可选）。放在目标之后，避免它占掉目标的出生点。
        traffic_cfg = self.spec.get("traffic")
        if traffic_cfg:
            self.traffic = TrafficFlow(
                self.env,
                vehicles=int(traffic_cfg.get("vehicles") or 0),
                pedestrians=int(traffic_cfg.get("pedestrians") or 0),
                seed=int(traffic_cfg.get("seed") or 0),
            )

        # 场景搭完之后才定起点：初始车速那一段不算进任务里程
        self.env.mark_start()
        # ★ 记下本场景开始的仿真时刻。trigger_time_s 是**相对这个时刻**的秒数，
        #   不是 CARLA 的绝对 elapsed_seconds（那个数动辄几千秒）。
        #   第一版直接拿绝对时间和 trigger 比，导致「7 秒触发」变成「第 0 秒就触发」，
        #   行人早早走完，车到时路上空无一人——场景看着 PASS，其实什么都没测。
        self._start_time = self.env.world_time

    def _spawn_on_route(self, target: Dict[str, Any]) -> Any:
        """按「路线 + 弧长 + 横向偏移」摆一个目标。

        校园路线是弯的，「ego 正前方 N 米」在弯道上可能落到路肩／建筑里。
        这里用导出路线库的世界坐标，目标一定落在同一条路线上：

        - ``route_id``：路线库里的 id（必填）；
        - ``route_s_m``：沿路线的弧长（必填）；
        - ``lateral_m``：相对路线的横向偏移，正=右侧（默认 0，即车道中心）；
        - ``yaw_offset_deg``：朝向偏移，默认 180（车头朝自车，模拟迎面占道）；
        - ``z_offset_m``：离地高度，默认 0.3。
        """
        if self.routes is None:
            raise ValueError(
                "场景目标用了 route_id，但运行器没有注入路线库："
                "请用 --routes 给出导出的路线 JSON"
            )
        route_id = str(target["route_id"])
        route = self.routes.get(route_id)
        s_m = float(target.get("route_s_m"))
        x, y, yaw_deg = route.at(s_m)
        lateral_m = float(target.get("lateral_m") or 0.0)
        if abs(lateral_m) > 0.0:
            # CARLA 左手系：forward=(cos yaw, sin yaw)，right=(sin yaw, -cos yaw)
            import math as _math

            rad = _math.radians(yaw_deg)
            x += lateral_m * _math.sin(rad)
            y -= lateral_m * _math.cos(rad)
        yaw = yaw_deg + float(target.get("yaw_offset_deg", 180.0))
        return self.env.spawn_obstacle_at(
            x=x,
            y=y,
            yaw_deg=yaw,
            blueprint_id=str(target.get("blueprint") or "vehicle.audi.tt"),
            z_offset_m=float(target.get("z_offset_m", 0.3)),
        )

    def _spawn_pedestrian(self, target: Dict[str, Any], offset_m: float, lateral_m: float) -> None:
        actor = self.env.spawn_walker(forward_m=offset_m, lateral_m=lateral_m)

        cross_to = float(target.get("cross_to_lateral_m", -lateral_m))
        # 从 lateral_m 走向 cross_to：方向 = right * sign(cross_to - lateral_m)
        sign = 1.0 if cross_to >= lateral_m else -1.0
        right = self.env.ego.get_transform().get_right_vector()

        self.walkers.append(
            CrossingWalker(
                actor=actor,
                direction_x=right.x * sign,
                direction_y=right.y * sign,
                speed_mps=float(target.get("speed_mps") or 1.4),
                trigger_s=float(target.get("trigger_time_s") or 0.0),
                target_lateral_m=cross_to,
                carla=self.carla,
            )
        )
        self.targets.append(actor)

    # ------------------------------------------------------------ 运行时

    def update(self, sim_time: float) -> None:
        """每个仿真步调用一次。行人的移动在这里发生。

        Args:
            sim_time: CARLA 的绝对仿真时间（elapsed_seconds）。
                这里先换算成**相对本次运行起点**的秒数，再交给行人，
                因为场景文件里的 trigger_time_s 是相对时间。
        """
        t_rel = sim_time - self._start_time
        for walker in self.walkers:
            walker.update(t_rel)

    @property
    def completed(self) -> bool:
        return self.route_length_m > 0 and self.env.progress_m >= self.route_length_m

    def close(self) -> None:
        """先收交通，再让 env 收自己的 actor。"""
        if self.traffic is not None:
            self.traffic.close()
            self.traffic = None


def build(env: Any, spec: Dict[str, Any], routes: Any = None) -> ScenarioRuntime:
    """按场景 dict 搭建世界。

    ``routes`` 只给「按路线弧长摆目标」的校园场景用；普通 ego 相对场景不用传。
    """
    return ScenarioRuntime(env, spec, routes)
