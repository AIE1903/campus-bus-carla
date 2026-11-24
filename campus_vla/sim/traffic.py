"""背景动态交通：用 CARLA 的 Traffic Manager 让 NPC 自己开车、自己走路。

和 scenarios 里的「目标」不是一回事：

    目标（targets）   受我们摆布，位置/时刻精确，用来做**受控实验**
    交通（traffic）   不受控，只是让世界活起来，顺便给感知制造多目标干扰

设计约束：

1. **必须同步模式**。CARLA 的 TM 有自己的时钟，世界同步了 TM 也必须同步，
   否则 NPC 会按墙钟跑，和我们的 tick 对不上，录制出来的轨迹无法复现。
2. **用固定 seed**。TM 的行为有随机性，但 seed 定住之后同一份代码跑出来的
   车流是基本一致的——够做对比实验。
3. **别在自车头上生成**。出生点离自车太近会直接堵死，或者刚起步就撞上。
"""

from __future__ import annotations

import random
from typing import Any, List, Optional

from .world import ROLE_TRAFFIC

#: Traffic Manager 的默认端口（和 CARLA 服务器端口不同）
TM_PORT = 8000

#: 交通参与者离开自车起点的最小距离（米）
MIN_CLEARANCE_M = 30.0


class TrafficFlow:
    """一批交给 TM 自动驾驶的车辆和行人。"""

    def __init__(
        self,
        env: Any,
        vehicles: int = 10,
        pedestrians: int = 6,
        seed: int = 0,
    ) -> None:
        self.env = env
        self._carla = env.carla
        self._vehicles: List[Any] = []
        self._walkers: List[Any] = []
        self._controllers: List[Any] = []

        rng = random.Random(seed)
        self.tm = env.client.get_trafficmanager(TM_PORT)
        self.tm.set_synchronous_mode(True)
        self.tm.set_random_device_seed(seed)

        ego_loc = env.ego.get_transform().location
        self._spawn_vehicles(rng, vehicles, ego_loc)
        self._spawn_pedestrians(rng, pedestrians, ego_loc)

    # ------------------------------------------------------------ 生成

    def _spawn_vehicles(self, rng: random.Random, count: int, ego_loc: Any) -> None:
        if count <= 0:
            return
        world = self.env.world
        blueprints = world.get_blueprint_library().filter("vehicle.*")
        points = [
            p for p in world.get_map().get_spawn_points()
            if p.location.distance(ego_loc) > MIN_CLEARANCE_M
        ]
        rng.shuffle(points)

        for point in points:
            if len(self._vehicles) >= count:
                break
            blueprint = rng.choice(blueprints)
            blueprint.set_attribute("role_name", ROLE_TRAFFIC)
            try:
                actor = world.spawn_actor(blueprint, point)
            except RuntimeError:
                continue        # 出生点被占，跳过
            actor.set_autopilot(True, self.tm.get_port())
            self._vehicles.append(actor)

    def _spawn_pedestrians(self, rng: random.Random, count: int, ego_loc: Any) -> None:
        if count <= 0:
            return
        world = self.env.world
        carla = self._carla
        walker_blueprints = world.get_blueprint_library().filter("walker.pedestrian.*")
        controller_blueprint = world.get_blueprint_library().find("controller.ai.walker")
        if not walker_blueprints:
            return

        for _ in range(count):
            location = world.get_random_location_from_navigation()
            if location is None or location.distance(ego_loc) < MIN_CLEARANCE_M:
                continue
            blueprint = rng.choice(walker_blueprints)
            blueprint.set_attribute("role_name", ROLE_TRAFFIC)
            try:
                walker = world.spawn_actor(blueprint, carla.Transform(location))
                controller = world.spawn_actor(
                    controller_blueprint, carla.Transform(), attach_to=walker
                )
            except RuntimeError:
                continue

            controller.start()
            controller.set_max_speed(1.4)
            target = world.get_random_location_from_navigation()
            if target is not None:
                controller.go_to_location(target)

            self._walkers.append(walker)
            self._controllers.append(controller)

    # ------------------------------------------------------------ 生命周期

    @property
    def actor_count(self) -> int:
        return len(self._vehicles) + len(self._walkers)

    def close(self) -> None:
        """先停控制器再销毁 actor——顺序反了会留下孤儿控制器。"""
        for controller in self._controllers:
            try:
                controller.stop()
                controller.destroy()
            except RuntimeError:
                pass
        self._controllers.clear()

        for actor in [*self._walkers, *self._vehicles]:
            try:
                actor.destroy()
            except RuntimeError:
                pass
        self._walkers.clear()
        self._vehicles.clear()

        try:
            self.tm.set_synchronous_mode(False)
        except RuntimeError:
            pass
