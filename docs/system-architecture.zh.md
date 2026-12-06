# 系统结构详解（第 4 页底稿）

> 目的：把「CARLA 仿真底座 → 三条决策路线 → 同一套指标」这条链讲清楚。
> **状态：底稿。** 与代码不一致处，以仓库代码为准（本页刚修正了两处：mission 不是适配器、校巴蓝图用通配匹配）。
> 所有结论都能在仓库里找到对应文件；文中的路径都相对于仓库根目录 `campus-bus-carla/`。

---

## 0. 一句话总览

系统是**一个同步模式的 CARLA 世界 + 一个 20 Hz 的控制循环 + 可替换的决策适配器**：

```
        ┌─────────────────────────────── CarlaEnv（仿真层）───────────────────────────────┐
        │  CARLA world (fixed_delta 0.05 s)  ·  12 m bus  ·  前视相机  ·  六路相机(BEV)      │
        │  tick(action) → apply_control → world.tick() → 读图/真值/位姿 → TickResult        │
        └───────────────────────────────────────┬─────────────────────────────────────────┘
                                                │ TickResult（一帧）
                                                ▼
        ┌─────────────────────────────── AgentLoop（控制层）─────────────────────────────┐
        │  20 Hz 主循环  ·  推理在线程池异步跑  ·  超时/过期/迟到保护  ·  ControlOverride    │
        │  每 tick：取动作 → env.tick(action) → recorder.write(...) → 采用/丢弃推理结果      │
        └───────────────────────────────────────┬─────────────────────────────────────────┘
                                                │ Observation（一帧输入）
                                                ▼
        ┌──────────────────────────── VLAAdapter（决策层，可替换）──────────────────────────┐
        │  rule_yolo / rule_temporal：YOLO → 测距 → 规则 → Action                            │
        │  unidrivevla：六路历史 → 模型 → 6 点轨迹 → EgoTrajectory → PurePursuit → Action     │
        │  注：mission 不是适配器；MissionRunner 用 ControlOverride 包住现有适配器             │
        └───────────────────────────────────────┬─────────────────────────────────────────┘
                                                │ Action(throttle, brake, steer, intent, meta)
                                                ▼
        ┌──────────────────────── recorder / metrics（证据层）────────────────────────────┐
        │  frames.jsonl  ·  inferences.jsonl  ·  events.jsonl  ·  missions.jsonl           │
        │  metrics.py：安全 / 进度 / 横向误差 / 停站 / 舒适 / 延迟                            │
        └─────────────────────────────────────────────────────────────────────────────────┘
```

三条路线**不是三套系统**：它们只是 `VLAAdapter` 的三个实现，仿真、循环、记录、指标完全共用。

---

## 1. 一次 run 的调用链（从命令行到第一帧动作）

入口是 `scripts/run_demo.py::main()`：

```python
spec     = scenarios.load(args.scenario)        # 读 scenarios/*.yaml
adapter  = build(args.adapter)                  # campus_vla/vla/registry.py 里注册的适配器
env      = CarlaEnv(port=..., town=..., ego_spawn=..., ego_waypoint=...)
runtime  = build_scenario(env, spec)            # 建交通/障碍/行人，写 scenario 元数据
loop     = AgentLoop(env, adapter, recorder=..., on_tick=..., max_inference_s=5.0,
                     max_observation_age_s=1.0)
summary  = loop.run(duration_s=args.duration)   # 主循环
```

对应顺序：

1. **场景**：`scenarios/*.yaml` 定义 `town`、`ego.spawn_xodr`、`traffic`、障碍物和成功判据。
2. **适配器**：`campus_vla/vla/registry.py` 用 `@register("yolo_rule")` 之类注册；`build(name)` 实例化。
3. **世界**：`CarlaEnv.__init__` 连 CARLA、加载地图、生成自车、挂相机、挂碰撞传感器、静置若干帧。
4. **场景构建**：`campus_vla/sim/scenario.py::build` 生成交通车、障碍物、行人，并把 `scenario` 元数据写进 `meta.json`。
5. **主循环**：`AgentLoop.run()` 反复「取动作 → 推进世界 → 记录 → 异步收结果」，直到仿真时间到 `duration_s`。
6. **收尾**：写 `summary.json`（帧数、碰撞、平均速度、vla_calls、held 帧等），`scripts/summarize_run.py` 汇总。

---

## 2. 仿真层：`CarlaEnv`（`campus_vla/sim/world.py`）

### 2.1 初始化做了什么

| 步骤 | 代码 | 说明 |
|---|---|---|
| 连接 | `carla.Client(host, port)`，`set_timeout(20 s)` | 默认 `127.0.0.1:2000` |
| 加载地图 | `load_world(town)` 或 `get_world()` | 自定义地图靠服务端 `-game <umap>` 启动，`TOWN=None` |
| 同步设置 | `_apply_settings`：`fixed_delta_seconds = 0.05` | **20 Hz**，两次跑能复现同一条轨迹 |
| 出生 | `_resolve_spawn_point()` | 支持 `ego_spawn{"road_id","lane_id","s","height_m"}` 或 `ego_waypoint(road, lane, s)`，否则用 26 个出生点里的第一个 |
| 自车 | `_spawn_ego()`，`_pick_vehicle()` | 优先 `vehicle.*bus*`，找不到退 `european_hgv` / `fusorosa` |
| 静置 | `_settle(ticks=20)` | 等悬挂落稳，否则「给油门不动」 |
| 相机 | `_attach_camera()` | 单前视 640×360、FOV 110°、pitch −19°、车顶 |
| 六路 | `_attach_bev_cameras()` / `multi_camera_frame()` | 六路 RGB，按 `camera_specs` 的 `bus-proposed-v2` |
| 碰撞 | `_attach_collision_sensor()` | 记录 `TickResult.collision` |

### 2.2 `tick(action)`：一帧到底发生什么

```python
def tick(self, action):
    self._collided = False
    self._ego.apply_control(carla.VehicleControl(
        throttle=action.throttle, brake=action.brake, steer=action.steer))
    self.world.tick()                       # 推进一个 0.05 s 仿真步
    truth = self.truth_distance_m()         # 前保险杠中点 → 最近目标表面间隙
    snapshot = self.world.get_snapshot()
    return TickResult(
        timestamp=snapshot.timestamp.elapsed_seconds,
        frame=self._next_image(),           # 前视相机这一帧
        speed_mps=self.speed_mps,
        truth_distance_m=...,
        truth_target=...,
        truth_in_corridor=...,
        collision=self._collided,
        progress_m=self.progress_m,
        ego_state=ego_state_from_actor(...),
    )
```

`TickResult` 的字段就是「一帧的全部事实」：

| 字段 | 含义 |
|---|---|
| `timestamp` | 仿真时间（秒） |
| `frame` | 前视相机图像（RGB，640×360） |
| `speed_mps` | 自车速度 |
| `truth_distance_m` | 前保险杠中点到最近障碍物**表面**的间隙（真值，只在评估/对比用） |
| `truth_target` / `truth_in_corridor` | 目标类型、是否在 ±1.75 m 走廊内 |
| `collision` | 这一帧是否发生碰撞 |
| `progress_m` | 沿路线走过的里程 |
| `ego_state` | 位姿（x, y, yaw, 速度），供轨迹跟随使用 |

**关键点**：适配器拿到的 `Observation` **不含真值距离**——真值只进 `TickResult` 和记录文件，用来评分。YOLO 路线必须自己从图像估距，`mock` 路线才直接吃真值，两者因此能对比「感知差异」。

---

## 3. 契约层：`campus_vla/vla/base.py`

```python
@dataclass(frozen=True)
class Observation:
    timestamp: float
    frame: np.ndarray          # 单张 RGB
    speed_mps: float
    instruction: str
    extra: dict                # 六路图、历史等放这里

@dataclass(frozen=True)
class Action:
    throttle: float
    brake: float
    steer: float
    intent: str
    meta: dict

class VLAAdapter:
    name: str
    latency_hint_s: float
    def reset(self, instruction: str) -> None: ...
    def act(self, obs: Observation) -> Action: ...
```

设计取舍：

- **契约只保证单图**。六路图放 `extra["multi_camera"]`，这样旧的单目适配器不用改。
- **计划/轨迹不进契约**。VLM 的计划是 mission 层内部产物；VLA 的轨迹是适配器内部中间量。契约只认 `Action`，循环不需要知道模型输出的是轨迹还是规则。
- **`latency_hint_s`** 让循环知道「这个适配器大概多慢」，用于调度与记录，不参与安全判定（安全由超时/过期兜底）。

---

## 4. 控制层：`AgentLoop`（`campus_vla/agent/loop.py`）

### 4.1 线程模型

- 主线程：**20 Hz** 控制，每 `world.tick()` 一次。
- 工作线程：`ThreadPoolExecutor(max_workers=1)`，同一时刻最多一次推理在飞。
- 为什么单 worker：CARLA 是同步世界，控制节拍不能被推理堵住；单 worker 又保证不会堆积多个过期请求。

### 4.2 每个 tick 的判定顺序（很重要）

`run()` 的循环体顺序是：

1. **检查 `ControlOverride`**（mission 层注入）：暂停/中止/无合法计划 → 记 `inference_overridden`。
2. **判超时**：`future` 未完成且超过 `max_inference_s=5.0` → 记 `timeouts`，动作 = 安全刹车。
3. **判观测过期**：当前动作来自推理、且 `world_time - observation_timestamp > max_observation_age_s=1.0` → 改 `stale_observation`，动作 = 停车。
4. **override 覆盖**：`action = override.action`（优先级最高）。
5. **推进世界**：`env.tick(applied)`，记帧、速度、碰撞、`on_tick`、`recorder.write(...)`。
6. **收异步结果**：`future.done()` 时，
   - 若已被 override 覆盖 → 记 `discarded_supervisor`（**不执行**）；
   - 若已超时 → 记 `late`（**不执行**，只记录）；
   - 否则采用，动作在下个 tick 生效。

### 4.3 三种保护与统计

| 场景 | 字段 | 行为 |
|---|---|---|
| 推理超过 5 s | `timeouts` | 立即刹车，结果作废 |
| 动作依据的观测超过 1 s | `stale_action_expiries` | 改停车 |
| 结果回来时已超时/被 override | `late` / `discarded_supervisor` | 只写 `inferences.jsonl`，不执行 |
| 适配器抛异常/动作非法 | `errors` | 安全动作 |

`run()` 返回的 summary 里带 `submitted / completed / timeouts / stale / late / errors / watchdog_frames / supervisor_discards`，评审时「多少帧是模型在开、多少帧是保护在开」一目了然。

### 4.4 `ControlOverride` 是什么

```python
@dataclass
class ControlOverride:
    action: Action
    action_source: str      # 例如 "mission_supervisor"
    reason: str             # "no_plan" / "paused" / "aborted"
    discard_inference: bool # 是否同时作废在飞的推理
```

`mission/runner.py` 把它注入 `AgentLoop(control_override=...)`：没有合法计划时返回 `Action(brake=1.0)` 并标记 `discard_inference=True`，于是「模型就算回来了也不许开」。

---

## 5. 三条路线怎么接进来

### 5.1 `rule_yolo`（`campus_vla/vla/rule_yolo.py` + `perception/` + `vla/rules.py`）

```
Observation.frame
  → YoloDetector(yolo11n.pt, conf=0.25, iou=0.45, imgsz=640)      perception/yolo.py
  → measure_detections(...)   # bbox 底边 + 地面假设 → 距离/横向偏移 perception/measurement.py
  → 只留 6 类障碍，按走廊 ±1.75 m 过滤，取最近
  → FixedRuleController.decide(distance, speed)                    vla/rules.py
       distance ≤ 2.5 m           → STOP（brake=1.0）
       2.5 < distance ≤ 15 m      → BRAKE（目标速度线性下降，下限 1.0 m/s）
       distance > 15 m 或无目标  → CRUISE（5.0 m/s）
  → Action(throttle, brake, steer=0, intent=...)
```

要点：

- **只控纵向**：`decide()` 不传 steer，转向恒为 0。所以这条线只在直道/缓弯场景验证，不能当完整自动驾驶。
- **丢失保持 200 帧（10 s）**：目标贴到 2–3 m 时 YOLO 会整帧丢检，没有记忆就会直接撞上去。
- **真值不进决策**：`mock` 和 `yolo_rule` 共用同一个 `FixedRuleController`，区别只在距离来源（真值 vs 图像），所以两者成绩差异可以直接归因到感知。

### 5.2 `mission`（VLM + 指令，`campus_vla/mission/`）

```
instruction + 当前帧
  → qwen_planner（Qwen2.5-VL-7B-Instruct, prompt v5） → 计划 JSON
  → schema.py 校验（白名单 / 1–200 m / 单技能 / 拒绝未知字段）
  → executor.py：技能 → 航线（follow_route）/ 站点（stop_at_station）/ 直行（go_forward）
  → runner.py：构造 AgentLoop(control_override=mission_override)
  → AgentLoop 每 tick 问一次 override
```

要点：

- **模型只出计划**，不出油门/刹车/转向/坐标。
- **无计划不授权**：`WAITING_FOR_PLAN` / `REJECTED` 状态下 override 返回刹车。
- **技能语义**：`go_forward(distance_m)`、`stop`、`follow_route(route_id)`、`stop_at_station(station_id, dwell_s, stop_radius_m)`。
- **参数**：规划超时 30 s、观测年龄 5 s、失败后保持 1.5 s、停稳 0.1 m/s 持续 1 s、站点停留 10 s/半径 5 m。
- **现状**：schema/执行器/适配器有 10 个测试文件；真实 Qwen 与 CARLA **未联跑**。

### 5.3 `unidrivevla`（`campus_vla/vla/unidrivevla.py`）

```
Observation.extra["multi_camera"]（六路历史，0.5 s）
  → map_cameras()：本仓库 camera_id → 官方位置名（FRONT_LEFT ↔ left_front 按朝向对位）
  → planner（注入的外部模型：UniDriveVLA Stage 3）
  → trajectory_xy (6, 2) 自车系，x 右 / y 前，0.5 s 间隔
  → EgoTrajectory（重采样成 s/yaw/v）
  → PurePursuitFollower.compute() → Action(throttle, brake, steer)
```

要点：

- **适配器不含 CUDA 代码**，模型通过 `planner` 注入；仓库只负责契约、对位、轨迹转动作。
- `source="unidrivevla"`、`latency_hint_s=0.905`、单步最大 15 m。
- `lateral_sign=+1` **未实测**：x 正方向到底对应左还是右，需要一段右转弯道对比 CARLA 真值 yaw 才能定。
- **现状**：离线 20/20 帧（中位 1.079 s），官方闭环 DS 80/60 是 PR #24 作者跑的；下园实拍没有（相机渲染 1–3 帧即静默）。

---

## 6. 记录与指标

### 6.1 文件（`campus_vla/recorder.py`）

| 文件 | 内容 |
|---|---|
| `frames.jsonl` | 每帧：时间、速度、动作、`decision`（来源/推理 id/观测年龄）、真值距离、碰撞、进度 |
| `inferences.jsonl` | 每次推理：输入图（可选）、原始输出、耗时、是否被采用/丢弃、原因 |
| `events.jsonl` | 保护事件：超时、过期、override、丢弃 |
| `missions.jsonl` | 任务级记录：计划、技能、状态机、站点到达 |
| `meta.json` | 适配器类与配置、scenario、git 状态、python 版本 |
| `summary.json` | 帧数、碰撞、平均/最高速度、`vla_calls`、`held_frames` |

所有 JSONL 按行 flush，异常退出最多丢一个 flush 周期。

### 6.2 指标（`campus_vla/metrics.py`）

- 安全：`collision`、`stopping_clearance_m`、`false_stop_count`
- 进度：`completed`、`progress_m`、`route_station_arrival_count`、`route_station_error_max_m`、`route_final_goal_error_m`
- 横向：`route_lateral_rms_m`、`route_lateral_max_abs_m`
- 任务：`route_mission_succeeded`、`route_dwell_frames`、`route_leg_count`
- 延迟/保护：`held_frames`、`timeouts`、`late`、`stale_action_expiries`

### 6.3 重放

`scripts/replay_decisions.py` 读 `inferences.jsonl` 里保存的输入图，重新跑适配器，**不连 CARLA**。这就是「离线回放」能验证「同样输入是否给同样输出」的原因。

---

## 7. 一次 tick 的时序图

```mermaid
sequenceDiagram
    participant L as AgentLoop
    participant E as CarlaEnv
    participant A as Adapter
    participant R as Recorder

    L->>L: check override / timeout / stale
    L->>E: tick(prev_action)
    E->>E: apply_control + world.tick()
    E-->>L: TickResult(frame, speed, truth, collision)
    L->>R: write(frame, action, decision)
    L->>L: observation = Observation(frame, speed, instruction)
    L->>A: act(observation)  [线程池]
    A-->>L: Action (future)
    L->>L: 完成时采用 / 超时丢弃 / override 丢弃
```

---

## 8. 设计不变量（为什么这样分层）

1. **仿真与决策解耦**：适配器只吃 `Observation`、只吐 `Action`，不 import carla。换模型不动仿真。
2. **控制与推理解耦**：推理慢于控制不会拖慢车；所有「模型没回来」的情况都有确定的安全动作。
3. **真值与输入分离**：真值只用于评估，绝不进 `Observation`，避免「用答案开车」。
4. **记录即证据**：每帧的决策来源（模型/保护/override）都落盘，答辩时能解释每一帧是谁在开。
5. **一条路线一个适配器**：三条路线共享同一套指标，才谈得上对比。

---

## 9. 代码地图

| 文件 | 职责 |
|---|---|
| `campus_vla/sim/world.py` | CARLA 世界、出生、相机、tick、真值距离 |
| `campus_vla/sim/mount.py` | 六路相机唯一挂载入口 |
| `campus_vla/sim/camera_specs.py` | 六路规格 `bus-proposed-v2` |
| `campus_vla/sim/scenario.py` | 交通/障碍/行人、场景元数据 |
| `campus_vla/vla/base.py` | Observation / Action / VLAAdapter |
| `campus_vla/vla/registry.py` | 适配器注册与构建 |
| `campus_vla/vla/rule_yolo.py` | YOLO + 规则适配器 |
| `campus_vla/vla/rules.py` | 三档规则控制器 |
| `campus_vla/perception/yolo.py` | Ultralytics 封装（yolo11n） |
| `campus_vla/perception/measurement.py` | bbox → 距离/横向偏移 |
| `campus_vla/agent/loop.py` | 20 Hz 循环、异步推理、保护、override |
| `campus_vla/mission/*` | 计划 schema、Qwen planner、执行器、runner、任务记录 |
| `campus_vla/vla/unidrivevla.py` | VLA 适配器（六路对位、轨迹转动作） |
| `campus_vla/traj/*` | EgoTrajectory、PurePursuit |
| `campus_vla/recorder.py` | 四类 JSONL 与 meta/summary |
| `campus_vla/metrics.py` | 安全/进度/横向/停站/延迟指标 |

---

## 10. 现状与边界（一句话版）

| 路线 | 跑过什么 | 没跑什么 |
|---|---|---|
| YOLO + 规则 | 8 个 CARLA 场景、47 次跑批、0 碰撞（只控纵向） | 弯道/路口、真实校巴 |
| VLM + 指令 | schema/执行器/适配器单测（10 个测试文件） | 真实 Qwen、真实 CARLA 端到端 |
| VLA | 离线 20/20 帧；官方 Town12 2086 DS 80/60（他人） | 下园实拍（相机渲染阻塞）、`lateral_sign` 实测 |
