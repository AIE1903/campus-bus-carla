# UniDriveVLA 适配器：轨迹输出的模型怎么接进 `VLAAdapter`

> **状态：离线实现 + 39 个纯 Python 用例通过；未在 CARLA 里跑过，也没跑过真实模型。**
> 模型推理本身不在本仓库（在有 GPU 的学校算力平台），本模块只负责「把模型输出接成契约」。
> 模型侧的环境与闭环记录见 `vla-step1.md` / `vla-handoff.md`（由另一个 PR 提交）。

代码：`campus_vla/vla/unidrivevla.py`，用例：`tests/test_unidrivevla_adapter.py`。

## 1. 在链路里的位置

```text
六路相机（sim.mount.attach_six_cameras）
        │  Observation.extra["multi_camera"]
        ▼
collect_cameras        位置名对位：官方 front_left ← 本仓库 left_front
        │
        ▼
select_history         按 0.5 s 间隔挑历史帧（旧 → 新）
        │
        ▼
planner.plan(...)      ★ 模型在 GPU 平台，这里是注入点，不在本仓库
        │  (N, 2) 自车系：y 前向 / x 侧向
        ▼
ego_points_to_trajectory   插自车点、算 s_m / yaw / v
        │  EgoTrajectory(source="unidrivevla")
        ▼
PurePursuitFollower.compute(EgoTrajectory, ego)   ← PR #17 已有的东西
        │
        ▼
Action(throttle, brake, steer, intent)
```

**刻意没有自己写一套控制律。** 轨迹 → 动作交给 `PurePursuitFollower`，它已经
被 #17 的用例覆盖过；适配器只做「口径转换」，坏了能一眼看出是转换错还是跟随错。

## 2. 契约与模型之间差的三件事

| # | 差异 | 契约侧 | 模型侧 | 适配器怎么做 |
|---|---|---|---|---|
| 1 | **输入** | `Observation.frame` 单帧单相机 | 六路 + 历史帧 | 从 `extra` 取六路、自己维护历史环形缓冲 |
| 2 | **输出** | `Action`（3 个执行量） | `(N, 2)` 未来轨迹 | 轨迹 → `EgoTrajectory` → `PurePursuitFollower` |
| 3 | **来源** | `EgoTrajectory.source` 默认 `route_trajectory` | 学习模型预测 | 固定写 `unidrivevla`，**不许沿用默认值** |

第 3 条不是格式洁癖：`ego-trajectory.md` 明确写了「学习模型预测必须用自己的 source，
否则记录里分不清哪来的轨迹，重放时也无法判断是否同配置」。写错会让模型成绩与几何
规则的轨迹混在一张表里。

## 3. 六路相机：按**朝向**对位，不按名字

两套命名长得像但语义不同：官方 `FRONT_LEFT` 是**装在车头、朝后看**的那台，
本仓库 `left_front` 也是车头朝后 —— 名字顺序不同，但位置对得上。**按名字对会接反。**

| 官方位置名 | 朝向 | 本仓库 `camera_id` | 朝向 |
|---|---|---|---|
| `front` | forward | `front` | forward |
| `front_left` | backward | `left_front` | backward |
| `front_right` | backward | `right_front` | backward |
| `back` | backward | `rear` | backward |
| `back_left` | forward | `left_rear` | forward |
| `back_right` | forward | `right_rear` | forward |

映射表是 `UNIDRIVEVLA_CAMERA_MAP`，期望朝向是 `EXPECTED_FACING`。
`test_camera_map_follows_facing_not_name` 会拿 `bev.contracts.CAMERA_LAYOUT` 的第三个
字段逐条核对 —— **有人改了 rig 布局却忘了改映射表时会直接炸**，而不是静默少一路视野。

收到未登记的相机 id、或者六路不齐，都抛 `ValueError` 并列出缺哪几路。少一路图让模型
去猜，比报错危险得多。

## 4. 坐标与符号

模型输出是**自车系**：`y` 向前、`x` 侧向，累计点（不是增量），2 Hz 下 6 个点覆盖 3.0 s。
官方 `5hz` 头则是 0.2 s 间隔、覆盖 1.2 s —— 取哪一路取决于下游选哪个头。

转 `EgoTrajectory` 时：

- **插入自车点作为 `s_m=0` 的起点**。这样 `length_m` 就是「还要走多远」，
  和 `EgoTrajectory` 的既有口径一致，到站判定不用做减法。
- 世界坐标：`world = ego + forward * y + right * x`，
  `forward=(cosθ, sinθ)`，`right=(-sinθ, cosθ)`。与 `ego-trajectory.md` 的右向量一致
  （CARLA 是左手系，yaw 顺时针为正）。
- 速度：`v = Δs / (interval_s × 跳过的步数)`。重复点会被丢弃，但下标差记着跨了几步，
  所以「车停着时输出 6 个相同点」不会算出 `Δs=0` 之外的东西。
- 起点航向用**自车当前航向**，不用「到第一个预测点的方向」—— 后者会在直道上也每帧
  重写 s=0 处的 yaw，纯追踪会跟着抖。

### `lateral_sign`：唯一一个从代码里看不出对错的量

`x` 正方向对应「右侧」还是「左侧」，**没有实测确认**，默认 `+1.0`（右）。
校准时拿一条明确右弯的路线，比对 CARLA 真值里 yaw 的变化方向；错了就
`UniDriveVLAAdapter(lateral_sign=-1.0)`，一行的事。
它也会写进 `Action.meta["lateral_sign"]`，事后能看出这条记录用的是哪个符号。

## 5. 五项目径：全部已核对（2026-12-07）

原先这里是一张"带 ⚠️ 的猜测清单"。现在五项都有据，来源分三类：**实测**、**读官方源码**、
**明确偏离**。

| # | 项 | 结论 | 依据 |
|---|---|---|---|
| 1 | 历史帧数 | **1** —— 每路只取当前 tick 一帧 | 官方 `unidrivevla_b2d_agent.py` 逐相机 `inputs['img'].append(tick_data['imgs'][cam])`，**没有时间维** |
| 2 | 六路键名与顺序 | 官方是 `CAM_FRONT, CAM_FRONT_LEFT, CAM_FRONT_RIGHT, CAM_BACK, CAM_BACK_LEFT, CAM_BACK_RIGHT` | 官方 agent 的 `CAMERA` 常量。**适配器用的是位置名**（`front`/`front_left`/…），绑 planner 时要映射到这套键 |
| 3 | 取哪个输出头 | **`final_planning`** | 实测 `out[0]['img_bbox'].keys() == ['final_planning']`，形状 `(6,2)` |
| 4 | `lateral_sign` | **`+1.0`（x 正 = 右）** —— 不再是猜测 | 官方 `pid_controller.py:215`：`angle = π/2 − atan2(前向, 侧向)`；侧向为正 → `angle` 为正 → `steer` 为正（= 右） |
| 5 | 分辨率与 fov | **⚠️ 我们与官方不同** | 官方 **1600×900**，fov 为 front **110°**、其余 **70°**；本仓库 `camera_specs` 默认 **640×360、fov 全 110°** |

### 关于第 5 条的措辞纪律

分辨率和 fov 都与官方不同 ⇒ **不能说"输入条件与官方一致"**。两条路：

- 录制时把六路分辨率与 fov 对齐到官方值（更干净，GPU 压力更大）；
- 或者保持现状，但报告里必须写明偏离，并且**不与任何官方数字比较**。

`lateral_sign` 校准掉之后，适配器里就只剩"分辨率与归一化"这一项是环境相关的外部条件，
其余四项目径都已经钉死在代码或注释里。

## 6. 一个还没定的接口问题：六路图像放哪

`Observation` 目前只有单帧。两条路：

- **A. 扩 `Observation` 加六路字段**（如 `cameras: Mapping[str, ndarray] | None = None`）。
  干净，字段语义写进契约；代价是要动 `campus_vla/vla/base.py` 与 `agent/loop.py`，
  而 `loop.py` 正在 PR #16 里大改，容易冲突。
- **B. 让适配器从 `extra` 自取**（当前实现，`extra["multi_camera"]` / `extra["cameras"]`）。
  不动契约，今天就能用；代价是把「六路图像」塞进了一个原本标注「不许依赖真值」的口袋里。

现在按 B 实现，但 `collect_cameras()` 会**先看 `obs.cameras`**，所以 A 落地时适配器
不用改。等组里定了再动契约 —— 这也是本 PR 不去碰 `agent/loop.py` 的原因。

## 7. 怎么用

```python
from campus_vla.vla import build

adapter = build("unidrivevla", planner=my_planner)   # my_planner 实现 Planner 协议
adapter.reset("沿车道行驶，在 3 号站停车")
action = adapter.act(obs)      # obs.extra 里要有六路 + 位姿
```

`my_planner.plan(cameras, *, instruction) -> np.ndarray`：`cameras` 是历史帧（旧→新），
每帧是「位置名 → uint8 RGB」；返回 `(N, 2)` 自车系累计轨迹。

没有注入 planner 时，`act()` 抛 `RuntimeError` 并指向 GPU 环境 —— **本仓库里不存
未验证的 CUDA 代码**，模型侧什么时候验证过，什么时候再补实现。这也是契约里
「不要在 `__init__` 里加载模型」的同一条理由。

模型不可用时的兜底：轨迹含 NaN、单步超过 `max_step_m`、或全部点与自车重合时，
返回 `Action(brake=1.0, intent="STOP")` 并把原因写进 `meta["reason"]`。
**不在 `act()` 里抛异常**（契约要求必须返回 `Action`）；接线错误（没有六路图、
没有 planner）才抛。

## 8. 这部分不覆盖什么

- **模型推理**：本仓库没有 UniDriveVLA 的权重与 CUDA 算子，planner 是注入的。
- **CARLA 实测**：没有任何一帧来自真实仿真，全部是构造的轨迹。
- **闭环**：跨机（CARLA 在 Windows、模型在 Linux）的闭环还没设计，优先考虑离线回放。
- **分数**：`vla-handoff.md` 里 Town12 官方路线 DS 80.0/60.0 是**模型侧**的结果，
  和这个适配器无关，不能拿来当「适配器验证通过」。
