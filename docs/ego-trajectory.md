# 自车轨迹：`EgoTrajectory`、路线生成与纯追踪跟随

> **状态：已接入任务运行器与 Recorder，并做过 Town10 真实路线试跑，但路线任务尚未通过验收；本次延迟制动修复目前只有合成回归证据，仍待同场景复测。**
> 第一版由 C 主责（11-27 会议、11-29 决定），不等待 BEV；Agent／VLA 后续复用同一接口。

## 1. 在链路里的位置

```text
D 的全局路线 / OpenDRIVE Road-Lane-s 采样（数据）
        │
        ▼
RouteTrajectoryGenerator          几何规则，确定性
        │
        ▼
EgoTrajectory                     一帧期望轨迹（source=route_trajectory）
        │
        ▼
PurePursuitFollower               轨迹 + 当前位姿 → Action
        │
        ▼
CarlaEnv.tick(Action)             既有执行层，本 PR 不改
```

**三件不同的事不要混**：路线数据、由几何规则生成的期望轨迹、以后可能有的学习模型预测。
后者的记录必须用**自己的 `source`**，否则日志会被误读成「模型预测」，也会让模型对比失真。

障碍物短时预测另由 `campus_vla/temporal/prediction.py` 实现：它消费多帧 Track 的**自车相对**距离／横向偏移，输出 `constant_velocity_ego_relative_v1`，不参与自车 `EgoTrajectory` 生成，也不宣称世界坐标速度或学习预测；首版只读。

## 2. 接口

| 类型／类 | 关键字段与方法 |
|---|---|
| `TrajectoryPoint` | `s_m`、`x`、`y`、`yaw_deg`、`v_mps`；构造期校验有限数、`s_m ≥ 0`、`v ≥ 0` |
| `EgoTrajectory` | `points`（≥2，`s_m` 严格递增、间距有上限）、`frame`、`source`、`config_version`；`at(s)`、`project(x, y)`、`length_m`、`duration_s()`、`to_dict()`／`from_dict()` |
| `RouteTrajectoryGenerator` | `generate(route, ego)`、`generate_from_s(route, ego, start_s=...)`、`describe()` |
| `PurePursuitFollower` | `compute(trajectory, ego, current_speed_mps=None)` → `Action`；`effective_lookahead(v)`、`describe()` |

`route` 接受 `(x, y)` 序列、带 `x`/`y` 的对象或 `{"x":…, "y":…}`；`ego` 接受
`EgoState`、`(x, y, yaw)` 或带 `x`/`y`/`yaw` 的对象。两者都不要求 CARLA 类型，
纯 Python 单测可直接喂假对象。

## 3. 约定

- 平面坐标单位米，`carla_world`；航向用**角度**（CARLA 约定：`yaw=0` 指向 +x，`yaw=90` 指向 +y）。
- `Action.steer` 归一化到 `[-1, 1]`，**正 = 右**（与 `vla/base.py` 一致）。
- 横向偏移**正 = 在行进方向右侧**，由右向量 `(-sinθ, cosθ)` 点乘得到。
- 轨迹的 `s_m` **从自车在路线上的投影点开始**，不含已走过的部分；这样
  「距终点还有多远」＝ `length_m - s`，到站判定不用再做减法。
- 投影到末端不等于物理到站：末端投影会截断，控制器还检查车辆到目标点的实际距离与速度；
  已停稳但实际距离超出半径时仍明确失败，不把冲过终点静默记为成功。

## 4. 速度剖面

1. **曲率限速**：`v = min(cruise, sqrt(a_lat_max / |k|))`，`|k|` 由三点外接圆得到；
2. **曲率窗口**：取 ±2 点窗口内的最大曲率。重采样的最后一段常被截短（只剩零点几米），
   三点几乎共线会把弯道末尾误判成直道、冒出巡航速度——只取 ±1 点仍不够，因为截断段
   会同时污染最后两个索引的三点组合；
3. **反向可达性裁剪**：从后往前保证 `v[i]² ≤ v[i+1]² + 2·a_dec·ds`，让车**进弯前**就减速，
   而不是在弯里才刹；
4. `curvature_speed_cap=False` 时退化为恒定巡航速度，便于消融与对照；
5. **末段延迟余量**：任务运行器将 `max_observation_age_s` 作为 `route_control_latency_s`，按
   `sqrt(2·a_dec·max(0, remaining - arrival_radius - speed·latency))` 限制允许速度；
   覆盖旧动作继续执行期间的行驶距离，低速且仍在半径外时仍可重新起步。

这些是几何规则，不是学习结果，也不声称最优。

## 5. 验证与边界

已有：`tests/test_ego_trajectory.py`，23 个合成用例覆盖折线弧长与投影、重采样、
航向跨 ±180° 插值、构造期校验、序列化往返与 schema 守卫、生成器的裁剪／间距／
限速／确定性／退化路线拒绝、跟随器的直线零转向、右侧偏置左打、右转右打、
半径越小转得越多、零速停车、超速刹车、前视距离随速度有界增长、元数据可追溯。

**尚未验证（不要写成已完成）**：

- 真实 CARLA 已留下 Town10 伪路线试跑记录，但出现过 stale 超时和末端 `route_skill_error`；路线完成、停准、转向参数与悬挂仍未验收；
- `steer` → 真实前轮转角的映射是**保守换算**（`max_steer_rad=0.6`），不是标定值；
- 任务运行器已把轨迹／跟随器版本和逐帧横向误差写入 `meta.json`／`frames.jsonl`；独立 `trajectory.jsonl` 和真实 CARLA 横向误差汇总仍未完成；
- 12 m 校巴的轴距 5.273 m 已写进默认值，但未在车上验证。

## 6. 下一步

- 路线／车站技能和版本化 registry 已接入，进度使用**沿路线弧长投影**，车辆累计里程另列；
- 轨迹与跟随器的配置版本已写进 `meta.json`／`frames.jsonl`，默认跟随器配置版本为 `pure-pursuit-v2`；
- 下一步在同一 Town10 路线复测延迟制动修复，要求末站实际误差不超过 `0.5 m`、停稳、无碰撞，并保留全部失败记录；通过后再做校园路线。当前不得把平面 FakeEnv 结果当成真实车辆参数标定。
