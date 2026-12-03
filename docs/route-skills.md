# 路线与车站技能：`follow_route` / `stop_at_station`

> **状态：离线实现＋16 个合成用例通过；未在 CARLA 中跑过，也未接任务层 schema／状态机。**
> 依赖 `EgoTrajectory`（PR #17）；任务层的 `follow_route(...)`／`stop_at_station(...)`
> 指令与状态机在 PR #16，本模块只提供可被它包一层的纯逻辑。

## 1. 与 #14 站点提案的关系

`docs/station_schema.md`（#14）给的是**站点摆放数据**（Unity 场景局部坐标、`verified: false`、
Y 朝上）与一份 Agent 契约**草案**。它自己写明两条限制：

1. 这些是游戏内摆放点，**不是已验证的校巴路线**；
2. 到 CARLA 世界系的转换必须和仿真负责人约定。

本模块因此把站点的**权威定位定为「路线 ID + 沿路线弧长 `s_m`」**：这是唯一不随坐标系
变更而失效的量。世界坐标 `(x, y)` 只作为可选输入，加载时投影成 `s_m`；吸附距离超过
`max_snap_m`（默认 25 m）直接报错，**不静默吸附**——坐标系没换对时必须炸出来。

## 2. 数据结构

```jsonc
// 路线库
{
  "library_version": "routes-v1",
  "routes": [
    {
      "route_id": "undergarden_lower_loop",
      "version": "2026-12-03",
      "coordinate_frame": "carla_world",
      "source": "undergarden_real.xodr（D 的全局路线导出）",
      "notes": "",
      "points": [[x1, y1], [x2, y2]]
    }
  ]
}

// 站点库（routes 由 RouteLibrary 提供，交叉校验）
{
  "require_verified": false,
  "stations": [
    {
      "station_id": "gate_south",
      "route_id": "undergarden_lower_loop",
      "s_m": 412.5,            // 权威定位；与 x/y 二选一
      "stop_radius_m": 5.0,
      "dwell_s": 10.0,
      "label": "南门",
      "verified": false,
      "coordinate_frame": "carla_world"
    }
  ]
}
```

`stop_radius_m`／`dwell_s` 的默认值取自 #14 提案（5.0 m / 10 s），保持口径一致。

## 3. 技能语义

| 函数 | 产物 | 边界 |
|---|---|---|
| `follow_route(route, ego)` | `RoutePlan(command="follow_route")`，轨迹从自车投影点到路线终点 | 与生成器一致：曲率限速、确定性 |
| `stop_at_station(route, station, ego)` | `RoutePlan(command="stop_at_station")`，轨迹截断到站点 | 站点在车后、或剩余距离不足一个采样间距时报错，不生成假轨迹 |
| `route_progress(route, x, y, station_s_m=...)` | `RouteProgress`（弧长、横向偏移、剩余、比例） | 纯投影，不做单调性判断 |
| `should_stop(station, progress, speed)` | `StopDecision`（`en_route` / `approach_too_fast` / `at_station`） | 半径内但还在动不算「到了」，由调用方决定是否升级保护介入 |

**到站停车曲线**：末段速度按 `v = sqrt(2·a·(s_end − s))` 收紧，末点显式置 0。
默认 `a` 取生成器的 `max_decel_mps2`（2.0 m/s²）。这是「停得下来」的几何保证，
不是实测停车精度；`stop_radius_m` 也只是判定半径。

**进度口径（C4）**：进度 = **沿路线弧长投影**，不是直道前向投影。仿真侧的
`MissionProgress` 是车辆累计里程（只增不减），两者语义不同：弧长投影会随横向偏差
与倒车变化，累计里程不会。需要同时记录时，两者都记，**不要互相替代**。

## 4. 验证边界

已有：`tests/test_route_stations.py`，16 个用例覆盖路线构造校验（含重复点折叠、
NaN、空 id／版本）、长度与投影、`sample_between` 两端精确、序列化往返、库查表与
版本清单、未知 id 报错、站点「`s_m` 与 `x/y` 二选一」校验、跨路线拒绝、超长弧长拒绝、
远离路线的坐标拒绝、`require_verified` 策略、按弧长排序、弧长进度与相对目标剩余、
`follow_route` 起点与身份、`stop_at_station` 截断／末点零速／减速度上界／弯前减速、
站点在车后或过近时报错、到站判定三态。

**尚未验证（不要写成已完成）**：

- 未跑 CARLA：到站停准、超调、实际减速度都未测；
- 未接任务层：`follow_route`／`stop_at_station` 还不是 Agent 的 JSON 指令与状态机
  （那是 PR #16 的 schema；本模块先提供它要包的那层逻辑）；
- 未接 `Recorder`／`metrics`：没有 `stations.jsonl`，也没有停准误差指标；
- 12 个真实站点仍 `verified: false`，校园四站必须先核对再翻成 `true`（库可开
  `require_verified=True` 强制这一点）。

## 5. 下一步

1. 任务层把两个技能包成 JSON 指令（`{"skill": "stop_at_station", "station_id": ...}`），
   状态机负责到站后 dwell、再起步；
2. 官方图先跑 2–3 个**伪站点**（同一条路线上按弧长布点），拿到停准误差与到站时间；
3. 记录：`meta.json` 写 `route_id/version` 与两条库的 `describe()`，`frames.jsonl`
   写 `progress_m`（弧长）与 `station_remaining_m`。
