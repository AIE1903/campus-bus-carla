# VLA 轨迹质量改进路线

现状：链路是通的（每步都在出轨迹、过期 0、`vla_calls` 147–173），但 crossing 场景不可用。这份路线按**性价比**排序，每条都写到能直接开工的粒度。

判断依据：`ego_status` 和 `projection_mat` 现在是占位值（全 0 / 单位阵），而这两个都是模型的 conditioning 输入。官方 agent（`unidrivevla_b2d_agent.py:487-552`）给的是真实 `lidar2img` 与 `[speed, acc_x, acc_y, angvel_x, angvel_y, steer]`。补上它们比分得更清楚。

---

## 改进 1 · 补 `ego_status`（约 1 小时）

**为什么先做**：改动最小，且速度/加速度是模型 prompt 里会念出来的量（`qwenvl3_vla_planning_head.py` 的 status token 走 `status_mlp`）。

### 改哪里

`campus_vla/vla/unidrivevla.py` 的 `Planner` 协议：

```python
def plan(
    self,
    cameras: Sequence[Mapping[str, np.ndarray]],
    *,
    instruction: str,
    ego_status: Optional[Sequence[float]] = None,   # 新增
) -> np.ndarray: ...
```

`UniDriveVLAAdapter.act()` 里组装（`obs.speed_mps` 有，`obs.extra["ego_state"].accel_mps2` 有）：

```python
accel = 0.0
es = obs.extra.get("ego_state")
if es is not None:
    accel = float(getattr(es, "accel_mps2", 0.0) or 0.0)
# 官方顺序：[speed, acc_x, acc_y, angvel_x, angvel_y, steer]
# 我们只有纵向速度与纵向加速度，其余填 0
status = [float(obs.speed_mps), accel, 0.0, 0.0, 0.0, self._last_steer]
raw = planner.plan(history, instruction=self._instruction, ego_status=status)
self._last_steer = float(action.steer)   # 供下一帧用
```

`unidrivevla_model.py` 的 `plan()` 里替换掉写死的 `torch.zeros(1, 6)`：

```python
if ego_status is None:
    ego_status = [0.0] * 6
self._ego = torch.tensor([list(ego_status)], dtype=torch.float32, device=self._device)
```

**注意**：`ego_status` 必须留 fp32，转 bf16 会让运动头报 dtype 不匹配（这个坑已经踩过）。

### 怎么验

跑 `--only cross_v3_d20 --scheme vla`，对比三件事：`progress_m`、`collisions`、`stopped_for_interaction`。基线是 `progress 41.8 m / 0 碰撞 / stopped=false`。

**预期**：不确定。这是最便宜的一枪，值得先打。

---

## 改进 2 · 接真实投影矩阵（约 2 小时）

**为什么**：模型的感知分支要用 `projection_mat` 把图像特征投到 BEV。现在是单位阵，等于告诉模型「每路相机都在原点直看前方」——六路重叠的信息全错了。

### 好消息：不需要额外标定

`CameraSpec` 已经有完整外参（`x_m/y_m/z_m`、`roll/pitch/yaw`）和 `fov_deg`。`bev/contracts.py:61` 的 `pinhole()` 只给了 `PinholeCamera(width, height, fov_deg, height_m, pitch_deg)`——**没有 yaw**，因为它是给地面平面测距用的。所以投影矩阵要自己算，但参数都在。

### 改哪里

在 `unidrivevla_model.py` 新增：

```python
def _intrinsic(spec) -> np.ndarray:
    """fov 是水平 FOV；正方形像素假设。"""
    fx = 0.5 * spec.width / math.tan(math.radians(spec.fov_deg) / 2.0)
    fy = fx
    return np.array([[fx, 0, spec.width / 2.0],
                     [0, fy, spec.height / 2.0],
                     [0, 0, 1.0]])

def _extrinsic(spec) -> np.ndarray:
    """相机外参：(x,y,z) + (roll,pitch,yaw) → 自车系下的 R|t。"""
    # 用 sim/camera_specs 现成的旋转约定，不要自己另发明一套；
    # CARLA 是 x 前 / y 右 / z 上，模型侧是 y 前 / x 左，这里必须做一次轴变换。
    ...
```

然后 `lidar2img = K @ [R|t]` 拼成 `(4,4)` 或 pad 成 4×4 喂进 `projection_mat`（形状要对上 `(1, 6, 4, 4)`，现在写的是 `torch.eye(4).repeat(1, c, 1, 1)`）。

### 最大风险

**环视相机朝向对位错了会静默变差**。`unidrivevla.py` 里已经有一张 `EXPECTED_FACING` 表（`front_left` 朝后、`back_left` 朝前），说明这套 rig 的命名和直觉相反。算外参时**必须用同一张表**，否则六路会整体错位。

### 怎么验

先用一个已知点做单点检查：取自车前 10 m、正前方 1.5 m 高处一点，投到六路图上，看它是否落在 `front` 画面中央偏上、且不在其他五路里。这个检查用 numpy 就能做，不需要跑 CARLA。

---

## 改进 3 · 导航命令跟路线走（约 1.5 小时）

**为什么**：`gt_ego_fut_cmd` 现在恒为 `GO_STRAIGHT`（index 2）。但下园路线是有弯的，模型拿不到转向意图就会一直按直行生成轨迹。

### 改哪里

`UniDriveVLAAdapter` 里已经从 `obs.extra` 拿得到 `route_progress_m` 和 `ego_state`（yaw）。用路线库（`GlobalRoutePlanner`）取前方 20–30 m 处的航向，与当前 yaw 做差：

```python
delta = wrap_to_pi(future_yaw - current_yaw)
if abs(delta) < radians(15):
    cmd = GO_STRAIGHT          # index 2
elif delta > 0:
    cmd = TURN_LEFT            # index 0
else:
    cmd = TURN_RIGHT           # index 1
```

再按改进 1 的方式塞进 `plan()`。

**注意**：`TURN_LEFT`/`TURN_RIGHT` 在 `idx2cmd` 里的语义（左=0、右=1）与模型侧一致，别按直觉写。

### 怎么验

在弯道路段看输出的轨迹点：直行时应近似直线（`|x| < 0.5 m`），左转时应向一侧连续偏。这是**不需要跑闭环**就能看的——单独调 `plan()` 打印轨迹即可。

---

## 改进 4 · 自有数据微调（成本高，但治本）

**为什么**：前三项都是「让模型看到正确的输入」。但如果模型的视觉先验真的和我们的图像分布差太远（FOV 110° vs 70°、640×360 升采样、校巴渲染风格），补输入也只能缓解。

### 口径

1. **采数据**：用现有六路录制（`scripts/record_vla_log.py`）跑 20–30 趟，覆盖直道、弯道、行人横穿、前车跟驰。每趟要有人工或规则驾驶的轨迹作为监督。
2. **对齐格式**：转成 Bench2Drive 的 `info` pkl + 图像目录结构，复用它的 dataset 类最省事。
3. **冻结策略**：先只训 planning head（VLM 主干冻结），学习率 1e-4，10–20 epoch。全量微调 2960.7 M 在 16 GB 卡上不现实。
4. **验证**：留 5 趟做 held-out，看轨迹 L2 误差和 FDE，**不要只看闭环通过率**（闭环噪声太大，几十趟才看得出差异）。

### 现实约束

- 单卡 16 GB、2960.7 M 参数，全量微调不可能，只能冻结主干训头
- 录 20–30 趟 × 每趟 3–5 分钟 ≈ 1.5 小时，加上标注与格式转换，一天起步
- 这是**毕设级别**的工作量，不适合塞进 DL4 前的时间窗

---

## 建议顺序与判据

| 顺序 | 项 | 耗时 | 先做什么 | 如果无效 |
|---|---|---|---|---|
| 1 | ego_status | 1 h | 立刻能做，改 3 个文件 | 无效也不亏，它本来就该填 |
| 2 | 投影矩阵 | 2 h | 单点投影检查先过，再跑闭环 | 检查外参轴变换，八成错在这 |
| 3 | 导航命令 | 1.5 h | 打印轨迹看偏转方向 | 检查 `idx2cmd` 语义 |
| 4 | 微调 | 1 天+ | DL4 之后再说 | —— |

**一个止损判据**：改完前两项后，`cross_v3_d20` 的 `progress_m` 应该显著超过 41.8 m。如果两项都改完还是 40 出头、碰撞数不降，说明问题不在输入而在视觉先验——那就直接跳到改进 4 或换权重，别再在输入上耗。

**另一件事**：crossing 五条里有两条是**客户端崩溃**（`0xC0000409`），跟模型质量无关，是独立的 bug。它会让「有效样本」变少，如果要做统计对比，得先把崩溃修掉或至少记录它发生的频率。
