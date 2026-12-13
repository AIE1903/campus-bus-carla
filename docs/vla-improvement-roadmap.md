# VLA 轨迹质量改进路线

现状：链路是通的（每步都在出轨迹、过期 0、`vla_calls` 147–173），但 crossing 场景不可用。这份路线按**性价比**排序，每条都写到能直接开工的粒度。

判断依据：`ego_status` 和 `projection_mat` 现在是占位值（全 0 / 单位阵），而这两个都是模型的 conditioning 输入。官方 agent（`unidrivevla_b2d_agent.py:487-552`）给的是真实 `lidar2img` 与 `[speed, acc_x, acc_y, angvel_x, angvel_y, steer]`。补上它们比分得更清楚。

---

## 改进 0 · 固定前向随机性（评测前置条件）✅ 12-12 已做

这条不在原计划里，是补做改进 1/2 的**过程中撞出来的**，但它比那两条都重要——不解决它，前两条的效果测不出来。

### 怎么发现的

给 `ego_status` 和 `projection_mat` 做 A/B 对比时，加了一组「同一输入连跑两次」的对照。结果两次差了 **1.3 m**，比「换投影矩阵」造成的差异（0.87 m）还大。于是补了一组 6 次重复，末点纵向坐标从 **14.06 漂到 18.92**（极差 4.9 m）。

### 排查

先排除最可能的两个嫌疑，都不是：

- `model.training == False`，98 个 dropout 模块**全部**在 eval；
- 模型代码里没有显式的 `randn` / `multinomial` / 采样调用。

再分三组对照（每次前向就是一次完整的六路前向，3.7 s）：

| 条件 | 末点 y（4 次） | 极差 |
|---|---|---|
| 不干预 | 16.01 / 19.03 / 15.98 / 17.76 | **3.05 m** |
| 每次前向之前 `manual_seed(0)` | 17.392 / 17.413 / 17.431 / 17.451 | **0.059 m** |
| `use_deterministic_algorithms(warn_only)` | 17.682 / 18.115 / 17.970 / 17.873 | 0.43 m |

结论清楚：**随机性来自 RNG**（固定种子后从 3 m 掉到 0.06 m），残余来自非确定性算子（PyTorch 的警告点名 CuBLAS）。

**残余噪声没有完全消掉**：在另一组调用序列里，同一输入重复得到 **0.52 m** 的差异，设 `CUBLAS_WORKSPACE_CONFIG=:4096:8` 也没有改变。也就是说固定种子把噪声从 3 m 压到 **0.06–0.52 m 量级**，不是 0。做 A/B 对比时必须把这个量级当成噪声地板：

| 对比 | 轨迹最大差异 | 相对噪声地板（0.52 m） |
|---|---|---|
| `ego_status` 真实值 vs 全 0 | **11.20 m** | 21× — 显著 |
| `projection_mat` 真实值 vs 单位阵 | 0.80 m | 1.5× — **边缘，单帧不足以定论** |
| 同输入重复（噪声地板） | 0.52 m | 1× |

这两个数字在两个独立进程里跑出来都是 0.8029 m 和 11.1954 m，逐位相同，所以对比本身是稳定的；不确定的是「这 0.80 m 是否代表了真实的效果」。要定论得对多帧取平均，那是下一轮实机验证的事。

### 处理

`UniDriveVLAPlanner` 加 `seed` 参数（默认 0），每次前向之前重设；`--vla-seed` / `ACCEPTANCE_VLA_SEED` 暴露到命令行，传 `-1` 可以回到不干预的旧行为。

### 这件事改写了什么

**之前八条验收的成绩，是在「同一帧能给出差 3 m 的轨迹」这个条件下测出来的。** 5 Hz 闭环下，每帧轨迹抖 3 m，Pure Pursuit 跟出来的方向盘量必然跟着抖。所以那批结果里，"模型能力不行"和"评测不可复现"这两件事是混在一起的。

固定种子**不是**修好了模型，只是让评测可复现——我们每次抽同一个样本。真实的不确定性还在，只是被固定住了。要彻底解决得找到那个消费 RNG 的地方并去掉它，那是另一项工作。

---

## 改进 1 · 补 `ego_status`（约 1 小时）

> **✅ 已实现（12-12）。** 实际做法与计划的差异，以及验证到了哪一步，见本节末尾的「落地记录」。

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

### 落地记录（12-12）

**先纠了一个前提。** 计划里写的是「速度/加速度会进 prompt」，动手前回 Windows 仓库把口径挖实了，发现比这更要紧：

`Bench2Drive/projects/mmdet3d_plugin/models/vla/constants.py` 的 `B2D_USER_PROMPT_TEMPLATE` 会把 `ego_status[0:3]` 直接格式化进 prompt 文本：

```
2. Ego speed: {speed:.2f} m/s, acceleration: ({acc_x:.2f}, {acc_y:.2f}) m/s^2
```

也就是说填 0 **不是中性默认值**，而是明确告诉模型「车停着」——而图像里车在动。这构成一个显式的自相矛盾条件，比「少一个输入通道」严重。

官方定义在 `bench2drive_dataset.py:890-895`：

```python
ego_status[0]   = info['ego_vel'][0]               # speed
ego_status[1:3] = info['ego_accel'][:2]            # acceleration
ego_status[3:5] = info['ego_rotation_rate'][:2]    # angular_velocity
ego_status[5]   = info['steer']
```

其中 `bench2drive_converter.py:300-302` 的 `ego_accel = [acc_x, -acc_y]`、`ego_rotation_rate = -angular_velocity` 是把 CARLA 左手系的横轴翻成右手系。

**实际改动**比计划多了一个数据层：

| 文件 | 改了什么 |
|---|---|
| `sim/ego_state.py` | `EgoState` 加 `lateral_accel_mps2` / `yaw_rate_radps` / `steer`（都有默认值，向后兼容）；新增 `lateral_accel()` 与 `yaw_rate_from_angular_velocity()` |
| `sim/world.py` | `CarlaEnv.tick()` 把本 tick 施加的 `action.steer` 传进 `ego_state_from_actor` |
| `vla/unidrivevla.py` | `Planner` 协议加可选 `ego_status`；新增 `ego_status_from_state()`；`act()` 组装并记录 `ego_status_source` |
| `vla/unidrivevla_model.py` | `plan()` 接 `ego_status`；`_coerce_ego_status()` 做 6 维与有限性校验 |

**两个刻意的取舍**，写进代码注释了：

- `ego_status[3:5]` 填 0。训练口径是 IMU 绕**车体 x/y 轴**的角速度（roll/pitch rate），平路上恒为 0；我们只有绕 z 的偏航角速度。把它填进 roll/pitch 维会让一个训练时几乎恒零的通道突然出现大值，比填 0 更糟。真正的修法是加车体三轴角速度，那是另一项工作。
- 拿不到 `extra["ego_state"]` 时仍按全 0 传，但会记 `ego_status_source="zeros"` 并累加 `ego_status_missing`。沿用上一条轨迹、压根没调模型的那几步记 `"skipped"`——不然会被误读成「模型看到的是 0 速度」。

**验证到了哪一步**：

- 13 条单测（符号、组装顺序、降级路径、非有限数拒绝、`skipped` 分支）；
- 不接 CARLA 的离线冒烟：随机六路图像 + 真实 `ego_status` 走一次 `plan()`，确认 fp32/6 维不会触发 dtype 或形状错。

**只能实机确认的**：轨迹质量有没有变好。这是下一轮 `--only cross_v3_d20 --scheme vla` 的事，本轮不预判结果。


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

### 落地记录（12-12）

新建 `campus_vla/vla/camera_projection.py`，把公式写在一个地方，`unidrivevla_model.py` 只负责取张量。

**三套坐标系，两次换轴**，每一步都有单测钉住：

1. **ego 系**：CARLA 约定，x 前 / y 右 / z 上。`CameraSpec` 的平移就在这个系里。
2. **CARLA 相机系**：同样 x 前 / y 右 / z 上，光轴是 +x。换算用

   `R = Rz(yaw) @ Ry(−pitch) @ Rx(roll)`

   **`pitch` 取负号是全篇最容易错的一步。** CARLA 的 pitch 正值是抬头（`FRotator` 惯例），`-19` 是低头 19°；用 `Ry(−pitch)` 才能让 `R @ [1,0,0] = (cos p, 0, sin p)`，和 `get_forward_vector()` 一致。写错这一号，六路会整体向上/向下翻，而画面本身看起来仍然"有内容"。
3. **图像系**：x 右 / y 下 / z 前。换轴矩阵 `A` 固定：右 = CARLA y，下 = −CARLA z，前 = CARLA x。

于是 `projection_mat = K₄ @ [A·Rᵀ | −A·Rᵀ·t]`。

**一个反直觉但正确的结论**：这个外参的旋转块 `det = −1`，不是 +1。CARLA 相机系与图像系手性相反，两者之间的变换必然含一次反射。把它"修正"成 +1 会让画面左右镜像。所以测试里显式钉住 −1，横向正确性另有端到端断言兜底。

**分辨率口径**：`CameraSpec` 记的是传感器分辨率 640×360，模型吃的是 960×544。水平方向等比缩放（110° FOV 不变），焦距按模型分辨率重算、主点居中；垂直方向两者比例差 0.7%，按等焦距处理。`output_width/height` 因此是 `projection_matrix()` 的必要参数，不能偷懒用 spec 上的值。

**`EXPECTED_FACING` 那条风险是怎么落到实处的**：`test_camera_axes_match_expected_facing` 逐路检查光轴的前后符号。实测这套 rig 的光轴是纯前/纯后（侧向相机没有 yaw 偏角，靠 110° FOV 覆盖侧面），四路"侧"相机里 `front_left`/`front_right` 朝后、`back_left`/`back_right` 朝前——与 `EXPECTED_FACING` 一致。**按直觉接会整体错位，而六张图看起来都"有画面"，实机上极难发现。**

**单点验证的实际数值**（front 相机、960×544）：

| 点（ego 系） | 投影像素 |
|---|---|
| 前方 10 m、高 1.5 m | (480.0, 313.9) |
| 前方 30 m、高 1.5 m | (480.0, 191.9) |
| 前方 5 m、地面 z=0 | (480.0, 1248.1)（出画，正常） |
| 前方 20 m、右偏 3 m | u > 480（落在右半幅） |

**落地时抓到的两个真 bug**（都已修，都补了回归测试）：

- 降级分支（没给 `camera_specs`）写成 `np.eye(4).repeat(6, axis=0)[None]`，产出 `(1, 24, 4)` 而不是 `(1, 6, 4, 4)`——模型侧 matmul 会直接报维度错。改成 `np.broadcast_to`。
- `_projection_mat()` 每帧都从 numpy 重建 tensor，等于每帧一次 H2D 拷贝。改为连张量一起缓存。

**验证到了哪一步**：

- 21 条几何单测（旋转约定、内参、端到端投影、六路对位、缺相机报错）；
- 12 条 planner 契约测试（形状、降级分支、缓存、单点端到端）；
- 不接 CARLA 的离线冒烟：真实权重（2960.7 M 参数、`missing=0 unexpected=0`、冷启 37 s、warm 3.7 s）+ 640×360 随机六路图走一次 `plan()`，确认 `(1,6,4,4)` 与 6 维 fp32 `ego_status` 送得进去、输出仍是 `(6,2)`、`load_report["projection"] == "specs"`；
- **条件输入确实被模型读了**：同一帧把 `projection_mat` 换成单位阵，轨迹移动 0.80 m。但相对噪声地板（0.52 m）只有 1.5×，单帧判不出显著；`ego_status` 换全 0 则移动 11.20 m（21×），是明确的。

顺带验到一个很有说服力的现象：`ego_status` 全 0 时，模型输出的轨迹前三点几乎不动（`(0.002,0.007) → (0.013,0.328)`，3 s 只走出 6.5 m），而给真实 6 m/s 时同样三点是 `(0.118,3.274) → (1.043,9.599)`。**模型真的相信了「车停着」，并据此规划起步轨迹。** 这正是原来那批验收里轨迹"不给力"的机制之一。

**只能实机确认的**：接对投影是否真的改善了轨迹。有一个已知的前提差异消不掉——这套自定义 rig（六机位、FOV 110°、位置与朝向都是提案值）与 Bench2Drive 训练分布本来就不同，投影接对只保证「告诉模型的相机位置是对的」，不保证「模型见过这种视角」。如果改完进度和碰撞都不动，说明瓶颈在视觉先验，见改进 4。

---

## 改进 3 · 导航命令跟路线走（**核实后发现前提不成立，已作废**）

> **❌ 12-12 深夜核实：这条的前提是错的，不要做。** 原来的判断是「下园固定路线是有弯的」，写这份路线时是**推测，没核实**。查过之后：

- `sim/world.py:578` 的 `progress_m` 注释写得很直白：*「沿起始朝向走过的距离（米）。**弯道上不适用，本项目是直道。**」*
- 八条验收用的两个场景文件（`scenarios/occluded_pedestrian_recovery.yaml`、`lead_vehicle_stop_resume.yaml`）**没有航点序列**。它们只给 `route_length_m: 80/85` 一个标量长度，目标物体用 `offset_m` / `lateral_m` 摆在车正前方或侧方。ego 就是沿 spawn 朝向直行。
- 仓库里没有 `GlobalRoutePlanner`，也没有被闭环用起来的路线库（`traj/routes.py` 存在，但 `AgentLoop` 不持有它，也不在 `extra` 里传）。

**所以在当前这八条用例里，`gt_ego_fut_cmd` 写死「直行」是正确行为，不是缺陷。** 按原计划去接路线航向，等于是为一个不存在的问题改代码——而且会引入新的风险（命令抖动）。

这条留在这里作为记录，正确的做法是：**哪天场景里真的出现弯道了，再回来做这一条**。那时需要先有：场景里的航点序列、`AgentLoop` 把路线塞进 `extra`、以及上面那段航向差判定。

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
