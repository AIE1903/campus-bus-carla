# VLA 更换契约

这份文档回答一个问题：**换 VLA 时，什么会变、什么不许变。**

运行期推理记录、超时保护和离线决策重放的加法提案见
[`decision-foundation.md`](decision-foundation.md)；该 Draft 不改变本页的适配器契约。
VLM 任务层（[`mission-agent.md`](mission-agent.md)）把现有障碍适配器包进 `MissionAdapter`，
对外仍是本页的 `VLAAdapter`，因此换模型仍只改适配器，不需要在控制循环里加任务分支。

结论先说：能不能换模型，不取决于模型，取决于你有没有先把边界定死。
本仓库用 `campus_vla/vla/base.py` 里的三个类型把边界固定住。

## 不变的三样东西

### 1. `Observation` —— 模型看到什么

```python
Observation(timestamp, frame, speed_mps, instruction, extra)
```

`frame` 是**原始分辨率 RGB**，预处理（缩放、归一化、是否拼接历史帧）属于适配器。
`timestamp` 用 CARLA 仿真时间，不用墙钟——集群上跑批时两者差得离谱。

### 2. `Action` —— 上层认什么

```python
Action(throttle, brake, steer, intent)
```

`throttle/brake/steer` 是执行量，`intent` 只是语义标签（CRUISE/BRAKE/STOP），
用于记录和兜底判定。任何模型输出都要被翻译成这四种字段。

### 3. `VLAAdapter` —— 适配器的最小形状

```python
name: str
latency_hint_s -> float
reset(instruction: str) -> None
act(obs: Observation) -> Action
```

`tests/test_vla_contract.py` 会检查这些。

## 会变、而且必须由适配器吸收的四样东西

| 差异 | 为什么危险 | 放哪 |
|---|---|---|
| **动作空间**：7 维归一化连续量 / 离散 token 词表 / 三档语义 | 直接往上传，上层就得知道是哪家模型 | `act()` 内部翻译成 `Action` |
| **预处理**：224×224？ImageNet 归一化？要不要语言指令？要不要 4 帧历史？ | 每家的要求都不一样，散到上层就再也收不回来 | `act()` 内部，内部状态用 `reset()` 清 |
| **延迟**：0.3 s ~ 3 s | 控制步长 50 ms。同步等模型 = 车僵住 | `latency_hint_s` 声明 + `AgentLoop` 的 hold-last／watchdog |
| **训练数据格式** | 数据 schema 绑死某个模型，换模型就得重录 | 中间格式（帧 + 指令 + 动作 + 真值），转换脚本按模型生成 |

## 加一个模型

```python
# campus_vla/vla/openvla.py
from .base import Action, Observation
from .registry import register


@register("openvla")
class OpenVLAAdapter:
    name = "openvla"

    def __init__(self, checkpoint: str = "...", device: str = "cuda") -> None:
        self._model = None          # 延迟加载：不要在 __init__ 里吃满显存
        self._checkpoint = checkpoint
        self._device = device
        self._history = []

    @property
    def latency_hint_s(self) -> float:
        return 0.8                  # ★ 老实填实际测得的值

    def reset(self, instruction: str) -> None:
        self._history.clear()
        self._instruction = instruction

    def act(self, obs: Observation) -> Action:
        # 1) 预处理：这是本模型专属的知识，别泄漏到上层
        image = self._preprocess(obs.frame)
        # 2) 推理
        raw = self._model.predict(image, obs.instruction)
        # 3) 翻译成契约类型
        return Action(
            throttle=raw[0], brake=raw[1], steer=raw[2], intent=self._intent(raw)
        )
```

然后在 `campus_vla/vla/registry.py` 的 `_load_builtin()` 里加一行
`from . import openvla  # noqa: F401`，就能 `--adapter openvla`。

**上层（`agent/loop.py`、`recorder.py`、`metrics.py`）一行都不用改。**
如果改到它们了，说明契约没定好，停下来先修契约。

## 轨迹输出的模型怎么接

上面的例子是**输出动作**的模型（7 维连续量／离散 token／三档语义）。端到端轨迹模型
（如 UniDriveVLA）输出的是 `(N, 2)` 未来轨迹而不是动作，中间要垫一层：

```text
(N,2) 自车系轨迹 → EgoTrajectory(source = 模型自己的名字) → PurePursuitFollower → Action
```

两条硬要求：

1. **轨迹的 `source` 必须写模型自己的**（如 `unidrivevla`），不许沿用 `route_trajectory`
   默认值 —— 否则记录里分不清是模型预测还是几何规则生成的，模型成绩也就无法对比；
2. **不要在适配器里另写一套控制律**。轨迹跟随统一走 `traj.PurePursuitFollower`，
   否则同一个轨迹会有两种转向解，出了问题分不清是模型错还是跟随错。

六路相机这类「`Observation` 装不下」的输入，目前从 `extra` 取（适配器侧权宜），
参考实现与待定项见 [`vla-adapter.md`](vla-adapter.md)。

## 三个容易翻车的点

1. **在 `__init__` 里加载模型。** 构造适配器是在 CARLA 已经起来之后调用的，
   加载 14 GB 权重会把显存挤爆、把 sim 卡死。延迟到第一次 `act()` 再加载。
2. **`latency_hint_s` 填 0。** 调度器会当成同步调用，模型一慢，控制就一顿一顿的。
3. **让模型直接吃 `obs.extra['nearest_distance_m']`。** 那是**真值**，
   只有 `mock` 允许用（它就是规则的替身）。真模型用它等于开卷考试，
   换到真实场景立刻失效。

## 换模型时的检查清单

- [ ] `tests/test_vla_contract.py` 全绿
- [ ] 用同一个 `--scenario` 跑一遍，`run_eval.py` 的 `data_source` 仍是 `ground_truth`
- [ ] `summary.json` 里的 `held_frames` 没有明显上升（说明延迟在可接受范围）
- [ ] 旧适配器还在，`available()` 里两个都在——不要为了换模型删掉上一个
