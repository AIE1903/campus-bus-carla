# 在学校仿真校巴上选用修正版

使用原生 1920 × 1080 前视、110° 水平视场角、相机曝光时刻的同步位姿和原始 YOLO11n 权重。校巴根据行人当前位置、下一秒的横向移动预测和离开车道的连续观测决定何时停车和起步。前车、自行车与摩托车仍用原有距离规则。历史对照入口 `yolo_rule` 保持不变。

### 选择一个运行入口

在本仓库直接运行时，使用 `from campus_vla.vla.campus_corrected import CampusCorrectedRule` 和 `from campus_vla.sim.bus_brakes import configure_bus_brakes`。学校旧运行环境可以从本仓库根目录导出独立模块，沿用已安装的学校依赖和权重。

```bash
python scripts/export_campus_school_adapter.py --output ./runs/school-corrected
```

把 `runs/school-corrected` 加入学校进程的 Python 模块搜索路径。下面的示例使用导出包。若按注册名构造，在该进程先执行 `import campus_school_corrected`，再选择 `campus_corrected_rule`。两个入口共用同一个注册名，每个进程只导入其中一个。原有的 `--school-adapter` 参数可以继续用于校验冻结的学校控制器。

```python
from campus_school_corrected import CampusCorrectedRule, configure_bus_brakes

# ego 是刚生成的 vehicle.aie1903.campusbus，尚未开始本趟行驶。
brake_receipt = configure_bus_brakes(ego, profile="corrected_1800")
controller = CampusCorrectedRule(weights="/path/to/yolo11n.pt", device="cuda:0")
controller.reset(instruction)
# 每次曝光，沿用学校已同步的 1080p RGB、相机及自车位姿。
action = controller.act(obs)
```

每趟开始都要重置轨迹。按原车控时序应用动作，保存执行器读回、`brake_receipt` 和 `controller.describe()`。在 `obs.extra["campus_exposure"]` 中提供曝光帧号、相机帧号、自车帧号、曝光时间、水平视场角、相机到世界变换矩阵和该帧自车位姿。详见 [控制器的观测检查](../../campus_vla/vla/campus_corrected.py)。仿真器内部的演员位置只用于评分。

### 何时停车和起步

- 前方有路边行人时，校巴先把目标速度限制在 2 米/秒。脚部出画后，已估算过身高的行人可继续用头部定位。
- 行人框同时被画面底部和侧边截断，框顶可能只剩肩膀。当同一行人连续位于同侧、横向距中心至少 2.10 米，且框变窄、内侧边缘向画面外移动时，忽略由此产生的折返预警。这个判断不能解除已有停车，也不能覆盖另一人的预警。
- 有效占道或入道预警触发满刹。近处的危险行人要逐人确认离开。漏检、位置外推或另一个人离开都不能单独解除这类停车。跟踪编号中断后，仅在车道内重新观察到方向、位置和距离一致的连续移动时，才尝试接续从未同屏的两段轨迹。如果人彻底消失且无法确认离开，校巴可能一直等候。
- 同一行人连续出现在同侧，横向距中心至少 2.10 米、观测跨度至少 0.18 秒，相邻观测间隔不超过 1 秒，且没有新的入道预警，才确认离开。仅在前方没有其他障碍、基础控制允许巡航时辅助低速起步。再次出现危险会重新制动。

逐帧查看 `action.meta["campus_forecast"]["yield_control"]`。其中 `mode` 的 `approach`、`yield`、`restart`、`clear` 分别表示靠近时限速、停车让行、行人离开后辅助起步、交回基础规则。`pending_ids` 记录仍需确认的行人，`released_ids` 记录当次确认离开的行人，`outward_corner_ids` 记录向画面外收窄的边角框。原始预测 `warning` 仍保留，实际动作以 `requested_action` 和车辆读回为准。

`school_base_commit` 标记旧学校接口的来源。导出目录的 `manifest.json` 提供实际文件哈希。实验使用每轮 1,800 牛·米的仿真校巴配置。复核历史记录时可显式选择 `legacy_450`。历史控制器的导出脚本保留在版本 `e62cd8c`。

用 `python -m pytest -q tests/test_pedestrian_yield.py` 可复核双向横穿、占道停留、边角截断、再次入道、多人、同车道前车以及车窗歧义框。三帧示例在输入车速 3 米/秒时，5.40 秒先减速，5.65 秒和 5.90 秒请求满刹。此示例只检查感知与动作的连接，起步表现须看闭环车速和位移。
