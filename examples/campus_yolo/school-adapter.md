# 在学校仿真校巴上选用修正版

学校已有的 1080p 控制器负责双视图检测、距离规则和实际动作请求。以下入口沿用它的相机与控制接口，加载本仓库的检测器、行人预测器和轮端制动设置。准备已经安装学校运行依赖的 Python 环境、原始 YOLO11n 权重，以及上一版学校适配器目录（含 `campus_latest.py`）。从团队仓库根目录执行：

```bash
python scripts/export_campus_school_adapter.py --school-adapter /path/to/frozen/adapter --output ./runs/school-corrected
```

把新生成的 `runs/school-corrected` 加入学校 Python 进程的模块搜索路径。新包可以和原适配器并存。按注册名创建控制器时，在同一个 Python 进程中先执行 `import campus_school_corrected`，再选择 `campus_corrected_rule`。也可以直接按下例构造控制器。历史跑批入口仍会按原配置选择旧控制器。

```python
from campus_school_corrected import CampusCorrectedRule, configure_bus_brakes

# ego 是刚生成的 vehicle.aie1903.campusbus，尚未开始本趟行驶。
brake_receipt = configure_bus_brakes(ego, profile="corrected_1800")
controller = CampusCorrectedRule(weights="/path/to/yolo11n.pt", device="cuda:0")
controller.reset(instruction)
# 每次曝光，沿用学校已同步的 1080p RGB、相机及自车位姿。
action = controller.act(obs)
```

按原车控时序应用动作并记录执行器读回。将 `brake_receipt` 与 `controller.describe()` 写入本趟元数据。前者记录轮端设定前后的实测扭矩，后者记录基础控制器和实际加载的源文件；每帧动作的 `meta["campus_forecast"]` 也包含这些源码的身份。`school_base_commit` 表示沿用的旧控制实现。目录中的 `manifest.json` 同时提供逐文件字节哈希和统一 LF 后的哈希，方便 Windows 与 Linux 核对同份源码。

每趟开始都要重置轨迹。做对照时，给同款车分别选择 `legacy_450` 或 `corrected_1800`，独立选择对应预测器，然后核对车辆的四轮物理读回。附带的三帧 CPU 实图核验使用示例速度 3 米/秒，对应 5.40 秒正常行驶、5.65 秒和 5.90 秒请求满刹；该检查验证识别、预测与动作接线，车辆能否停稳另由闭环实测评分。
