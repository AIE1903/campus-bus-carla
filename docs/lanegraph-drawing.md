# 手动绘制车道图

> 2026-11-28 · 自动生成的第一版路线不准，这里给两种**手动放路线**的办法。

---

## 先查了现成的工具（结论：没有现成可用的）

| 工具 | 情况 |
|---|---|
| **CARLA 官方 Inkscape 插件** | 0.9.11 起已从仓库移除（0.9.11–0.9.16 全部查过，`Util/Inkscape` 不存在） |
| **SUMO netedit** | 功能正合适（编辑路网 + 导出 OpenDRIVE），但**本机没装**，要下 SUMO + Java |
| **RoadRunner** | 最顺手（直接导 OpenDRIVE），但需要 MATLAB 校园授权，本机没有 |
| **Blender** | ✅ **本机已装 5.3**，而且我们整条导入链路都在用它 |

所以推荐 **Blender**：不用装东西，而且能**看着真实校园三维模型**画线。

---

## 方案 A：Blender 里画（推荐）

### 0. 不想从零画？先把现有线变成可编辑的

打开校园模型 → Scripting 里依次运行：

```
scripts/blender_setup_lanegraph.py      建 RoadCurves 集合 + 切顶视图
scripts/blender_import_anchors.py       把当前车道图导成可拖动曲线
```

第二条会把现有的两条路（78 + 12 个点）**简化成 7 + 3 个控制点**，
你只要在顶视图里把这几个点拖到真实路面上就行，不用从头画。

> 如果 `maps/review/manual_anchors.json` 存在，它会优先导入那个；否则导入当前的 `maps/undergarden.xodr`。

### 1. 打开校园模型

```
D:\carla\campus_src\undergarden.blend
```

（285 MB，打开要 1–2 分钟）

### 2. 准备绘制环境

打开 **Scripting** 标签页 → Open → 选
`scripts/blender_setup_lanegraph.py` → 点 **Run Script**。

它做三件事：

- 建一个 `RoadCurves` 集合（导出只认这个集合）
- 把视图切成**正上方正交**
- 打印绘制提示

### 3. 画线

| 操作 | 说明 |
|---|---|
| 选中 `RoadCurves` 集合 | Outliner 里点它，新曲线自动进这个集合 |
| `Shift+A` → Curve → **Path** | 画折线（每点之间是直线） |
| `Shift+A` → Curve → **Bezier** | 画平滑曲线 |
| 顶视图里点几下 | 每次点击落一个控制点 |
| `Tab` 进出编辑模式 | 拖动控制点修正 |
| `N` 面板 | 输入**精确坐标** |
| `G` / `Alt+A` | 移动 / 取消选择 |

**一条路画一条曲线**，曲线名字就是道路名（导出后成为 road 名）。

### 4. 导出

同一个 Scripting 标签页 → Open → `scripts/blender_export_lanegraph.py` → **Run Script**。

它会：

- 取出每条曲线的控制点
- **从 2000 m 高处向下打射线**，把每个点贴到真实地面（所以**不用管 Z**）
- 写出 `maps/review/manual_anchors.json`
- 打印每条路的点数和 z 范围

> ⚠️ 如果某点的 z 突然很高（比如 60 m），说明**那个点打在建筑屋顶上了**——你画歪了，回到上一步调整。

### 5. 生成 + 检查

```powershell
conda run -n carla-vla python scripts\make_lanegraph.py --anchors maps\review\manual_anchors.json
conda run -n carla-vla python scripts\make_lanegraph_html.py
```

然后双击 `maps/review/lanegraph.html` 看效果。

---

## 方案 B：网页点选（不想开 Blender 时用）

双击 **`maps/review/lanegraph_editor.html`**（14 KB，图片引用同目录的叠加图）。

| 操作 | 效果 |
|---|---|
| 图上单击 | 加一个路点（默认吸附到已有点，12 m 内） |
| 拖点 | 移动路点 |
| 选中点按 `Delete` | 删除路点 |
| 滚轮 / 拖动空白处 | 缩放 / 平移 |
| `Ctrl+Z` | 撤销 |
| 左侧「+ 新道路」 | 新建一条路 |
| 左侧「下载 JSON」 | 导出 `manual_anchors.json` |

导出的文件放到 `maps/review/manual_anchors.json`，然后同方案 A 第 5 步。

> 缺点：没有高度信息（Z 由脚本按最近的实测锚点插值），需要先在别处知道地形高度。

---

## 两种方案的取舍

| | Blender | 网页编辑器 |
|---|---|---|
| 要装东西 | 否（已装） | 否 |
| 能看到真实三维校园 | ✅ | ❌ 只有俯视贴图 |
| 高度自动贴地 | ✅ 射线检测 | ❌ 插值 |
| 操作熟练度 | 需要会一点 Blender | 开箱即用 |
| 适合 | 精修、多路段 | 快速试画 |

---

## 画完之后

```powershell
# 1) 生成 xodr + 叠加图 + 表格
conda run -n carla-vla python scripts\make_lanegraph.py --anchors maps\review\manual_anchors.json

# 2) 生成核对页面
conda run -n carla-vla python scripts\make_lanegraph_html.py

# 3) 把 xodr 放到 CARLA 里（不用重新导入地图）
copy maps\undergarden.xodr D:\carla\Unreal\CarlaUE4\Content\undergarden\Maps\undergarden\OpenDrive\
```

第 3 步后重启服务端即可生效——OpenDRIVE 是**运行时读取**的，改完不用重导地图。

---

## 相关文件

| 文件 | 用途 |
|---|---|
| `scripts/blender_setup_lanegraph.py` | 建集合 + 切顶视图 |
| `scripts/blender_export_lanegraph.py` | 曲线 → JSON（含射线贴地） |
| `scripts/make_lanegraph.py` | JSON → xodr + 叠加图 + 表格 |
| `scripts/make_lanegraph_html.py` | 生成核对页面 |
| `scripts/make_lanegraph_editor.py` | 生成网页版点选编辑器 |
| `docs/lanegraph-review.md` | 第一版车道图的核对说明 |
