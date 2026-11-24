# 校园地图导入 CARLA —— 操作手册

本目录是「把 LG600 校园搬进 CARLA」的全部材料。

| 文件 | 是什么 | 怎么来的 |
|---|---|---|
| `LG600_environment.fbx` | 21.9 MB，270 网格 / 353,466 面 / 贴图内嵌 | 由 `LG600_environment.glb`（51.4 MB）经 Blender 转换 |
| `LG600.xodr` | 600 m 直线路网，左右各 2 车道，宽 3.5 m | 由 `route.json` 的 121 个路径点生成 |

生成脚本：`scripts/inspect_glb.py`（看资产结构）、`glb_to_fbx.py`（Blender 转换）、
`make_xodr.py`（生成路网）。三个都可以重跑。

---

## 前提：必须是源码版 CARLA

打包版（`CarlaUE4.exe`）**没有 Unreal 编辑器**，无法导入自定义地图。
官方文档写明：打包版只能走 Linux + Docker，Windows 上必须源码编译。
编译步骤见 `docs/build-windows.md`。

---

## 第 1 步：放进 Import 目录

```
<CARLA_ROOT>\Unreal\CarlaUE4\Import\
    ├── LG600_environment.fbx
    └── LG600.xodr
```

`make import` 会扫描这个目录，把 `.fbx` + `.xodr` 一起做成一张地图。
**两个文件必须同名同基**（`LG600`），否则匹配不上。

## 第 2 步：导入

```bat
cd <CARLA_ROOT>
make import
```

跑完在 `Unreal\CarlaUE4\Content\Carla\Maps\LG600.umap` 生成地图。
如果 `make import` 报错，可以退回手动导入（见下方「手动路线」）。

## 第 3 步：坐标系对齐 —— 最容易翻车的一步

| | 单位 | 上方向 | 朝向 | 原点 |
|---|---|---|---|---|
| `.xodr`（OpenDRIVE） | **米** | Y | +X | 路线起点 |
| Unreal / CARLA | **厘米** | Z | +X | 世界原点 |

- FBX 导出时已按 `global_scale=100` 做了米→厘米
- 轴向由 FBX 的 `axis_forward=-Z, axis_up=Y` + UE 导入时勾选 **Convert Scene** 处理
- **验证方法**：进编辑器后按 `F` 聚焦，看路面是不是在 Z=0 附近、路是不是沿 +X 延伸
- 如果路面浮空或沉到地下：整体 Z 偏移；如果路是横着的：轴向没转对

## 第 4 步：打语义标签

CARLA 的语义分割相机靠 **Actor Tag** 分类。270 个网格里挑出以下几类贴标签：

| Tag | 对应 |
|---|---|
| `Roads` | 路面 |
| `Sidewalks` | 人行道、路缘 |
| `Buildings` | 建筑 |
| `Vegetation` | 树、草地 |
| `Poles` | 路灯、标志杆 |
| `Fences` | 栏杆、护栏 |

不打标签的话，语义分割相机出来是一片黑（全归到 `Unlabeled`）。

## 第 5 步：烘焙行人导航

```
Window → AI → Generate Pedestrian Navigation
```

不烘焙的话，CARLA 的 AI 行人（`controller.ai.walker`）在这张图上不会走。

## 第 6 步：接回项目

```python
# campus_vla/config.py
CARLA_HOST = "127.0.0.1"    # 服务端在别的机器就填它的 IP
TOWN = "LG600"
```

客户端要用**源码版编译出来的 wheel**（`PythonAPI\carla\dist`），不能用 PyPI 那个，
版本必须和服务端一致：

```powershell
pip uninstall carla
pip install <CARLA_ROOT>\PythonAPI\carla\dist\carla-0.9.16-cp311-*.whl
```

---

## 手动路线（`make import` 失败时）

1. 打开 `Unreal\CarlaUE4\CarlaUE4.uproject`（要点「是」重新编译 DLL）
2. `File → New Level → Empty Level`
3. `File → Import Into Level` 选 `LG600_environment.fbx`，勾选 **Combine Meshes = off**
   （270 个网格要保留独立，才好打语义标签）
4. 把 XODR 生成的路面参考对齐到网格（可用 `File → Import` 导入 xodr 生成道路参考线）
5. 打标签 → 烘焙导航 → `File → Save Current Level As` 存成 `LG600`
6. 在 `Unreal\CarlaUE4\Config\DefaultEngine.ini` 里把默认地图指向它（可选）

---

## 已知风险

1. **270 个网格的缩放/朝向**：原 glb 是 `autodrive/tools/extract_campus.py` 导出的，
   `route.json` 里注明 `local_gltf_to_unity: [x, y, -z]`、`importer must preserve scale=1`。
   转换时已按 1:1 保留，但第一次进编辑器仍要肉眼核一遍。
2. **贴图**：FBX 里是内嵌的（27 张，12.9 MB）。UE 导入时若提示找不到材质，
   检查 FBX 的 embed media 选项。
3. **600 m 单条路**：CARLA 的 Traffic Manager 对超长单段 road 没问题，
   但行人导航烘焙在这种长直图上可能很慢。
