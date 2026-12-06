# 六路相机怎么挂（唯一入口）

> 2026-12-03 · 对应 PR #15 的相机部分
> 结论：**不要抄脚本**。挂六路相机只有一个函数和一条命令。

---

## 一条命令

```powershell
python scripts/mount_cameras.py --frames 10 --out runs/mount_check
```

这条命令会：

1. 连 `127.0.0.1:2000`；
2. 在蓝图库里找 `vehicle.aie1903.campusbus`（找不到会明确报错，说明 `VehicleFactory` 没注册）；
3. 生成车辆，静置 5 帧等悬挂稳定；
4. 按 `camera_spec_v2.json` 挂六路 RGB；
5. 采 10 帧存成 PNG；
6. 销毁所有东西，恢复世界设置。

只想看挂载参数、不连 CARLA：

```powershell
python scripts/mount_cameras.py --dry-run
```

---

## 代码里怎么用

```python
from campus_vla.sim.mount import attach_six_cameras, detach_cameras

cameras = attach_six_cameras(world, vehicle)
# cameras == {"front": actor, "rear": actor, ...}
...
detach_cameras(cameras)
```

需要收图就传回调：

```python
def on_image(camera_id, image):
    image.save_to_disk(f"runs/out/{camera_id}_{image.frame:06d}.png")

cameras = attach_six_cameras(world, vehicle, on_image=on_image)
```

---

## 六路装在哪

规格来自 `Unreal/CarlaUE4/Content/CampusBus/camera_spec_v2.json`，版本 `bus-proposed-v2`：

| camera_id | x (m) | y (m) | z (m) | yaw | pitch | fov |
|---|---|---|---|---|---|---|
| front | 5.0 | 0.0 | 3.95 | 0° | −19° | 110° |
| rear | −5.0 | 0.0 | 3.95 | 180° | −15° | 110° |
| left_front | 4.2 | −1.5 | 3.95 | 180° | −12° | 110° |
| right_front | 4.2 | 1.5 | 3.95 | 180° | −12° | 110° |
| left_rear | −4.2 | −1.5 | 3.95 | 0° | −12° | 110° |
| right_rear | −4.2 | 1.5 | 3.95 | 0° | −12° | 110° |

坐标是**自车系**：+x 前、+y 右、+z 上，原点在车辆 actor 原点（地面、车身水平中心）。

同一侧的前后相机**对向安装**（前侧朝后、后侧朝前），这样 12 m 车身中段才有重叠覆盖，不用把 FOV 拉到严重畸变。

---

## 为什么不做 Skeleton Socket

两个原因，都不是偷懒：

1. **UE4 的 Python API 写不了 Skeleton Socket**，属性是 protected。真要做只能写 C++ commandlet 或在编辑器里手点——付出这个代价换来的收益很小。
2. **CARLA 官方的相机本来就是运行时挂的**。`sensor.set_transform(...)` / `spawn_actor(..., attach_to=vehicle)` 是官方示例和文档的标准写法。

真正影响复现性的不是「有没有 socket」，而是「规格有没有版本、挂载代码是不是只有一份」。这两件事由本模块 + `camera_spec_v2.json` 解决。

> 如果以后确实需要「在 UE 编辑器里直接看到六个相机」（比如做美术预览），再考虑 C++ 路线；在那之前它属于已知限制，不是未完成项。

---

## 验证

```bash
# 纯 Python 单测，不需要 CARLA
uv run --with pytest pytest tests/test_camera_mount.py -q
```

在 CARLA 里验证：

```powershell
python scripts/mount_cameras.py --frames 10 --out runs/mount_check
```

看 `runs/mount_check/` 下是不是 `front_*.png` 等六组文件，每路帧数一致。

---

## 相关文件

- `campus_vla/sim/mount.py` —— 挂载实现
- `scripts/mount_cameras.py` —— CLI
- `campus_vla/sim/camera_specs.py` —— 规格与校验
- `Unreal/CarlaUE4/Content/CampusBus/camera_spec_v2.json` —— 规格数据
- `scripts/verify_bev_rig.py` —— 更重的核验（安装位、遮挡、FPS），挂载也走同一套规格
