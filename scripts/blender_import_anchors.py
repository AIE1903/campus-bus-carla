"""把已有的车道图锚点导入 Blender，变成可拖动的曲线。

用法（Blender 里 Scripting 标签页运行，或命令行 --python）：

    blender "D:\\carla\\campus_src\\undergarden.blend" --python scripts/blender_import_anchors.py

数据来源（按优先级）：
  1. maps/review/manual_anchors.json（如果存在）
  2. maps/undergarden.xodr 的 planView 几何（当前自动生成的那条）

导入后每条 road 变成一条 POLY 曲线，放进 RoadCurves 集合，可以直接在顶视图里拖控制点修正，
改完运行 blender_export_lanegraph.py 导回 JSON。
"""

import json
import re
from pathlib import Path

import bpy

COLLECTION_NAME = "RoadCurves"
ROOT = Path(__file__).resolve().parents[1]
MANUAL = ROOT / "maps" / "review" / "manual_anchors.json"
XODR = ROOT / "maps" / "undergarden.xodr"


def load_from_manual() -> list[tuple[str, list[tuple[float, float, float]]]]:
    data = json.loads(MANUAL.read_text(encoding="utf-8"))
    roads = []
    for r in data["roads"]:
        pts = []
        for p in r["points"]:
            z = p[2] if len(p) > 2 else 0.0
            pts.append((float(p[0]), float(p[1]), float(z)))
        if len(pts) >= 2:
            roads.append((r.get("name", "road"), pts))
    return roads


def load_from_xodr() -> list[tuple[str, list[tuple[float, float, float]]]]:
    text = XODR.read_text(encoding="utf-8")
    roads = []
    for m in re.finditer(r'<road name="([^"]+)".*?<planView>(.*?)</planView>\s*'
                         r'<elevationProfile>(.*?)</elevationProfile>', text, re.S):
        name, plan, elev = m.group(1), m.group(2), m.group(3)
        pts = []
        for g in re.finditer(r'x="([-\d.]+)" y="([-\d.]+)"', plan):
            pts.append((float(g.group(1)), float(g.group(2)), 0.0))
        # 高程单独取（a 是起点高度）
        elevs = [float(e) for e in re.findall(r'<elevation s="[-\d.]+" a="([-\d.]+)"', elev)]
        for i in range(min(len(pts), len(elevs))):
            pts[i] = (pts[i][0], pts[i][1], elevs[i])
        if len(pts) >= 2:
            roads.append((name, pts))
    return roads


def simplify(points: list[tuple[float, float, float]], tolerance: float = 25.0):
    """Douglas-Peucker 简化（在 XY 平面上），让曲线只有少量控制点便于拖动。"""
    if len(points) <= 2:
        return points

    def rdp(pts, eps):
        if len(pts) < 3:
            return pts
        (x1, y1), (x2, y2) = (pts[0][0], pts[0][1]), (pts[-1][0], pts[-1][1])
        dx, dy = x2 - x1, y2 - y1
        norm = (dx * dx + dy * dy) ** 0.5 or 1e-9
        dmax, idx = -1.0, 0
        for i in range(1, len(pts) - 1):
            px, py = pts[i][0], pts[i][1]
            d = abs(dy * px - dx * py + x2 * y1 - y2 * x1) / norm
            if d > dmax:
                dmax, idx = d, i
        if dmax > eps:
            left = rdp(pts[:idx + 1], eps)
            right = rdp(pts[idx:], eps)
            return left[:-1] + right
        return [pts[0], pts[-1]]

    return rdp(points, tolerance)


coll = bpy.data.collections.get(COLLECTION_NAME)
if coll is None:
    coll = bpy.data.collections.new(COLLECTION_NAME)
    bpy.context.scene.collection.children.link(coll)

if MANUAL.is_file():
    roads = load_from_manual()
    print(f"[import] 来源: {MANUAL}")
else:
    roads = load_from_xodr()
    print(f"[import] 来源: {XODR}")

if not roads:
    print("[import] 没有读到任何道路")
else:
    for name, pts in roads:
        obj = bpy.data.objects.get(name)
        if obj is not None:
            print(f"[import] 已存在 {name}，跳过（避免覆盖你画的）")
            continue
        raw_n = len(pts)
        pts = simplify(pts, tolerance=25.0)
        curve = bpy.data.curves.new(name, type="CURVE")
        curve.dimensions = "3D"
        spline = curve.splines.new("POLY")
        spline.points.add(len(pts) - 1)
        for i, (x, y, z) in enumerate(pts):
            spline.points[i].co = (x, y, z, 1.0)
        nobj = bpy.data.objects.new(name, curve)
        coll.objects.link(nobj)
        print(f"[import] {name}: {raw_n} 点简化为 {len(pts)} 个控制点，可拖动修正")

print("""
[import] 下一步：
  1. 选中一条曲线 → Tab 进编辑模式 → 拖动控制点贴合真实路面
  2. 需要加密就在两点之间 Alt+A 全不选 → 选中段 → 右键 Subdivide
  3. Shift+D 可以复制出一条新路
  4. 改完运行 blender_export_lanegraph.py 导出 JSON
""")
