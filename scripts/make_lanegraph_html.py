"""Generate a self-contained pan/zoom viewer for the lane graph overlay.

The page embeds no external dependencies: plain HTML + canvas-free CSS transform
pan/zoom on a single image, plus the road table rendered next to it.

Usage: python scripts/make_lanegraph_html.py
"""

import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REVIEW = ROOT / "maps" / "review"
IMG = "lanegraph_on_map.png"
CSV = REVIEW / "lanegraph.csv"
OUT = REVIEW / "lanegraph.html"

rows = []
if CSV.is_file():
    with open(CSV, encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))

table_rows = "\n".join(
    f"      <tr><td>{r['id']}</td><td>{r['name']}</td><td>{r['length_m']}</td>"
    f"<td>{r['start']}</td><td>{r['end']}</td><td>{r['z_range']}</td></tr>"
    for r in rows
)

HTML = f"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>下园车道图 · 核对</title>
<style>
  :root {{ color-scheme: light; }}
  body {{ margin: 0; font: 14px/1.5 system-ui, "Segoe UI", "Microsoft YaHei", sans-serif;
         background: #f4f4f6; color: #222; }}
  header {{ padding: 12px 18px; background: #fff; border-bottom: 1px solid #ddd;
            position: sticky; top: 0; z-index: 10; }}
  h1 {{ margin: 0 0 4px; font-size: 17px; }}
  .hint {{ color: #666; font-size: 12.5px; }}
  #stage {{ position: relative; overflow: hidden; height: 72vh; background: #e9e9ee;
            border-bottom: 1px solid #ddd; cursor: grab; }}
  #stage.dragging {{ cursor: grabbing; }}
  #planet {{ position: absolute; transform-origin: 0 0; will-change: transform; }}
  img {{ display: block; image-rendering: auto; }}
  .panel {{ padding: 14px 18px; background: #fff; }}
  table {{ border-collapse: collapse; font-size: 13px; margin-top: 6px; }}
  th, td {{ border: 1px solid #dcdfe4; padding: 4px 10px; text-align: left; }}
  th {{ background: #f0f2f5; }}
  .legend span {{ display: inline-block; margin-right: 16px; }}
  .sw {{ display: inline-block; width: 22px; height: 5px; vertical-align: middle;
         margin-right: 6px; border-radius: 2px; }}
  button {{ font: inherit; padding: 3px 10px; margin-right: 6px; cursor: pointer;
            border: 1px solid #bbb; background: #fff; border-radius: 4px; }}
  button:hover {{ background: #eef3ff; }}
</style>
</head>
<body>
<header>
  <h1>下园车道图 · 人工核对</h1>
  <div class="hint">
    滚轮缩放、拖动平移。<b>青色</b>=主干道（1802 m），<b>橙色</b>=南侧支路（196 m），
    <b>紫点</b>=原始锚点（标注的是实测地面高度）。红色细线是 100 m 坐标网格。
  </div>
  <div style="margin-top:8px">
    <button onclick="zoomBy(1.25)">放大</button>
    <button onclick="zoomBy(0.8)">缩小</button>
    <button onclick="resetView()">复位</button>
    <span class="hint" id="zoomlabel">100%</span>
  </div>
</header>

<div id="stage">
  <div id="planet"><img id="map" src="{IMG}" alt="lane graph overlay"></div>
</div>

<div class="panel">
  <div class="legend">
    <span><i class="sw" style="background:#00c8ff"></i>主干道 undergarden_main</span>
    <span><i class="sw" style="background:#ffa000"></i>支路 undergarden_south</span>
    <span><i class="sw" style="background:#ff00ff"></i>锚点（实测高度）</span>
  </div>

  <table>
    <thead>
      <tr><th>id</th><th>名称</th><th>长度 (m)</th><th>起点 (x, y)</th><th>终点 (x, y)</th><th>高程范围 (m)</th></tr>
    </thead>
    <tbody>
{table_rows}
    </tbody>
  </table>

  <h3 style="margin:16px 0 6px; font-size:15px">怎么核对</h3>
  <ol style="margin:0; padding-left:20px; font-size:13.5px">
    <li>看青色主线是不是<b>贴在路面走廊里</b>，有没有明显穿楼、切角、跨过草坪/水面。</li>
    <li>看橙色支路是否连着主线、走向对不对（它是向南的那条）。</li>
    <li>看紫点的实测高度是否和周围地形一致（差值超过 10 m 的段落可疑）。</li>
    <li>把不对的位置按 <code>x≈…, y≈…</code> 记下来告诉我，我改锚点后重生成。</li>
  </ol>

  <p class="hint" style="margin-top:12px">
    生成方式：16 个 Unity path 锚点（投放实测确认在实地上）→ Catmull-Rom 平滑 →
    按锚点实测高度写 elevation → 2 车道/向、车道宽 3.5 m。
    尚未验证：接进 CARLA 后能不能连续行驶（物理面有多层，投放测试结果不稳定）。
  </p>
</div>

<script>
  const stage = document.getElementById('stage');
  const planet = document.getElementById('planet');
  const map = document.getElementById('map');
  const label = document.getElementById('zoomlabel');

  let scale = 0.5, tx = 0, ty = 0, dragging = false, lx = 0, ly = 0;

  function apply() {{
    planet.style.transform = `translate(${{tx}}px, ${{ty}}px) scale(${{scale}})`;
    label.textContent = Math.round(scale * 100) + '%';
  }}

  function zoomBy(factor) {{
    const cx = stage.clientWidth / 2, cy = stage.clientHeight / 2;
    const wx = (cx - tx) / scale, wy = (cy - ty) / scale;
    scale = Math.min(4, Math.max(0.1, scale * factor));
    tx = cx - wx * scale;
    ty = cy - wy * scale;
    apply();
  }}

  function resetView() {{ scale = 0.5; tx = 0; ty = 0; apply(); }}

  stage.addEventListener('wheel', (e) => {{
    e.preventDefault();
    const rect = stage.getBoundingClientRect();
    const mx = e.clientX - rect.left, my = e.clientY - rect.top;
    const wx = (mx - tx) / scale, wy = (my - ty) / scale;
    const factor = e.deltaY < 0 ? 1.15 : 0.87;
    scale = Math.min(4, Math.max(0.1, scale * factor));
    tx = mx - wx * scale;
    ty = my - wy * scale;
    apply();
  }}, {{ passive: false }});

  stage.addEventListener('mousedown', (e) => {{
    dragging = true; lx = e.clientX; ly = e.clientY; stage.classList.add('dragging');
  }});
  window.addEventListener('mousemove', (e) => {{
    if (!dragging) return;
    tx += e.clientX - lx; ty += e.clientY - ly;
    lx = e.clientX; ly = e.clientY;
    apply();
  }});
  window.addEventListener('mouseup', () => {{
    dragging = false; stage.classList.remove('dragging');
  }});

  if (map.complete) resetView(); else map.onload = resetView;
</script>
</body>
</html>
"""

OUT.write_text(HTML, encoding="utf-8")
size_kb = OUT.stat().st_size / 1024
print(f"html -> {OUT} ({size_kb:.0f} KB)")
