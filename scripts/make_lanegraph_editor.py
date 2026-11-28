"""Generate a self-contained HTML editor for drawing the lane graph by hand.

The page embeds the campus top view, the world<->pixel mapping, and the current
automatically generated roads as a starting point. You click to add points,
drag to move them, and export a JSON that feeds `make_lanegraph.py --anchors`.

Everything runs locally in the browser: no server, no external assets.
"""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REVIEW = ROOT / "maps" / "review"
META = REVIEW / "view_meta.json"
if not META.is_file():
    META = Path(r"D:\carla\campus_src\review\view_meta.json")
TEXTURED = Path(r"D:\carla\campus_src\review\top_textured.png")
XODR = ROOT / "maps" / "undergarden.xodr"
OUT = REVIEW / "lanegraph_editor.html"

meta = json.loads(META.read_text(encoding="utf-8"))

# 用现有 xodr 的几何作为起始线（方便在它基础上改）
import re

seed_roads = []
if XODR.is_file():
    text = XODR.read_text(encoding="utf-8")
    for m in re.finditer(r'<road name="([^"]+)".*?<planView>(.*?)</planView>', text, re.S):
        name, plan = m.group(1), m.group(2)
        pts = []
        for g in re.finditer(r'x="([-\d.]+)" y="([-\d.]+)"', plan):
            pts.append([round(float(g.group(1)), 1), round(float(g.group(2)), 1)])
        if len(pts) >= 2:
            seed_roads.append({"name": name, "color": "#00c8ff" if "main" in name else "#ffa000",
                               "points": pts})

print(f"seed roads: {[(r['name'], len(r['points'])) for r in seed_roads]}")

# 用相对路径引用同目录的叠加图（不内嵌 base64，页面只有几十 KB）
img_src = "lanegraph_on_map.png"
if not (REVIEW / img_src).is_file():
    print(f"警告：{REVIEW / img_src} 不存在，页面会显示空白（先跑 make_lanegraph.py）")

HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>下园车道图 · 手动绘制</title>
<style>
  :root { color-scheme: light; }
  * { box-sizing: border-box; }
  body { margin: 0; font: 13px/1.5 system-ui, "Segoe UI", "Microsoft YaHei", sans-serif;
         background: #f2f3f5; color: #222; overflow: hidden; }
  #app { display: flex; height: 100vh; }
  #side { width: 300px; flex: none; background: #fff; border-right: 1px solid #dcdfe4;
          padding: 12px; overflow-y: auto; }
  #main { flex: 1; position: relative; overflow: hidden; background: #e6e7ea; cursor: crosshair; }
  h1 { margin: 0 0 8px; font-size: 15px; }
  h2 { margin: 14px 0 6px; font-size: 13px; color: #444; }
  .row { display: flex; gap: 6px; margin-bottom: 6px; }
  button { font: inherit; padding: 4px 9px; border: 1px solid #bbbfc6; background: #fff;
           border-radius: 4px; cursor: pointer; }
  button:hover { background: #eef3ff; }
  button.primary { background: #1a73e8; border-color: #1a73e8; color: #fff; }
  button.primary:hover { background: #1557b0; }
  button.danger { color: #c62828; border-color: #e0a0a0; }
  .road { padding: 5px 7px; border: 1px solid #e1e4e8; border-radius: 5px; margin-bottom: 5px;
          cursor: pointer; display: flex; align-items: center; gap: 7px; }
  .road.active { border-color: #1a73e8; background: #f0f6ff; }
  .dot { width: 10px; height: 10px; border-radius: 50%; flex: none; }
  .road .nm { flex: 1; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  .road .len { color: #666; font-size: 11.5px; }
  #hud { position: absolute; left: 10px; top: 10px; background: rgba(255,255,255,.92);
         border: 1px solid #ccc; border-radius: 5px; padding: 6px 9px; font-size: 12px;
         pointer-events: none; }
  #status { position: absolute; right: 10px; bottom: 10px; background: rgba(255,255,255,.92);
            border: 1px solid #ccc; border-radius: 5px; padding: 5px 9px; font-size: 12px; }
  canvas { display: block; }
  .hint { color: #666; font-size: 12px; }
  textarea { width: 100%; height: 90px; font: 11px/1.4 ui-monospace, Consolas, monospace;
             border: 1px solid #ccc; border-radius: 4px; padding: 6px; }
</style>
</head>
<body>
<div id="app">
  <div id="side">
    <h1>车道图手动绘制</h1>
    <div class="hint">在图上点击加点，拖动点移动，选中点按 Delete 删除。</div>

    <h2>道路</h2>
    <div id="roads"></div>
    <div class="row">
      <button onclick="addRoad()">+ 新道路</button>
      <button class="danger" onclick="deleteRoad()">删除当前</button>
    </div>

    <h2>编辑</h2>
    <div class="row">
      <button class="primary" onclick="undo()">撤销 (Ctrl+Z)</button>
      <button onclick="clearCurrent()">清空当前道路</button>
    </div>
    <div class="row">
      <label><input type="checkbox" id="snap" checked> 吸附已有点</label>
    </div>

    <h2>导出</h2>
    <div class="row">
      <button class="primary" onclick="download()">下载 JSON</button>
      <button onclick="copyJson()">复制到剪贴板</button>
    </div>
    <textarea id="out" readonly placeholder="导出的 JSON 会显示在这里"></textarea>
    <div class="hint" style="margin-top:6px">
      保存为 <code>maps/review/manual_anchors.json</code>，然后运行：
      <pre style="margin:6px 0; white-space:pre-wrap">python scripts\make_lanegraph.py --anchors maps\review\manual_anchors.json</pre>
    </div>
  </div>

  <div id="main">
    <canvas id="cv"></canvas>
    <div id="hud">x = — , y = —</div>
    <div id="status">就绪</div>
  </div>
</div>

<script>
const META = __META__;
const SEED = __SEED__;
const IMG_SRC = "__IMG__";

const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const hud = document.getElementById('hud');
const statusEl = document.getElementById('status');

const COLORS = ['#00c8ff', '#ffa000', '#7c4dff', '#00c853', '#ff5252', '#ffd600'];

let roads = JSON.parse(JSON.stringify(SEED));
let active = 0;
let view = { scale: 0.5, ox: 0, oy: 0 };
let drag = null;          // {kind:'point', road, idx} | {kind:'pan', ...}
let history = [];
const img = new Image();

function worldToScreen(x, y) {
  return { sx: (x - META.min_x) * view.scale + view.ox,
           sy: (META.max_y - y) * view.scale + view.oy };
}
function screenToWorld(sx, sy) {
  return { x: (sx - view.ox) / view.scale + META.min_x,
           y: META.max_y - (sy - view.oy) / view.scale };
}

function pushHistory() {
  history.push(JSON.stringify(roads));
  if (history.length > 200) history.shift();
}
function undo() {
  if (!history.length) return;
  roads = JSON.parse(history.pop());
  if (active >= roads.length) active = Math.max(0, roads.length - 1);
  refresh();
}

function fit() {
  const w = cv.width, h = cv.height;
  const mapW = META.max_x - META.min_x, mapH = META.max_y - META.min_y;
  view.scale = Math.min(w / mapW, h / mapH) * 0.98;
  view.ox = (w - mapW * view.scale) / 2;
  view.oy = (h - mapH * view.scale) / 2;
}

function resize() {
  const main = document.getElementById('main');
  cv.width = main.clientWidth;
  cv.height = main.clientHeight;
  draw();
}

function roadLength(r) {
  let s = 0;
  for (let i = 1; i < r.points.length; i++) {
    const dx = r.points[i][0] - r.points[i-1][0];
    const dy = r.points[i][1] - r.points[i-1][1];
    s += Math.hypot(dx, dy);
  }
  return s;
}

function draw() {
  const { width: w, height: h } = cv;
  ctx.clearRect(0, 0, w, h);

  // 底图
  if (img.complete && img.naturalWidth) {
    const mapW = META.max_x - META.min_x, mapH = META.max_y - META.min_y;
    ctx.drawImage(img, view.ox, view.oy, mapW * view.scale, mapH * view.scale);
  }

  // 100 m 网格
  const step = view.scale > 1.2 ? 50 : 100;
  ctx.strokeStyle = 'rgba(255,0,0,0.18)';
  ctx.lineWidth = 1;
  ctx.fillStyle = 'rgba(180,0,0,0.75)';
  ctx.font = '10px ui-monospace, monospace';
  for (let x = Math.ceil(META.min_x / step) * step; x <= META.max_x; x += step) {
    const p = worldToScreen(x, META.max_y);
    ctx.beginPath(); ctx.moveTo(p.sx, 0); ctx.lineTo(p.sx, h); ctx.stroke();
    if (x % (step * 2) === 0) ctx.fillText('x=' + x, p.sx + 2, 12);
  }
  for (let y = Math.ceil(META.min_y / step) * step; y <= META.max_y; y += step) {
    const p = worldToScreen(META.min_x, y);
    ctx.beginPath(); ctx.moveTo(0, p.sy); ctx.lineTo(w, p.sy); ctx.stroke();
    if (y % (step * 2) === 0) ctx.fillText('y=' + y, 2, p.sy - 2);
  }

  // 道路
  roads.forEach((r, idx) => {
    if (!r.points.length) return;
    const pts = r.points.map(p => worldToScreen(p[0], p[1]));
    ctx.strokeStyle = 'rgba(255,255,255,0.85)';
    ctx.lineWidth = idx === active ? 9 : 7;
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(p.sx, p.sy) : ctx.moveTo(p.sx, p.sy));
    ctx.stroke();

    ctx.strokeStyle = r.color;
    ctx.lineWidth = idx === active ? 4 : 3;
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(p.sx, p.sy) : ctx.moveTo(p.sx, p.sy));
    ctx.stroke();

    pts.forEach((p, i) => {
      const isActive = idx === active;
      ctx.beginPath();
      ctx.arc(p.sx, p.sy, isActive ? 5 : 4, 0, Math.PI * 2);
      ctx.fillStyle = isActive ? '#fff' : r.color;
      ctx.fill();
      ctx.strokeStyle = r.color;
      ctx.lineWidth = 2;
      ctx.stroke();
    });
  });
}

function refresh() {
  const box = document.getElementById('roads');
  box.innerHTML = '';
  roads.forEach((r, i) => {
    const el = document.createElement('div');
    el.className = 'road' + (i === active ? ' active' : '');
    el.innerHTML = `<span class="dot" style="background:${r.color}"></span>
                    <span class="nm">${r.name}</span>
                    <span class="len">${r.points.length} 点 / ${roadLength(r).toFixed(0)} m</span>`;
    el.onclick = () => { active = i; refresh(); };
    box.appendChild(el);
  });
  draw();
  updateOut();
}

function updateOut() {
  const data = {
    version: 1,
    coordinate_system: 'model meters (x right, y up); CARLA negates y',
    roads: roads.map(r => ({ name: r.name, color: r.color, points: r.points })),
  };
  document.getElementById('out').value = JSON.stringify(data, null, 2);
}

function hitPoint(sx, sy) {
  for (let ri = 0; ri < roads.length; ri++) {
    const r = roads[ri];
    for (let i = 0; i < r.points.length; i++) {
      const p = worldToScreen(r.points[i][0], r.points[i][1]);
      if (Math.hypot(p.sx - sx, p.sy - sy) < 8) return { ri, i };
    }
  }
  return null;
}

cv.addEventListener('wheel', (e) => {
  e.preventDefault();
  const rect = cv.getBoundingClientRect();
  const mx = e.clientX - rect.left, my = e.clientY - rect.top;
  const before = screenToWorld(mx, my);
  view.scale *= e.deltaY < 0 ? 1.15 : 0.87;
  view.scale = Math.min(6, Math.max(0.05, view.scale));
  const after = screenToWorld(mx, my);
  view.ox += (after.x - before.x) * view.scale;
  view.oy -= (after.y - before.y) * view.scale;
  draw();
}, { passive: false });

cv.addEventListener('mousedown', (e) => {
  const rect = cv.getBoundingClientRect();
  const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
  const hit = hitPoint(sx, sy);
  if (hit) {
    pushHistory();
    active = hit.ri;
    drag = { kind: 'point', ri: hit.ri, i: hit.i };
    refresh();
  } else if (e.button === 0 && !e.shiftKey) {
    pushHistory();
    const wpos = screenToWorld(sx, sy);
    let x = wpos.x, y = wpos.y;
    if (document.getElementById('snap').checked) {
      const near = nearestPoint(x, y, 12 / view.scale);
      if (near) { x = near[0]; y = near[1]; }
    }
    if (!roads[active]) addRoad();
    roads[active].points.push([Math.round(x * 10) / 10, Math.round(y * 10) / 10]);
    refresh();
  } else {
    drag = { kind: 'pan', sx, sy, ox: view.ox, oy: view.oy };
  }
});

function nearestPoint(x, y, maxDist) {
  let best = null, bd = maxDist;
  for (const r of roads) {
    for (const p of r.points) {
      const d = Math.hypot(p[0] - x, p[1] - y);
      if (d < bd) { bd = d; best = p; }
    }
  }
  return best;
}

cv.addEventListener('mousemove', (e) => {
  const rect = cv.getBoundingClientRect();
  const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
  const wpos = screenToWorld(sx, sy);
  hud.textContent = `x = ${wpos.x.toFixed(1)} , y = ${wpos.y.toFixed(1)}`;

  if (!drag) return;
  if (drag.kind === 'point') {
    roads[drag.ri].points[drag.i] = [Math.round(wpos.x * 10) / 10, Math.round(wpos.y * 10) / 10];
    draw();
  } else if (drag.kind === 'pan') {
    view.ox = drag.ox + (sx - drag.sx);
    view.oy = drag.oy + (sy - drag.sy);
    draw();
  }
});

window.addEventListener('mouseup', () => {
  if (drag) { drag = null; refresh(); }
});

window.addEventListener('keydown', (e) => {
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); undo(); return; }
  if ((e.key === 'Delete' || e.key === 'Backspace') && drag && drag.kind === 'point') {
    pushHistory();
    roads[drag.ri].points.splice(drag.i, 1);
    drag = null;
    refresh();
  }
});

function addRoad() {
  pushHistory();
  const idx = roads.length;
  roads.push({ name: 'road_' + (idx + 1), color: COLORS[idx % COLORS.length], points: [] });
  active = idx;
  refresh();
}

function deleteRoad() {
  if (!roads.length) return;
  if (!confirm('删除道路 "' + roads[active].name + '" ?')) return;
  pushHistory();
  roads.splice(active, 1);
  active = Math.max(0, active - 1);
  refresh();
}

function clearCurrent() {
  if (!roads[active]) return;
  if (!confirm('清空 "' + roads[active].name + '" 的所有点？')) return;
  pushHistory();
  roads[active].points = [];
  refresh();
}

function download() {
  updateOut();
  const blob = new Blob([document.getElementById('out').value], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'manual_anchors.json';
  a.click();
  URL.revokeObjectURL(a.href);
}

async function copyJson() {
  updateOut();
  try {
    await navigator.clipboard.writeText(document.getElementById('out').value);
    statusEl.textContent = '已复制到剪贴板';
  } catch (err) {
    statusEl.textContent = '复制失败，请手动选中文本框复制';
  }
}

img.onload = () => { resize(); fit(); refresh(); };
img.src = IMG_SRC;
window.addEventListener('resize', resize);
resize();
fit();
refresh();
</script>
</body>
</html>
"""

html = (HTML
        .replace("__META__", json.dumps(meta))
        .replace("__SEED__", json.dumps(seed_roads, ensure_ascii=False))
        .replace("__IMG__", img_src))

OUT.write_text(html, encoding="utf-8")
print(f"editor -> {OUT} ({OUT.stat().st_size/1024/1024:.1f} MB)")
