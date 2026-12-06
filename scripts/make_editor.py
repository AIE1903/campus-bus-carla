"""生成极简版车道图点选编辑器：干净底图 + 点击连线 + 导出 JSON。"""

import json
from pathlib import Path

REVIEW = Path(r"D:\projects\campus-bus-carla\maps\review")
META = json.loads((REVIEW / "base_meta.json").read_text(encoding="utf-8"))
OUT = REVIEW / "editor.html"

HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>在图上画路线</title>
<style>
  * { box-sizing: border-box; }
  body { margin: 0; font: 13px/1.5 system-ui, "Microsoft YaHei", sans-serif; background: #f2f3f5; }
  #bar { padding: 10px 14px; background: #fff; border-bottom: 1px solid #ddd; position: sticky; top: 0; z-index: 5; }
  h1 { margin: 0 0 4px; font-size: 16px; }
  .hint { color: #666; font-size: 12.5px; }
  button { font: inherit; padding: 4px 10px; margin-right: 6px; border: 1px solid #bbb; background: #fff;
           border-radius: 4px; cursor: pointer; }
  button:hover { background: #eef3ff; }
  button.main { background: #1a73e8; border-color: #1a73e8; color: #fff; }
  #wrap { position: relative; overflow: auto; background: #e9eaee; }
  #stage { position: relative; transform-origin: 0 0; }
  canvas { display: block; cursor: crosshair; }
  #hud { position: fixed; right: 12px; bottom: 12px; background: rgba(255,255,255,.94);
         border: 1px solid #ccc; border-radius: 5px; padding: 5px 10px; font-size: 12px; }
  #status { position: fixed; left: 12px; bottom: 12px; background: rgba(255,255,255,.94);
            border: 1px solid #ccc; border-radius: 5px; padding: 5px 10px; font-size: 12px; }
</style>
</head>
<body>
<div id="bar">
  <h1>在图上点几下，画出校巴路线</h1>
  <div class="hint">
    左键点击 <b>沿路面</b> 依次加点（浅灰带子 = 路）；拖点可微调；Delete 删点；滚轮缩放，拖空白处平移。
  </div>
  <div style="margin-top:8px">
    <button class="main" onclick="downloadJson()">下载 JSON</button>
    <button onclick="copyJson()">复制 JSON</button>
    <button onclick="undo()">撤销</button>
    <button onclick="newRoad()">新的一条路</button>
    <button onclick="clearAll()">全部清空</button>
    <span id="count" class="hint"></span>
  </div>
</div>

<div id="wrap"><div id="stage"><canvas id="cv"></canvas></div></div>
<div id="hud">x = — , y = —</div>
<div id="status">就绪</div>

<script>
const META = __META__;
const IMG = "__IMG__";
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const wrap = document.getElementById('wrap');
const hud = document.getElementById('hud');
const statusEl = document.getElementById('status');

const W = META.res_x, H = META.res_y;
cv.width = W; cv.height = H;

let roads = [{ name: 'route', points: [] }];
let active = 0;
let zoom = 1, panX = 0, panY = 0;
let drag = null;
const history = [];

const img = new Image();

function w2p(x, y) {
  return [(x - META.min_x) / (META.max_x - META.min_x) * W,
          (META.max_y - y) / (META.max_y - META.min_y) * H];
}
function p2w(px, py) {
  return [px / W * (META.max_x - META.min_x) + META.min_x,
          META.max_y - py / H * (META.max_y - META.min_y)];
}
function applyZoom() {
  document.getElementById('stage').style.transform = `translate(${panX}px, ${panY}px) scale(${zoom})`;
}
function canvasPos(e) {
  const r = cv.getBoundingClientRect();
  return [(e.clientX - r.left) / zoom, (e.clientY - r.top) / zoom];
}

function draw() {
  ctx.clearRect(0, 0, W, H);
  if (img.complete) ctx.drawImage(img, 0, 0, W, H);

  roads.forEach((r, ri) => {
    if (!r.points.length) return;
    const pts = r.points.map(p => w2p(p[0], p[1]));
    ctx.strokeStyle = 'rgba(255,255,255,.85)';
    ctx.lineWidth = 7;
    ctx.beginPath(); pts.forEach((p, i) => i ? ctx.lineTo(...p) : ctx.moveTo(...p)); ctx.stroke();
    ctx.strokeStyle = ri === active ? '#e91e63' : '#00b8d4';
    ctx.lineWidth = 4;
    ctx.beginPath(); pts.forEach((p, i) => i ? ctx.lineTo(...p) : ctx.moveTo(...p)); ctx.stroke();
    pts.forEach(p => {
      ctx.beginPath(); ctx.arc(p[0], p[1], 5, 0, Math.PI * 2);
      ctx.fillStyle = '#fff'; ctx.fill();
      ctx.strokeStyle = ri === active ? '#e91e63' : '#00b8d4'; ctx.lineWidth = 2; ctx.stroke();
    });
  });
  document.getElementById('count').textContent =
    `当前道路 ${roads[active].points.length} 个点`;
}

function hit(px, py) {
  for (let ri = 0; ri < roads.length; ri++) {
    for (let i = 0; i < roads[ri].points.length; i++) {
      const p = w2p(roads[ri].points[i][0], roads[ri].points[i][1]);
      if (Math.hypot(p[0] - px, p[1] - py) < 9) return { ri, i };
    }
  }
  return null;
}

cv.addEventListener('mousedown', e => {
  const [px, py] = canvasPos(e);
  const h = hit(px, py);
  if (h) {
    history.push(JSON.stringify(roads));
    active = h.ri;
    drag = { kind: 'point', ri: h.ri, i: h.i };
  } else if (e.button === 0) {
    history.push(JSON.stringify(roads));
    const [x, y] = p2w(px, py);
    roads[active].points.push([Math.round(x), Math.round(y)]);
  } else {
    drag = { kind: 'pan', x: e.clientX, y: e.clientY, px: panX, py: panY };
  }
  draw();
});

cv.addEventListener('mousemove', e => {
  const [px, py] = canvasPos(e);
  const [wx, wy] = p2w(px, py);
  hud.textContent = `x = ${wx.toFixed(0)} , y = ${wy.toFixed(0)}`;
  if (!drag) return;
  if (drag.kind === 'point') {
    roads[drag.ri].points[drag.i] = [Math.round(wx), Math.round(wy)];
    draw();
  } else if (drag.kind === 'pan') {
    panX = drag.px + (e.clientX - drag.x);
    panY = drag.py + (e.clientY - drag.y);
    applyZoom();
  }
});

window.addEventListener('mouseup', () => { drag = null; draw(); });

window.addEventListener('keydown', e => {
  if ((e.key === 'Delete' || e.key === 'Backspace') && drag && drag.kind === 'point') {
    history.push(JSON.stringify(roads));
    roads[drag.ri].points.splice(drag.i, 1);
    drag = null; draw();
  }
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); undo(); }
});

wrap.addEventListener('wheel', e => {
  e.preventDefault();
  const rect = wrap.getBoundingClientRect();
  const mx = e.clientX - rect.left + wrap.scrollLeft;
  const my = e.clientY - rect.top + wrap.scrollTop;
  const factor = e.deltaY < 0 ? 1.15 : 0.87;
  zoom = Math.min(6, Math.max(0.3, zoom * factor));
  panX = mx - (mx - panX) * (zoom / (zoom / factor));
  applyZoom();
}, { passive: false });

function undo() {
  if (!history.length) return;
  roads = JSON.parse(history.pop());
  if (active >= roads.length) active = 0;
  draw();
}
function newRoad() {
  history.push(JSON.stringify(roads));
  roads.push({ name: 'route_' + (roads.length + 1), points: [] });
  active = roads.length - 1;
  draw();
}
function clearAll() {
  if (!confirm('清空所有点？')) return;
  history.push(JSON.stringify(roads));
  roads = [{ name: 'route', points: [] }];
  active = 0; draw();
}

function payload() {
  return JSON.stringify({
    version: 1,
    source: 'web editor',
    coordinate_system: 'model meters (x right, y up); CARLA negates y',
    roads: roads.filter(r => r.points.length >= 2)
  }, null, 1);
}

function downloadJson() {
  const blob = new Blob([payload()], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'manual_anchors.json';
  a.click();
  statusEl.textContent = '已下载，放进 maps\\review\\ 即可';
}
async function copyJson() {
  try { await navigator.clipboard.writeText(payload()); statusEl.textContent = '已复制，可以直接发我'; }
  catch { statusEl.textContent = '复制失败'; }
}

img.onload = () => { draw(); };
img.src = IMG;
</script>
</body>
</html>
"""

html = (HTML.replace("__META__", json.dumps(META))
            .replace("__IMG__", "base_map.png"))
OUT.write_text(html, encoding="utf-8")
print(f"editor -> {OUT} ({OUT.stat().st_size/1024:.0f} KB)")
