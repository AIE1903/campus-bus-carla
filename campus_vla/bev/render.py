"""无额外绘图依赖的 BEV SVG 展示；结构化结果仍是验收依据。"""

from __future__ import annotations

import html
import math
import time
from pathlib import Path
from typing import Sequence, Tuple

from .contracts import CameraSpec
from .fusion import BevResult


def _svg_point(x_m: float, y_m: float, center: float, scale: float) -> Tuple[float, float]:
    return center + y_m * scale, center - x_m * scale


def bev_svg(
    result: BevResult,
    specs: Sequence[CameraSpec],
    view_range_m: float = 20.0,
    size_px: int = 800,
) -> str:
    if view_range_m <= 0.0 or size_px < 200:
        raise ValueError("展示范围必须为正数，画布至少 200 px")
    center = size_px / 2.0
    scale = (size_px - 80.0) / (2.0 * view_range_m)
    elements = [
        '<rect width="100%" height="100%" fill="#111827"/>',
        '<circle cx="%g" cy="%g" r="%g" fill="none" stroke="#374151"/>' % (
            center,
            center,
            view_range_m * scale,
        ),
        '<line x1="%g" y1="40" x2="%g" y2="%g" stroke="#374151"/>' % (
            center,
            center,
            size_px - 40,
        ),
        '<line x1="40" y1="%g" x2="%g" y2="%g" stroke="#374151"/>' % (
            center,
            size_px - 40,
            center,
        ),
    ]
    elements.extend([
        '<text x="%g" y="52" fill="#94a3b8" font-size="13">+x front</text>' % (center - 28),
        '<text x="%g" y="%g" fill="#94a3b8" font-size="13">+y right</text>' % (
            size_px - 86,
            center - 10,
        ),
    ])
    for index, spec in enumerate(specs):
        start_x, start_y = _svg_point(spec.x_m, spec.y_m, center, scale)
        for angle in (spec.yaw_deg - spec.fov_deg / 2.0, spec.yaw_deg + spec.fov_deg / 2.0):
            radians = math.radians(angle)
            end_x, end_y = _svg_point(
                spec.x_m + view_range_m * math.cos(radians),
                spec.y_m + view_range_m * math.sin(radians),
                center,
                scale,
            )
            elements.append(
                '<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="#475569" stroke-dasharray="5 5"/>'
                % (start_x, start_y, end_x, end_y)
            )
        elements.append('<circle cx="%g" cy="%g" r="4" fill="#93c5fd"/>' % (start_x, start_y))
        elements.append(
            '<text x="%g" y="%g" fill="#bfdbfe" font-size="12">%s | yaw %g°</text>'
            % (
                size_px - 210,
                28 + index * 18,
                html.escape(spec.camera_id),
                spec.yaw_deg,
            )
        )

    ego = [
        _svg_point(2.5, 0.0, center, scale),
        _svg_point(-2.0, -1.0, center, scale),
        _svg_point(-2.0, 1.0, center, scale),
    ]
    elements.append(
        '<polygon points="%s" fill="#f8fafc"/>'
        % " ".join("%g,%g" % point for point in ego)
    )
    colors = ("#f97316", "#22c55e", "#e879f9", "#facc15", "#38bdf8")
    for index, item in enumerate(result.objects):
        x, y = _svg_point(item.bev_x_m, item.bev_y_m, center, scale)
        color = colors[index % len(colors)]
        elements.append('<circle cx="%g" cy="%g" r="7" fill="%s"/>' % (x, y, color))
        label = "%s [%s]" % (item.class_name, ",".join(item.source_camera_ids))
        elements.append(
            '<text x="%g" y="%g" fill="#f8fafc" font-size="13">%s</text>'
            % (x + 10, y - 10, html.escape(label))
        )
    status_color = "#22c55e" if result.complete else "#f87171"
    elements.append(
        '<text x="20" y="28" fill="%s" font-size="16">%s | frame %d | objects %d</text>'
        % (status_color, result.status, result.sensor_frame, len(result.objects))
    )
    return (
        '<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">'
        % (size_px, size_px, size_px, size_px)
        + "".join(elements)
        + "</svg>"
    )


def write_bev_svg(
    result: BevResult,
    specs: Sequence[CameraSpec],
    path: Path,
    view_range_m: float = 20.0,
) -> float:
    started = time.perf_counter()
    output = bev_svg(result, specs, view_range_m=view_range_m)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(output, encoding="utf-8")
    return (time.perf_counter() - started) * 1000.0
