"""BEV 六路相机实测探针：验证规格、采集质量与时间对齐。

它回答的是 12-01 阶段报告里「仿真／A」欠的那笔账：

- 按 ``bus_camera_specs()`` 在车上 spawn 六路 RGB 相机；
- 采 N 帧，检查图像尺寸、帧号连续性、图像时刻与仿真时刻是否对齐；
- 用车辆 transform 对比每路相机的实际朝向（yaw，以及车体水平时的 pitch/roll）；
- 测量采集帧率与回调延迟；
- 输出 JSON 报告，可另存每路首帧 PNG 供人眼核对。

``carla`` **不在顶层 import**：``--help`` 和纯函数部分不需要 CARLA。
真正连接 CARLA 发生在 ``main()`` 里，且失败会给出结构化 JSON，而不是裸栈。

用法::

    python scripts/verify_bev_rig.py --help
    python scripts/verify_bev_rig.py --frames 60 --json-out runs/bev_rig.json
    python scripts/verify_bev_rig.py --png-dir runs/bev_rig_png

注意：脚本默认让自车原地刹停再采集。测帧率和延迟时车动起来不会更准，
反而会引入运动模糊，让 PNG 难以核对画面朝向。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.config import (  # noqa: E402
    CARLA_HOST,
    CARLA_PORT,
    CARLA_TIMEOUT_S,
    FIXED_DELTA_S,
)
from campus_vla.sim.camera_specs import (  # noqa: E402
    BEV_CONTRACT_AVAILABLE,
    PROPOSED_VERSION,
    bus_camera_specs,
    specs_as_dicts,
    validate_specs,
)

#: 本脚本 spawn 的 actor 角色名，方便下一次运行前清理。
ROLE_BEV_CHECK = "bev_rig_check"

#: 判定朝向误差的默认容差（度）。相机是刚性附件，正常应远小于 1°。
DEFAULT_YAW_TOLERANCE_DEG = 1.0

#: 车体水平才检查 pitch/roll 的阈值（度）。车体有俯仰时，世界系角度
#: 不再等于「车体系安装角」，只有相对旋转才严格可比。
LEVEL_TOLERANCE_DEG = 3.0

#: 图像时刻与仿真时刻的最大允许偏差（秒）。
TIMESTAMP_TOLERANCE_S = 1e-3

#: 固定步长的一致性容差（相对误差）。同步模式应当基本精确。
SIM_FPS_TOLERANCE = 0.02

#: 安装位平移误差的提示阈值（米）。
TRANSLATION_WARN_M = 0.05


def yaw_error_deg(actual_deg: float, expected_deg: float) -> float:
    """两个 yaw 的最小夹角（0–180 度）。"""
    diff = (float(actual_deg) - float(expected_deg)) % 360.0
    return min(diff, 360.0 - diff)


def _dist3(a: Any, b: Any) -> float:
    return math.sqrt(
        (float(a.x) - float(b.x)) ** 2
        + (float(a.y) - float(b.y)) ** 2
        + (float(a.z) - float(b.z)) ** 2
    )


def bbox_clearance_m(bbox: Any, x_m: float, y_m: float, z_m: float) -> float:
    """安装点超出车辆包围盒多少米；在盒内返回 0。

    提案按 12 m 校巴推导，而 CARLA 0.9.16 没有校巴蓝图（最长的
    european_hgv 只有 7.94 m）。装到替身车上时这个值会 > 0，
    报告里要明确提示，不能让人误以为相机真的装在车头。
    """
    dx = max(abs(float(x_m) - float(bbox.location.x)) - float(bbox.extent.x), 0.0)
    dy = max(abs(float(y_m) - float(bbox.location.y)) - float(bbox.extent.y), 0.0)
    dz = max(abs(float(z_m) - float(bbox.location.z)) - float(bbox.extent.z), 0.0)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


class _Recorder:
    """一个相机的回调记录器。回调在 CARLA 的线程里跑，所以加锁。"""

    def __init__(self, spec: Any) -> None:
        self.spec = spec
        self._lock = threading.Lock()
        self.tick_started_at = 0.0
        #: 早于这个帧号的图像一律丢弃（静置阶段的回调可能晚到）。
        self.min_frame = 0
        self.count = 0
        self.frames: List[int] = []
        self.timestamps: List[float] = []
        self.wall_times: List[float] = []
        self.latencies_ms: List[float] = []
        self.shapes: set = set()
        self.first_image: Optional[np.ndarray] = None

    def arm(self, min_frame: int) -> None:
        """清空静置阶段的数据，只接收 min_frame 及之后的帧。"""
        with self._lock:
            self.min_frame = int(min_frame)
            self.count = 0
            self.frames = []
            self.timestamps = []
            self.wall_times = []
            self.latencies_ms = []
            self.shapes = set()
            self.first_image = None

    def on_image(self, carla: Any, image: Any) -> None:
        if int(image.frame) < self.min_frame:
            return
        now = time.perf_counter()
        image.convert(carla.ColorConverter.Raw)
        raw = np.frombuffer(image.raw_data, dtype=np.uint8)
        bgra = raw.reshape((int(image.height), int(image.width), 4))
        rgb = bgra[:, :, :3][:, :, ::-1].copy()
        latency_ms = (now - self.tick_started_at) * 1000.0
        with self._lock:
            self.count += 1
            self.frames.append(int(image.frame))
            ts = image.timestamp
            if hasattr(ts, "elapsed_seconds"):
                ts = ts.elapsed_seconds
            self.timestamps.append(float(ts))
            self.wall_times.append(now)
            self.latencies_ms.append(latency_ms)
            self.shapes.add((int(image.width), int(image.height)))
            if self.first_image is None:
                self.first_image = rgb


def _fps(times: Sequence[float]) -> Optional[float]:
    """由时间序列算平均帧率；少于两帧返回 None。"""
    if len(times) < 2:
        return None
    span = float(times[-1]) - float(times[0])
    if span <= 1e-9:
        return None
    return (len(times) - 1) / span


def _stats(values: Sequence[float]) -> Dict[str, float]:
    if not values:
        return {"count": 0}
    return {
        "count": len(values),
        "avg": sum(values) / len(values),
        "min": min(values),
        "max": max(values),
    }


def _camera_report(
    rec: _Recorder,
    spec: Any,
    requested: int,
    world_times: Dict[int, float],
    ego_transform: Any,
    camera_transform: Any,
    vehicle_bbox: Any,
    args: argparse.Namespace,
) -> Dict[str, Any]:
    """单路相机的采集/朝向/时间戳检查。纯数据，不依赖 carla 类型。"""
    frames = list(rec.frames[:requested])
    timestamps = list(rec.timestamps[:requested])
    wall_times = list(rec.wall_times[:requested])
    latencies = list(rec.latencies_ms[:requested])

    expected_shape = (int(spec.width), int(spec.height))
    unique_frames = len(set(frames))
    # 帧号应当逐帧 +1；丢帧在同步模式里说明渲染/回调掉队
    gaps = sum(
        1
        for index in range(1, len(frames))
        if frames[index] != frames[index - 1] + 1
    )
    frame_monotonic = all(
        frames[index] > frames[index - 1] for index in range(1, len(frames))
    )

    timestamp_errors: List[float] = []
    for frame, timestamp in zip(frames, timestamps):
        world_timestamp = world_times.get(frame)
        if world_timestamp is not None:
            timestamp_errors.append(abs(timestamp - world_timestamp))
    max_timestamp_error = max(timestamp_errors) if timestamp_errors else None
    timestamp_monotonic = all(
        timestamps[index] > timestamps[index - 1]
        for index in range(1, len(timestamps))
    )

    ego_rotation = ego_transform.rotation
    actual_rotation = camera_transform.rotation
    expected_yaw = float(ego_rotation.yaw) + float(spec.yaw_deg)
    yaw_error = yaw_error_deg(actual_rotation.yaw, expected_yaw)
    level = (
        abs(float(ego_rotation.roll)) <= LEVEL_TOLERANCE_DEG
        and abs(float(ego_rotation.pitch)) <= LEVEL_TOLERANCE_DEG
    )
    pitch_error = (
        abs(float(actual_rotation.pitch) - float(spec.pitch_deg)) if level else None
    )
    roll_error = (
        abs(float(actual_rotation.roll) - float(spec.roll_deg)) if level else None
    )

    # 平移检查只在车体水平时严格成立；不平则只报不判。
    expected_location = {
        "x": float(ego_transform.location.x)
        + math.cos(math.radians(float(ego_rotation.yaw))) * float(spec.x_m)
        - math.sin(math.radians(float(ego_rotation.yaw))) * float(spec.y_m),
        "y": float(ego_transform.location.y)
        + math.sin(math.radians(float(ego_rotation.yaw))) * float(spec.x_m)
        + math.cos(math.radians(float(ego_rotation.yaw))) * float(spec.y_m),
        "z": float(ego_transform.location.z) + float(spec.z_m),
    }

    class _Point:
        def __init__(self, values: Dict[str, float]) -> None:
            self.x = values["x"]
            self.y = values["y"]
            self.z = values["z"]

    translation_error = (
        _dist3(camera_transform.location, _Point(expected_location)) if level else None
    )

    image_std = (
        float(np.asarray(rec.first_image).std())
        if rec.first_image is not None
        else 0.0
    )

    clearance = bbox_clearance_m(vehicle_bbox, spec.x_m, spec.y_m, spec.z_m)
    mount_inside = clearance <= 1e-6

    shape_ok = rec.shapes == {expected_shape}
    count_ok = len(frames) >= requested and unique_frames == requested
    timestamp_ok = (
        max_timestamp_error is not None
        and max_timestamp_error <= TIMESTAMP_TOLERANCE_S
    )
    orientation_ok = yaw_error <= args.yaw_tolerance and (
        not level
        or (
            pitch_error is not None
            and pitch_error <= args.yaw_tolerance
            and roll_error is not None
            and roll_error <= args.yaw_tolerance
        )
    )
    failures = []
    warnings = []
    if not count_ok:
        failures.append("收帧不足或帧号重复：%d/%d" % (len(frames), requested))
    if not frame_monotonic or gaps:
        failures.append("帧号不连续：gaps=%d" % gaps)
    if not shape_ok:
        failures.append("图像尺寸与规格不符：%s != %s" % (sorted(rec.shapes), expected_shape))
    if not timestamp_ok:
        failures.append(
            "图像时刻与仿真时刻偏差过大：%s s"
            % ("None" if max_timestamp_error is None else "%.6f" % max_timestamp_error)
        )
    if not orientation_ok:
        failures.append(
            "朝向与规格不符：yaw_error=%.3f° pitch_error=%s roll_error=%s"
            % (
                yaw_error,
                "n/a" if pitch_error is None else "%.3f°" % pitch_error,
                "n/a" if roll_error is None else "%.3f°" % roll_error,
            )
        )
    if image_std <= 1e-6:
        failures.append("首帧图像全黑或不可用：std=%s" % image_std)
    if translation_error is not None and translation_error > TRANSLATION_WARN_M:
        warnings.append("安装位平移误差 %.3f m（可能是车体不平或附件偏移）" % translation_error)
    if not level:
        warnings.append("车体 roll/pitch 超过 %.0f°，跳过 pitch/roll/平移检查" % LEVEL_TOLERANCE_DEG)
    if not mount_inside:
        warnings.append(
            "安装点超出当前车辆包围盒 %.2f m（提案按 12 m 校巴，CARLA 替身可能更短）"
            % clearance
        )

    return {
        "camera_id": spec.camera_id,
        "mount_role": spec.mount_role,
        "spec": spec.as_dict(),
        "ok": not failures,
        "failures": failures,
        "warnings": warnings,
        "images": {
            "requested": requested,
            "received": len(frames),
            "unique_frames": unique_frames,
            "shapes": sorted(rec.shapes),
            "frame_gaps": gaps,
            "first_frame": frames[0] if frames else None,
            "last_frame": frames[-1] if frames else None,
            "first_image_std": image_std,
        },
        "timing": {
            "sim_fps": _fps(timestamps),
            "wall_fps": _fps(wall_times),
            "latency_ms": _stats(latencies),
            "max_timestamp_error_s": max_timestamp_error,
            "timestamp_monotonic": timestamp_monotonic,
        },
        "orientation": {
            "expected_yaw_deg": expected_yaw,
            "actual_yaw_deg": float(actual_rotation.yaw),
            "yaw_error_deg": yaw_error,
            "actual_pitch_deg": float(actual_rotation.pitch),
            "expected_pitch_deg": float(spec.pitch_deg),
            "pitch_error_deg": pitch_error,
            "actual_roll_deg": float(actual_rotation.roll),
            "expected_roll_deg": float(spec.roll_deg),
            "roll_error_deg": roll_error,
            "ego_roll_deg": float(ego_rotation.roll),
            "ego_pitch_deg": float(ego_rotation.pitch),
            "ego_yaw_deg": float(ego_rotation.yaw),
            "translation_error_m": translation_error,
        },
        "mount_fit": {
            "inside_vehicle_bbox": mount_inside,
            "outside_by_m": clearance,
            "vehicle_bbox_extent_m": [
                float(vehicle_bbox.extent.x),
                float(vehicle_bbox.extent.y),
                float(vehicle_bbox.extent.z),
            ],
        },
    }


def _pick_vehicle_blueprint(bps: Any) -> Any:
    """挑一个最像校巴的车辆蓝图（与 world.py 的策略一致）。"""
    for pattern in (
        "vehicle.*bus*",
        "vehicle.*european_hgv*",
        "vehicle.*fusorosa*",
        "vehicle.*",
    ):
        found = bps.filter(pattern)
        if found:
            return found[0]
    raise RuntimeError("蓝图库里没有可用车辆，检查 CARLA 是否启动完成")


def _spawn_vehicle(world: Any, blueprints: Any, blueprint_id: Optional[str]) -> Any:
    bps = blueprints
    bp = bps.find(blueprint_id) if blueprint_id else _pick_vehicle_blueprint(bps)
    bp.set_attribute("role_name", ROLE_BEV_CHECK)
    points = world.get_map().get_spawn_points()
    if not points:
        raise RuntimeError("地图没有可用出生点")
    last_error: Optional[Exception] = None
    for point in points[:10]:
        try:
            return world.spawn_actor(bp, point)
        except RuntimeError as exc:  # 出生点被占
            last_error = exc
            continue
    raise RuntimeError("十个出生点都 spawn 失败：%s" % last_error)


def _save_pngs(png_dir: Path, reports: Dict[str, _Recorder]) -> Tuple[List[str], List[str]]:
    """保存每路首帧 PNG。返回 (已写路径, 警告)。"""
    try:
        from PIL import Image  # 延迟 import：--help 和纯检查不需要 Pillow
        image_cls = Image
    except ImportError:
        image_cls = None
    png_dir.mkdir(parents=True, exist_ok=True)
    saved: List[str] = []
    warnings: List[str] = []
    for camera_id, rec in reports.items():
        if rec.first_image is None:
            warnings.append("%s 没有可保存的图像" % camera_id)
            continue
        path = png_dir / ("%s.png" % camera_id)
        if image_cls is None:
            warnings.append("未安装 Pillow，跳过 PNG 输出")
            break
        image_cls.fromarray(np.asarray(rec.first_image)).save(str(path))
        saved.append(str(path))
    return saved, warnings


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="BEV 六路相机实测探针（提案规格 → 采集质量 / 朝向 / FPS / 延迟）",
    )
    parser.add_argument("--host", default=CARLA_HOST, help="CARLA 服务端地址")
    parser.add_argument("--port", type=int, default=CARLA_PORT, help="CARLA 服务端端口")
    parser.add_argument(
        "--timeout", type=float, default=CARLA_TIMEOUT_S, help="CARLA 连接超时（秒）"
    )
    parser.add_argument("--frames", type=int, default=30, help="每路采集帧数")
    parser.add_argument(
        "--dt", type=float, default=FIXED_DELTA_S, help="同步模式固定步长（秒）"
    )
    parser.add_argument("--blueprint", default=None, help="自车蓝图 id（默认自动挑校巴替身）")
    parser.add_argument(
        "--yaw-tolerance",
        type=float,
        default=DEFAULT_YAW_TOLERANCE_DEG,
        help="朝向/俯仰允许误差（度）",
    )
    parser.add_argument("--json-out", default=None, help="报告 JSON 输出路径")
    parser.add_argument("--png-dir", default=None, help="每路首帧 PNG 输出目录")
    parser.add_argument(
        "--keep-actors", action="store_true", help="结束后不销毁自车与相机（调试用）"
    )
    parser.add_argument(
        "--debug", action="store_true", help="出错时抛异常而不是输出 JSON"
    )
    return parser


def run(args: argparse.Namespace) -> Tuple[Dict[str, Any], Dict[str, _Recorder]]:
    """连接 CARLA 采集一轮；返回 (报告, 记录器)。异常由 main() 兜底。"""
    import carla  # 延迟导入，见模块 docstring

    specs = validate_specs(bus_camera_specs())

    client = carla.Client(args.host, args.port)
    client.set_timeout(float(args.timeout))
    world = client.get_world()
    original_settings = world.get_settings()

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = float(args.dt)
    settings.no_rendering_mode = False
    world.apply_settings(settings)

    vehicle = None
    cameras: List[Any] = []
    recorders: Dict[str, _Recorder] = {spec.camera_id: _Recorder(spec) for spec in specs}
    world_times: Dict[int, float] = {}
    started_at = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    started = time.perf_counter()

    try:
        blueprints = world.get_blueprint_library()
        vehicle = _spawn_vehicle(world, blueprints, args.blueprint)
        vehicle.set_autopilot(False)

        for spec in specs:
            bp = blueprints.find("sensor.camera.rgb")
            bp.set_attribute("image_size_x", str(int(spec.width)))
            bp.set_attribute("image_size_y", str(int(spec.height)))
            bp.set_attribute("fov", str(float(spec.fov_deg)))
            bp.set_attribute("sensor_tick", "0.0")
            transform = carla.Transform(
                carla.Location(x=float(spec.x_m), y=float(spec.y_m), z=float(spec.z_m)),
                carla.Rotation(
                    roll=float(spec.roll_deg),
                    pitch=float(spec.pitch_deg),
                    yaw=float(spec.yaw_deg),
                ),
            )
            camera = world.spawn_actor(bp, transform, attach_to=vehicle)
            recorder = recorders[spec.camera_id]
            camera.listen(lambda image, r=recorder: r.on_image(carla, image))
            cameras.append(camera)

        # 先静置几帧：车刚生成时可能在下落/悬挂回弹，图像会抖。
        for _ in range(5):
            vehicle.apply_control(carla.VehicleControl(brake=1.0))
            world.tick()
        time.sleep(0.1)  # 让静置阶段的回调落地
        start_frame = int(world.get_snapshot().frame)
        for recorder in recorders.values():
            recorder.arm(start_frame + 1)

        requested = max(int(args.frames), 1)
        max_ticks = max(requested * 3, requested + 10)
        ticks = 0
        while ticks < max_ticks:
            tick_started_at = time.perf_counter()
            for recorder in recorders.values():
                recorder.tick_started_at = tick_started_at
            vehicle.apply_control(carla.VehicleControl(brake=1.0))
            world.tick()
            ticks += 1
            snapshot = world.get_snapshot()
            world_times[int(snapshot.frame)] = float(snapshot.timestamp.elapsed_seconds)
            if ticks >= requested and all(
                recorder.count >= requested for recorder in recorders.values()
            ):
                break

        finished = time.perf_counter()
        ego_transform = vehicle.get_transform()
        vehicle_bbox = vehicle.bounding_box
        camera_transforms = {
            spec.camera_id: cameras[index].get_transform()
            for index, spec in enumerate(specs)
        }

        camera_reports = {}
        failures: List[str] = []
        warnings: List[str] = []
        for spec in specs:
            report = _camera_report(
                recorders[spec.camera_id],
                spec,
                requested,
                world_times,
                ego_transform,
                camera_transforms[spec.camera_id],
                vehicle_bbox,
                args,
            )
            camera_reports[spec.camera_id] = report
            failures.extend("%s: %s" % (spec.camera_id, item) for item in report["failures"])
            warnings.extend("%s: %s" % (spec.camera_id, item) for item in report["warnings"])

        # 六路必须来自同一批 tick：帧号集合应一致。
        frame_sets = {
            spec.camera_id: frozenset(
                recorders[spec.camera_id].frames[:requested]
            )
            for spec in specs
        }
        frame_sets_identical = len(set(frame_sets.values())) == 1
        if not frame_sets_identical:
            failures.append("六路帧号集合不一致（存在相机掉帧）")

        latencies = [
            latency
            for recorder in recorders.values()
            for latency in recorder.latencies_ms[:requested]
        ]
        wall_fps_values = [
            report["timing"]["wall_fps"]
            for report in camera_reports.values()
            if report["timing"]["wall_fps"] is not None
        ]
        sim_fps_values = [
            report["timing"]["sim_fps"]
            for report in camera_reports.values()
            if report["timing"]["sim_fps"] is not None
        ]
        expected_fps = 1.0 / float(args.dt) if args.dt > 0 else None
        sim_fps_ok = all(
            expected_fps is not None
            and abs(fps - expected_fps) <= SIM_FPS_TOLERANCE * expected_fps
            for fps in sim_fps_values
        )
        if not sim_fps_ok:
            failures.append(
                "仿真帧率与固定步长不符：期望 %.3f FPS" % (expected_fps or 0.0)
            )

        png_paths: List[str] = []
        if args.png_dir:
            png_paths, png_warnings = _save_pngs(Path(args.png_dir), recorders)
            warnings.extend(png_warnings)

        report = {
            "ok": not failures,
            "config_version": specs[0].config_version if specs else PROPOSED_VERSION,
            "bev_contract_available": BEV_CONTRACT_AVAILABLE,
            "started_at": started_at,
            "host": args.host,
            "port": int(args.port),
            "requested_frames": requested,
            "ticks": ticks,
            "fixed_delta_seconds": float(args.dt),
            "wall_duration_s": finished - started,
            "sim_duration_s": (
                world_times[max(world_times)] - world_times[min(world_times)]
                if len(world_times) >= 2
                else 0.0
            ),
            "expected_sim_fps": expected_fps,
            "sim_fps": _stats([fps for fps in sim_fps_values]),
            "wall_fps": _stats([fps for fps in wall_fps_values]),
            "latency_ms": _stats(latencies),
            "ego_pose": {
                "x": float(ego_transform.location.x),
                "y": float(ego_transform.location.y),
                "z": float(ego_transform.location.z),
                "roll_deg": float(ego_transform.rotation.roll),
                "pitch_deg": float(ego_transform.rotation.pitch),
                "yaw_deg": float(ego_transform.rotation.yaw),
            },
            "specs": specs_as_dicts(specs),
            "cameras": camera_reports,
            "checks": {
                "all_cameras_complete": all(
                    report["images"]["received"] >= requested
                    for report in camera_reports.values()
                ),
                "frame_sets_identical": frame_sets_identical,
                "sim_fps_within_tolerance": sim_fps_ok,
            },
            "failures": failures,
            "warnings": warnings,
            "pngs": png_paths,
        }
        return report, recorders
    finally:
        if not args.keep_actors:
            for camera in cameras:
                try:
                    camera.stop()
                    camera.destroy()
                except RuntimeError:
                    pass
            if vehicle is not None:
                try:
                    vehicle.destroy()
                except RuntimeError:
                    pass
        try:
            world.apply_settings(original_settings)
        except RuntimeError:
            pass


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if args.frames < 1:
        parser.error("--frames 必须 >= 1")
    if args.dt <= 0:
        parser.error("--dt 必须为正数")

    try:
        report, _recorders = run(args)
    except Exception as exc:  # noqa: BLE001 - 需要把失败也变成 JSON
        if args.debug:
            raise
        report = {
            "ok": False,
            "error": "%s: %s" % (type(exc).__name__, exc),
            "host": args.host,
            "port": int(args.port),
            "config_version": PROPOSED_VERSION,
        }
        text = json.dumps(report, ensure_ascii=False, indent=2)
        print(text)
        if args.json_out:
            Path(args.json_out).parent.mkdir(parents=True, exist_ok=True)
            Path(args.json_out).write_text(text + "\n", encoding="utf-8")
        return 2

    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if args.json_out:
        output = Path(args.json_out)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(text + "\n", encoding="utf-8")
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
