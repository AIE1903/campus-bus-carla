"""校园验收层：启动闸门、运行断言、必需计划、源码冻结与证据打包（全部离线）。"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.evidence import pack_evidence  # noqa: E402
from campus_vla.mission import campus_accept, campus_preflight  # noqa: E402
from campus_vla.mission.planner import JsonMissionPlanner  # noqa: E402
from campus_vla.mission.runner import run_mission_session  # noqa: E402
from campus_vla.recorder import Recorder  # noqa: E402
from campus_vla.source_freeze import (  # noqa: E402
    build_manifest,
    format_report,
    load_manifest,
    verify_snapshot,
    write_manifest,
)
from campus_vla.vla.base import Action  # noqa: E402

MAP_NAME = "/Game/undergarden/Maps/undergarden_real/undergarden_real"
STATIONS = ["sports-field", "road-12-mid"]
ROUTE_ID = "undergarden_adjusted_v1"

PLAN = {
    "version": 1,
    "skills": [
        {"name": "stop_at_station", "station_id": "sports-field", "dwell_s": 5.0, "stop_radius_m": 5.0},
        {"name": "stop_at_station", "station_id": "road-12-mid", "dwell_s": 5.0, "stop_radius_m": 5.0},
    ],
}


# ---------------------------------------------------------------- 夹具


def _meta(**overrides):
    meta = {
        "map": MAP_NAME,
        "vehicle_dynamics_blueprint": "vehicle.aie1903.campusbus",
        "planner_type": "qwen",
        "realtime_vlm": True,
        "mission_file": None,
        "route_library": {
            "library_version": "undergarden-routes-v1",
            "routes": {
                ROUTE_ID: {
                    "route_id": ROUTE_ID,
                    "version": "2026-12-04-v1",
                    "source": "undergarden_real OpenDRIVE + GlobalRoutePlanner 2.0 m",
                    "length_m": 620.0,
                }
            },
        },
        "route_files": {
            "routes": {"path": "undergarden_routes.json", "sha256": "a" * 64},
            "stations": {"path": "undergarden_stations.json", "sha256": "b" * 64},
        },
        "station_library": {
            "require_verified": True,
            "routes_library_version": "undergarden-routes-v1",
            "stations": {
                "sports-field": {"route_id": ROUTE_ID, "verified": True},
                "road-12-mid": {"route_id": ROUTE_ID, "verified": True},
            },
        },
        "executed_route_ids": [ROUTE_ID],
        "executed_station_ids": list(STATIONS),
    }
    meta.update(overrides)
    return meta


def _summary(**overrides):
    mission = {
        "raw_text": json.dumps(PLAN, ensure_ascii=False),
        "plan_error": None,
        "validated_plan": {"plan": PLAN},
        "executed_plan": {"plan": PLAN},
        "image_file": "mission_images/m-preplan.png",
        "final_state": "SUCCEEDED",
        "stop_reason": "goal_reached",
        "mission_succeeded": True,
        "collision": False,
        "route_history": [
            {"target": "station:sports-field", "leg_index": 0},
            {"target": "station:road-12-mid", "leg_index": 1},
        ],
    }
    mission.update(overrides.pop("mission", {}))
    summary = {
        "mission": mission,
        "image_writer": {"submitted": 40, "written": 40, "dropped": 0, "errors": []},
        "protection_frames": 0,
        "supervisor_frames": 0,
        "supervisor_discards": 0,
        "inference_timeouts": 0,
        "late_results_discarded": 0,
        "watchdog_frames": 0,
        "stale_results": 0,
        "stale_action_expiries": 0,
        "adapter_errors": 0,
    }
    summary.update(overrides)
    return summary


def _frames(dwell_a=5.0, dwell_b=5.0, restart_speed=2.0, collision=False):
    """两站时间线：leg0 行驶→dwelling→leg1 再起步→dwelling。"""
    out = []
    t = 0.0
    dt = 0.05

    def push(leg, station, state, speed, goal, dwell_left=0.0):
        nonlocal t
        out.append({
            "frame_timestamp": round(t, 6),
            "truth_speed_mps": speed,
            "truth_collision": collision,
            "route_state": state,
            "route_leg_index": leg,
            "skill_station_id": station,
            "goal_distance_m": goal,
            "route_dwell_left_s": dwell_left,
        })
        t += dt

    for _ in range(20):
        push(0, "sports-field", "driving", 3.0, 30.0)
    steps = int(round(dwell_a / dt))
    for index in range(steps):
        push(0, "sports-field", "dwelling", 0.0, 1.2, max(0.0, dwell_a - index * dt))
    for _ in range(10):
        push(1, "road-12-mid", "driving", restart_speed, 40.0)
    steps = int(round(dwell_b / dt))
    for index in range(steps):
        push(1, "road-12-mid", "dwelling", 0.0, 1.0, max(0.0, dwell_b - index * dt))
    return out


def _events():
    return [
        {"event": "plan_submitted"},
        {"event": "plan_latched", "skills": PLAN["skills"]},
        {"event": "state_transition", "to_state": "SUCCEEDED"},
        {"event": "summary"},
    ]


def _artifacts(frames):
    return {
        "meta.json": True,
        "summary.json": True,
        "frames.jsonl": True,
        "missions.jsonl": True,
        "frames_lines": len(frames),
        "missions_lines": 4,
    }


def _expected(**overrides):
    expected = {
        "plan": PLAN,
        "station_order": list(STATIONS),
        "route_id": ROUTE_ID,
        "min_restarts": 1,
        "dwell_s": 5.0,
        "stop_reason": "goal_reached",
        "allow_protection": [],
        "require_images": True,
        "require_plan_image": True,
    }
    expected.update(overrides)
    return expected


def _checks(**overrides):
    frames = overrides.pop("frames", None) or _frames()
    return campus_accept.check_run(
        meta=overrides.pop("meta", None) or _meta(),
        summary=overrides.pop("summary", None) or _summary(),
        expected=overrides.pop("expected", None) or _expected(),
        frames=frames,
        mission_events=overrides.pop("mission_events", None) or _events(),
        artifacts=overrides.pop("artifacts", None) or _artifacts(frames),
    )


def _failed_names(checks):
    return {item["name"] for item in checks if not item["ok"]}


# ---------------------------------------------------------------- 启动闸门


def test_launch_gate_accepts_real_campus_facts():
    facts = campus_accept.LaunchFacts(
        map_name=MAP_NAME,
        ego_blueprint="vehicle.aie1903.campusbus",
        planner_type="qwen",
        realtime_vlm=True,
        routes_file="r.json",
        stations_file="s.json",
    )
    assert campus_accept.check_launch(facts) == []
    campus_accept.require_launch(facts)


@pytest.mark.parametrize(
    "overrides, needle",
    [
        ({"map_name": "/Game/Carla/Maps/Town10HD_Opt"}, "地图"),
        ({"ego_blueprint": "vehicle.carlamotors.firetruck"}, "车辆蓝图"),
        ({"planner_type": "json"}, "规划器"),
        ({"realtime_vlm": False}, "realtime_vlm"),
        ({"mission_file": "missions/go_forward_100.json"}, "--mission-file"),
        ({"stations_file": None}, "路线／站点库"),
    ],
)
def test_launch_gate_rejects_each_missing_precondition(overrides, needle):
    base = dict(
        map_name=MAP_NAME,
        ego_blueprint="vehicle.aie1903.campusbus",
        planner_type="qwen",
        realtime_vlm=True,
        routes_file="r.json",
        stations_file="s.json",
    )
    base.update(overrides)
    failures = campus_accept.check_launch(campus_accept.LaunchFacts(**base))
    assert failures
    assert any(needle in item for item in failures)
    with pytest.raises(campus_accept.CampusGateError):
        campus_accept.require_launch(campus_accept.LaunchFacts(**base))


# ---------------------------------------------------------------- 计划比对


def test_plan_signature_ignores_default_parameters_but_keeps_order():
    with_defaults = {
        "skills": [
            {"name": "stop_at_station", "station_id": "sports-field"},
            {"name": "stop_at_station", "station_id": "road-12-mid", "dwell_s": 9.0},
        ]
    }
    explicit = {
        "skills": [
            {"name": "stop_at_station", "station_id": "sports-field", "dwell_s": 5.0,
             "stop_radius_m": 5.0},
            {"name": "stop_at_station", "station_id": "road-12-mid", "dwell_s": 5.0},
        ]
    }
    assert campus_accept.plan_signature(with_defaults) == campus_accept.plan_signature(explicit)
    reversed_order = {"skills": list(reversed(explicit["skills"]))}
    assert campus_accept.plan_signature(reversed_order) != campus_accept.plan_signature(explicit)
    assert "stop_at_station(sports-field)" in campus_accept.signature_text(
        campus_accept.plan_signature(explicit)
    )


# ---------------------------------------------------------------- 运行断言


def test_check_run_passes_complete_campus_evidence():
    checks = _checks()
    assert _failed_names(checks) == set(), campus_accept.format_checks(checks)
    assert campus_accept.all_ok(checks)


def test_check_run_rejects_collision_even_if_mission_succeeded():
    summary = _summary()
    summary["mission"]["collision"] = True
    names = _failed_names(_checks(summary=summary, frames=_frames(collision=True)))
    assert "collision" in names
    assert "truth_collision_frames" in names


def test_check_run_requires_actual_dwell_time_not_just_radius():
    names = _failed_names(_checks(frames=_frames(dwell_a=2.0)))
    assert "station_dwell_seconds[sports-field]" in names
    assert "station_standstill[sports-field]" not in names


def test_check_run_requires_restart_after_dwell():
    names = _failed_names(_checks(frames=_frames(restart_speed=0.2)))
    assert "restart_after_dwell" in names


def test_check_run_requires_wrong_plan_order_to_fail():
    wrong = {"version": 1, "skills": list(reversed(PLAN["skills"]))}
    summary = _summary()
    summary["mission"]["validated_plan"] = {"plan": wrong}
    summary["mission"]["executed_plan"] = {"plan": wrong}
    names = _failed_names(_checks(summary=summary))
    assert "validated_plan_matches" in names
    assert "executed_plan_matches" in names


def test_check_run_rejects_undeclared_protection_and_declared_is_allowed():
    summary = _summary()
    summary["watchdog_frames"] = 3
    summary["inference_timeouts"] = 1
    summary["late_results_discarded"] = 1
    assert "protection_interventions" in _failed_names(_checks(summary=summary))
    allowed = _checks(
        summary=summary,
        expected=_expected(
            allow_protection=["watchdog_frames", "inference_timeouts", "late_results_discarded"]
        ),
    )
    assert "protection_interventions" not in _failed_names(allowed)


def test_check_run_rejects_dropped_images_and_missing_records():
    summary = _summary()
    summary["image_writer"] = {"submitted": 40, "written": 38, "dropped": 2, "errors": []}
    artifacts = _artifacts(_frames())
    artifacts["missions.jsonl"] = False
    names = _failed_names(_checks(summary=summary, artifacts=artifacts))
    assert "image_integrity" in names
    assert "artifacts" in names


def test_check_run_rejects_non_campus_map_and_json_planner():
    meta = _meta(map="/Game/Carla/Maps/Town10HD_Opt", planner_type="json", realtime_vlm=False)
    names = _failed_names(_checks(meta=meta))
    assert {"map_basename", "planner_type", "realtime_vlm"} <= names


def test_check_run_requires_verified_stations_for_route_plan():
    meta = _meta()
    meta["station_library"]["stations"]["road-12-mid"]["verified"] = False
    assert "station_library_verified" in _failed_names(_checks(meta=meta))

    meta = _meta()
    meta["station_library"]["require_verified"] = False
    assert "station_library_verified" in _failed_names(_checks(meta=meta))


def test_expected_from_meta_rebuilds_station_order_and_dwell():
    meta = _meta()
    meta["required_plan"] = {"path": "missions/campus_min_stations.json", "plan": PLAN}
    meta["station_library"] = {
        "require_verified": True,
        "routes_library_version": "undergarden-routes-v1",
        "stations": {
            "sports-field": {"route_id": ROUTE_ID, "verified": True},
            "road-12-mid": {"route_id": ROUTE_ID, "verified": True},
        },
    }
    meta["campus_acceptance"] = {"allow_protection": ["supervisor_frames"]}
    expected = campus_accept.expected_from_meta(meta)
    assert expected["station_order"] == STATIONS
    assert expected["route_id"] == ROUTE_ID
    assert expected["min_restarts"] == 1
    assert expected["dwell_s"] == pytest.approx(5.0)
    assert expected["allow_protection"] == ["supervisor_frames"]
    overridden = campus_accept.expected_from_meta(meta, allow_protection=[])
    assert overridden["allow_protection"] == []
    assert expected["require_plan_image"] is True
    checks = campus_accept.check_run(
        meta=meta,
        summary=_summary(),
        expected=expected,
        frames=_frames(),
        mission_events=_events(),
        artifacts=_artifacts(_frames()),
    )
    assert campus_accept.all_ok(checks), campus_accept.format_checks(checks)
    with pytest.raises(ValueError):
        campus_accept.expected_from_meta(_meta())


# ---------------------------------------------------------------- 必需计划端到端


class FakeEnv:
    """纵向动力学 + 全零图像，够跑 go_forward／stop。"""

    camera_height_m = 3.56
    camera_pitch_deg = -19.0

    def __init__(self) -> None:
        self.world_time = 0.0
        self.progress_m = 0.0
        self.speed_mps = 0.0
        self.applied = []

    def tick(self, action: Action):
        dt = 0.05
        accel = float(action.throttle) * 3.0 - float(action.brake) * 6.0
        self.speed_mps = max(0.0, self.speed_mps + accel * dt)
        self.progress_m += self.speed_mps * dt
        self.world_time += dt
        self.applied.append(action)
        return SimpleNamespace(
            timestamp=self.world_time,
            frame=np.zeros((8, 8, 3), dtype=np.uint8),
            speed_mps=self.speed_mps,
            truth_distance_m=None,
            truth_target=None,
            truth_in_corridor=False,
            collision=False,
            progress_m=self.progress_m,
        )

    def close(self) -> None:
        pass


class StubObstacle:
    name = "stub_obstacle"

    @property
    def latency_hint_s(self) -> float:
        return 0.01

    def reset(self, instruction: str) -> None:
        pass

    def act(self, obs) -> Action:
        return Action(throttle=1.0, intent="CRUISE")

    def describe(self) -> dict:
        return {"name": self.name}


def _run_json_mission(tmp_path: Path, plan_payload, required_plan, run_id):
    plan_file = tmp_path / f"{run_id}_plan.json"
    plan_file.write_text(json.dumps(plan_payload), encoding="utf-8")
    env = FakeEnv()
    recorder = Recorder(run_id=run_id, out_root=tmp_path, image_every_n=10_000)
    try:
        result = run_mission_session(
            env=env,
            planner=JsonMissionPlanner(plan_file),
            obstacle_adapter=StubObstacle(),
            recorder=recorder,
            instruction="测试任务",
            mission_id="m-" + run_id,
            max_plan_s=5.0,
            max_duration_s=60.0,
            post_failure_hold_s=0.3,
            max_inference_s=10.0,
            max_observation_age_s=10.0,
            required_plan=required_plan,
        )
    finally:
        recorder.close()
    events = [
        json.loads(line)
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    return result["mission"], env, events, recorder.dir


def test_required_plan_mismatch_stops_and_rejects(tmp_path):
    from campus_vla.mission.schema import MissionPlanParser

    required = MissionPlanParser().parse(json.dumps({"version": 1, "skills": [{"name": "stop"}]}))
    mission, env, events, run_dir = _run_json_mission(
        tmp_path,
        {"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}]},
        required,
        "mismatch",
    )
    assert mission["final_state"] == "REJECTED"
    assert mission["plan_error"] == "plan_not_required"
    assert mission["required_plan_matches"] is False
    assert mission["final_progress_m"] == pytest.approx(0.0)
    assert env.progress_m == pytest.approx(0.0)
    rejected = [row for row in events if row.get("error_code") == "plan_not_required"]
    assert rejected
    assert "required_plan" in rejected[0] and "actual_plan" in rejected[0]


def test_required_plan_match_runs_normally(tmp_path):
    from campus_vla.mission.schema import MissionPlanParser

    payload = {"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}]}
    required = MissionPlanParser().parse(json.dumps(payload))
    mission, env, _events, _run_dir = _run_json_mission(
        tmp_path, payload, required, "matched"
    )
    assert mission["final_state"] == "SUCCEEDED", mission
    assert mission["required_plan_matches"] is True
    # 目标 100 m；超调是 D 侧评估口径，不在单元测试里钉死具体数值。
    assert env.progress_m >= 100.0


# ---------------------------------------------------------------- 矩阵套件


def _campus_args(**overrides):
    base = dict(
        suite="campus-integrated",
        duration=120.0,
        town=None,
        seed=None,
        seeds="11,22",
        record_inference_images=False,
        fault_block_s=0.3,
        model="fake",
        model_revision=None,
        max_plan_s=240.0,
        scenario="mission_undergarden",
        mission_file=None,
        routes="registry/undergarden_routes.json",
        stations="registry/undergarden_stations.json",
        require_verified_stations=True,
        case_timeout_s=None,
    )
    base.update(overrides)
    return SimpleNamespace(**base)


def test_campus_integrated_cases_are_qwen_route_runs_without_mission_file():
    from scripts.run_validation_matrix import build_cases

    cases = build_cases(_campus_args(), "batch")
    assert [case["id"] for case in cases] == [
        "c01_campus_min_two_stations",
        "c02_campus_full_route",
    ]
    for case in cases:
        args = case["args"]
        assert "--campus-accept" in args
        assert "--mission-file" not in args
        assert args[args.index("--planner") + 1] == "qwen"
        assert args[args.index("--routes") + 1].endswith("undergarden_routes.json")
        assert "--required-plan" in args
        assert "--record-inference-images" in args
        assert case["campus"]["station_order"]
        assert case["campus"]["allow_protection"] == ["supervisor_frames"]
        assert args[args.index("--allow-protection") + 1] == "supervisor_frames"
        assert "任务状态机" in case["campus"]["protection_rationale"]["supervisor_frames"]
    assert cases[0]["campus"]["station_order"] == ["sports-field", "road-12-mid"]
    assert cases[1]["campus"]["station_order"] == [
        "sports-field", "road-12-mid", "basketball-courts", "main-straight",
    ]
    # 完整路线不能沿用直道 120 s 默认预算
    durations = [
        float(case["args"][case["args"].index("--duration") + 1]) for case in cases
    ]
    assert durations[0] >= 240.0 and durations[1] >= 600.0


def test_campus_subprocess_env_forces_utf8_without_mutating_parent(monkeypatch):
    import os

    from scripts.run_validation_matrix import _child_process_env

    monkeypatch.setenv("PYTHONIOENCODING", "gbk")
    env = _child_process_env()
    assert env["PYTHONIOENCODING"] == "utf-8"
    assert env["PYTHONUTF8"] == "1"
    assert os.environ["PYTHONIOENCODING"] == "gbk"


def test_campus_feedback_accepts_one_departure_and_one_terminal_review_for_two_stops(monkeypatch):
    from scripts.run_validation_matrix import build_cases, feedback_check

    case, full = build_cases(_campus_args(suite="campus-feedback", yolo_weights="weights.pt"), "batch")
    assert [item["mission_feedback"]["min_reviews"] for item in (case, full)] == [2, 4]
    assert case["args"][case["args"].index("--yolo-weights") + 1] == "weights.pt"
    events = [
        {"event": "review_submitted", "review_id": "a", "context": {
            "route_legs_completed": 1, "bev": {"status": "complete"},
        }},
        {"event": "review_decision", "review_id": "a", "decision": "continue", "timestamp": 6.0},
        {"event": "review_released", "review_id": "a", "safety_observation_timestamp": 6.1,
         "release_reason": "continue"},
        {"event": "review_submitted", "review_id": "b", "context": {
            "route_legs_completed": 2, "bev": {"status": "complete"},
        }},
        {"event": "review_decision", "review_id": "b", "decision": "acknowledge"},
    ]
    evidence = SimpleNamespace(summary={"mission": {
        "feedback_enabled": True, "feedback": {"requests": 2, "terminal_acknowledged": True},
    }}, mission_events=events)
    monkeypatch.setattr(campus_accept, "load_run", lambda _: (evidence, []))
    assert feedback_check(case, Path("unused"))[0] == []
    events[2]["safety_observation_timestamp"] = 5.9
    assert any("feedback:released" in error for error in feedback_check(case, Path("unused"))[0])
    events[2]["safety_observation_timestamp"] = 6.1
    events.append({
        "event": "review_released", "review_id": "b",
        "release_reason": "safety_arbitration", "front_safety_status": "clear",
        "safety_observation_timestamp": 8.0, "trigger": "wait_budget", "waits": 2,
        "bev_status": "complete", "bev_downgraded": False, "route_legs_completed": 2,
    })
    assert feedback_check(case, Path("unused"))[0] == []
    events[-1]["front_safety_status"] = "blocked"
    assert any("feedback:released" in error for error in feedback_check(case, Path("unused"))[0])


def test_campus_safety_pairs_counterfactual_and_injects_bounded_watchdog_fault():
    from scripts.run_validation_matrix import build_cases

    args = _campus_args(suite="campus-safety")
    cases = build_cases(args, "batch")
    by_id = {case["id"]: case for case in cases}
    assert list(by_id) == [
        "c03_campus_clear", "c03_campus_blocked", "c04_campus_watchdog_recover",
    ]
    clear, blocked = by_id["c03_campus_clear"], by_id["c03_campus_blocked"]
    assert clear["pair_id"] == blocked["pair_id"]
    assert clear["args"][clear["args"].index("--scenario") + 1] == "campus_route_open"
    assert blocked["args"][blocked["args"].index("--scenario") + 1] == "campus_route_blocked"
    assert blocked["campus"]["stop_reason"] == "task_requested_stop"
    assert blocked["campus"]["station_order"] == []

    watchdog = by_id["c04_campus_watchdog_recover"]["args"]
    assert float(watchdog[watchdog.index("--fault-block-s") + 1]) >= 1.0
    assert float(watchdog[watchdog.index("--max-inference-s") + 1]) == pytest.approx(1.0)
    assert set(by_id["c04_campus_watchdog_recover"]["campus"]["allow_protection"]) == {
        "supervisor_frames", "watchdog_frames", "inference_timeouts",
        "late_results_discarded",
    }


def test_campus_temporal_is_explicit_json_diagnosis_with_pairs():
    from scripts.run_validation_matrix import _campus_temporal_pairs, build_cases

    cases = build_cases(_campus_args(suite="campus-temporal", seeds="7"), "batch")
    assert len(cases) == 2
    for case in cases:
        assert case["diagnostic"] is True
        assert "--campus-accept" not in case["args"]
        assert case["args"][case["args"].index("--planner") + 1] == "json"
        assert "--mission-file" in case["args"]
    records = []
    for case in cases:
        adapter = case["args"][case["args"].index("--adapter") + 1]
        records.append({
            **case,
            "metrics": {
                "collision": False if adapter == "yolo_rule" else True,
                "false_stop_count": 0,
                "progress_m": 100.0,
                "protection_frame_count": 0,
                "missed_hazard_frames": 3,
                "route": {"route_station_arrival_count": 2},
            },
        })
    pairs = _campus_temporal_pairs(records)
    assert len(pairs) == 1
    assert pairs[0]["seed"] == "7"
    assert pairs[0]["yolo_temporal_rule"]["collision"] is True
    assert "不证明 Qwen 视觉收益" in pairs[0]["note"]


def test_campus_suite_requires_registry_and_refuses_town():
    from scripts.run_validation_matrix import build_cases

    with pytest.raises(ValueError):
        build_cases(_campus_args(routes=None), "batch")
    with pytest.raises(ValueError):
        build_cases(_campus_args(town="Town10HD_Opt"), "batch")


# ---------------------------------------------------------------- 源码冻结


def test_source_freeze_roundtrip_and_tamper_detection(tmp_path):
    source = tmp_path / "snap" / "source"
    (source / "campus_vla").mkdir(parents=True)
    (source / "campus_vla" / "app.py").write_text("print('hi')\n", encoding="utf-8")
    (source / "README.md").write_text("readme\n", encoding="utf-8")
    patch = tmp_path / "snap" / "uncommitted.patch"
    patch.write_text("diff --git a/x b/x\n", encoding="utf-8")
    manifest = build_manifest(
        source,
        tag="t1",
        git={"head": "deadbeef", "branch": "feature/x", "dirty": True},
        patch_relpath="uncommitted.patch",
        patch_path=patch,
        snapshot_root=tmp_path / "snap",
    )
    path = tmp_path / "snap" / "manifest.json"
    write_manifest(path, manifest)
    loaded = load_manifest(path)
    assert loaded["file_count"] == 2
    assert loaded["patch"]["path"] == "uncommitted.patch"

    result = verify_snapshot(source, loaded, patch_root=tmp_path / "snap")
    assert result["ok"] is True
    assert "PASS" in format_report(result)

    (source / "README.md").write_text("tampered\n", encoding="utf-8")
    (source / "extra.txt").write_text("extra\n", encoding="utf-8")
    result = verify_snapshot(source, loaded, patch_root=tmp_path / "snap")
    assert result["ok"] is False
    assert [item["path"] for item in result["modified"]] == ["README.md"]
    assert result["extra"] == ["extra.txt"]

    patch.write_text("tampered patch\n", encoding="utf-8")
    result = verify_snapshot(source, loaded, patch_root=tmp_path / "snap")
    assert result["patch"]["ok"] is False


def test_source_manifest_rejects_non_freeze_json(tmp_path):
    source = tmp_path / "source"
    source.mkdir()
    (source / "a.txt").write_text("a\n", encoding="utf-8")
    manifest = build_manifest(source, tag="t")
    manifest["kind"] = "something-else"
    path = tmp_path / "m.json"
    write_manifest(path, manifest)
    with pytest.raises(ValueError):
        load_manifest(path)


# ---------------------------------------------------------------- 预检与证据


def _write_registry(tmp_path, verified=False):
    routes = {
        "library_version": "undergarden-routes-v1",
        "routes": [{
            "route_id": ROUTE_ID,
            "version": "2026-12-04-v1",
            "source": "undergarden_real OpenDRIVE",
            "points": [[0.0, 0.0], [10.0, 0.0], [20.0, 0.0]],
        }],
    }
    stations = {
        "require_verified": verified,
        "stations": [
            {"station_id": "sports-field", "route_id": ROUTE_ID, "s_m": 5.0,
             "dwell_s": 5.0, "verified": verified},
            {"station_id": "road-12-mid", "route_id": ROUTE_ID, "s_m": 12.0,
             "dwell_s": 5.0, "verified": verified},
        ],
    }
    routes_path = tmp_path / "undergarden_routes.json"
    stations_path = tmp_path / "undergarden_stations.json"
    routes_path.write_text(json.dumps(routes), encoding="utf-8")
    stations_path.write_text(json.dumps(stations), encoding="utf-8")
    return routes_path, stations_path


def test_preflight_registry_requires_source_and_verified_stations(tmp_path):
    routes_path, stations_path = _write_registry(tmp_path, verified=False)
    result = campus_preflight.check_registry_files(str(routes_path), str(stations_path))
    assert result["ok"] is True

    unverified = campus_preflight.check_registry_files(
        str(routes_path), str(stations_path)
    )
    assert unverified["detail"]["stations"]["verified"] == []

    # require_verified=true 但站点没核验 → 预检失败
    routes_path2, stations_path2 = _write_registry(tmp_path, verified=True)
    bad = json.loads(stations_path2.read_text(encoding="utf-8"))
    bad["stations"][0]["verified"] = False
    stations_path2.write_text(json.dumps(bad), encoding="utf-8")
    failed = campus_preflight.check_registry_files(str(routes_path2), str(stations_path2))
    assert failed["ok"] is False

    broken = json.loads(routes_path.read_text(encoding="utf-8"))
    broken["routes"][0]["source"] = ""
    routes_path.write_text(json.dumps(broken), encoding="utf-8")
    missing_source = campus_preflight.check_registry_files(
        str(routes_path), str(stations_path)
    )
    assert missing_source["ok"] is False


def test_preflight_weight_and_screen_checks(tmp_path):
    missing = campus_preflight.check_weight_file(str(tmp_path / "nope.pt"), "yolo_weights")
    assert missing["ok"] is False
    weight = tmp_path / "yolov8n.pt"
    weight.write_bytes(b"0" * 32)
    found = campus_preflight.check_weight_file(str(weight), "yolo_weights")
    assert found["ok"] is True and len(found["detail"]["sha256"]) == 64
    empty = tmp_path / "empty.pt"
    empty.write_bytes(b"")
    assert campus_preflight.check_weight_file(str(empty), "yolo_weights")["ok"] is False
    screen = campus_preflight.check_screen_tool()
    assert "available" in screen["detail"]


def _fake_run(tmp_path, run_id="run-1", failed=False):
    run_dir = tmp_path / "runs" / run_id
    run_dir.mkdir(parents=True)
    mission = _summary()["mission"] if not failed else {**_summary()["mission"], "final_state": "FAILED"}
    (run_dir / "meta.json").write_text(json.dumps(_meta()), encoding="utf-8")
    (run_dir / "summary.json").write_text(
        json.dumps({**_summary(), "mission": mission}), encoding="utf-8"
    )
    (run_dir / "frames.jsonl").write_text(
        "\n".join(json.dumps(item) for item in _frames()) + "\n", encoding="utf-8"
    )
    (run_dir / "missions.jsonl").write_text(
        "\n".join(json.dumps(item) for item in _events()) + "\n", encoding="utf-8"
    )
    (run_dir / "mission_images").mkdir()
    (run_dir / "mission_images" / "m-preplan.png").write_bytes(b"png")
    return run_dir


def test_pack_evidence_collects_runs_batch_and_source(tmp_path):
    run_dir = _fake_run(tmp_path)
    failed_dir = _fake_run(tmp_path, run_id="run-2", failed=True)
    (failed_dir / "qwen-worker.log").write_text("worker exited during review\n", encoding="utf-8")
    batch_dir = tmp_path / "runs" / "batches" / "batch-1"
    batch_dir.mkdir(parents=True)
    (batch_dir / "manifest.json").write_text(json.dumps({
        "batch_id": "batch-1",
        "suite": "campus-integrated",
        "status": "completed",
        "all_ok": False,
        "cases": [
            {"id": "c01", "run_id": "run-1", "failures": []},
            {"id": "c02", "run_id": "run-2", "failures": ["campus:collision=True"]},
        ],
    }), encoding="utf-8")
    (batch_dir / "c01.log").write_text("log\n", encoding="utf-8")

    source = tmp_path / "source"
    source.mkdir()
    (source / "a.py").write_text("a\n", encoding="utf-8")
    patch = tmp_path / "uncommitted.patch"
    patch.write_text("patch\n", encoding="utf-8")
    manifest = build_manifest(
        source, tag="t1", git={"head": "cafe", "dirty": True},
        patch_relpath="uncommitted.patch", patch_path=patch, snapshot_root=tmp_path,
    )
    manifest_path = tmp_path / "manifest.json"
    write_manifest(manifest_path, manifest)
    video = tmp_path / "screen.mkv"
    video.write_bytes(b"video")
    shots = tmp_path / "shots"
    shots.mkdir()
    (shots / "a.png").write_bytes(b"png")

    index = pack_evidence(
        tag="ev1",
        out_dir=tmp_path / "evidence",
        run_dirs=[run_dir, failed_dir],
        batch_dirs=[batch_dir],
        source_manifest=manifest_path,
        video=video,
        screenshots=shots,
        notes="test",
    )
    assert index["source"]["commit"] == "cafe"
    assert index["video"]["sha256"]
    assert index["screenshots"]["count"] == 1
    assert index["batches"][0]["failed_cases"][0]["id"] == "c02"
    states = {item["run_id"]: item["mission_state"] for item in index["runs"]}
    assert states == {"run-1": "SUCCEEDED", "run-2": "FAILED"}
    zip_path = Path(index["zip"]["path"])
    assert zip_path.is_file()
    assert (tmp_path / "evidence" / "ev1.zip.sha256").is_file()
    hash_line = (tmp_path / "evidence" / "ev1.zip.sha256").read_text(encoding="utf-8")
    assert index["zip"]["sha256"] in hash_line

    import zipfile

    names = zipfile.ZipFile(zip_path).namelist()
    assert "ev1/index.json" in names
    assert "ev1/runs/run-2/missions.jsonl" in names
    assert "ev1/runs/run-2/qwen-worker.log" in names
    assert "ev1/batch/batch-1/manifest.json" in names
    assert "ev1/MANIFEST.sha256" in names
    assert any(name.startswith("ev1/runs/run-1/mission_images/") for name in names)


# ---------------------------------------------------------------- 诊断用例口径


def _diagnostic_meta():
    return _meta(
        planner_type="json",
        realtime_vlm=False,
        mission_file="missions/campus_min_stations.json",
    )


def test_diagnostic_case_asserts_diagnostic_facts_instead_of_qwen():
    """诊断用例把主验收的三条 qwen 断言反过来断言，而不是直接跳过。"""
    checks = _checks(meta=_diagnostic_meta(), expected=_expected(diagnostic=True))
    by_name = {item["name"]: item for item in checks}
    assert by_name["planner_diagnostic"]["ok"] is True
    assert by_name["planner_diagnostic"]["actual"] == "json"
    assert by_name["realtime_vlm_off"]["ok"] is True
    assert by_name["mission_file_present"]["ok"] is True
    assert "planner_type" not in by_name
    assert "mission_file_absent" not in by_name
    assert _failed_names(checks) == set()


def test_diagnostic_case_allows_supervisor_frames():
    """诊断用例没有 --allow-protection，supervisor_frames 按预期放行。"""
    checks = _checks(
        meta=_diagnostic_meta(),
        summary=_summary(supervisor_frames=43),
        expected=_expected(diagnostic=True),
    )
    item = {c["name"]: c for c in checks}["protection_interventions"]
    assert item["ok"] is True
    assert item["actual"]["undeclared"] == []
    assert _failed_names(checks) == set()


def test_diagnostic_flag_does_not_loosen_main_acceptance():
    """非诊断用例仍然是 qwen 口径：json 规划器必须判失败。"""
    checks = _checks(meta=_meta(planner_type="json", realtime_vlm=False))
    failed = _failed_names(checks)
    assert "planner_type" in failed
    assert "realtime_vlm" in failed
