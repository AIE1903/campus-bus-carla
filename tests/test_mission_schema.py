"""任务计划 schema：严格解析与身份校验。"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.schema import (  # noqa: E402
    MISSION_PARSER_VERSION,
    REDUNDANT_TERMINAL_STOP_REMOVED,
    MissionPlanParser,
    MissionRequest,
    MissionValidator,
    PlanParseError,
    PlannerOutput,
    plans_equal,
)


def _request(mission_id: str = "m1", **overrides) -> MissionRequest:
    payload = {
        "mission_id": mission_id,
        "instruction": "沿当前直道前进100米，最后停稳",
        "observation_id": "obs-1",
        "observation_timestamp": 1.0,
        "frame": None,
        "route_progress_m": 0.0,
        "speed_mps": 0.0,
    }
    payload.update(overrides)
    return MissionRequest(**payload)


def _output(text: str, planner_type: str = "json", model_id=None) -> PlannerOutput:
    return PlannerOutput(text=text, planner_type=planner_type, model_id=model_id)


def test_accepts_go_forward_and_stop() -> None:
    parser = MissionPlanParser()
    go = parser.parse('{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}')
    stop = parser.parse('{"version": 1, "skills": [{"name": "stop"}]}')
    assert go.canonical() == {
        "version": 1,
        "skills": [{"name": "go_forward", "distance_m": 100.0}],
    }
    assert stop.canonical() == {"version": 1, "skills": [{"name": "stop"}]}


def test_parser_v2_normalizes_only_redundant_terminal_stop() -> None:
    parser = MissionPlanParser()
    text = (
        '{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}, '
        '{"name": "stop"}]}'
    )
    parsed = parser.parse(text)
    assert parsed.canonical() == {
        "version": 1,
        "skills": [{"name": "go_forward", "distance_m": 100.0}],
    }
    assert parsed.normalization == REDUNDANT_TERMINAL_STOP_REMOVED

    validated = MissionValidator().validate(
        parsed,
        _request(),
        _output(text),
        mission_id="m1",
        plan_id="m1-p1",
        accepted_at_s=1.0,
    )
    assert validated.as_dict()["parser_version"] == MISSION_PARSER_VERSION
    assert validated.as_dict()["normalization"] == REDUNDANT_TERMINAL_STOP_REMOVED
    assert validated.as_dict()["plan"] == parsed.canonical()


@pytest.mark.parametrize("skills", [
    [{"name": "stop"}, {"name": "go_forward", "distance_m": 100}],
    [
        {"name": "go_forward", "distance_m": 100},
        {"name": "stop"},
        {"name": "go_forward", "distance_m": 1},
    ],
    [{"name": "go_forward", "distance_m": 100}, {"name": "stop", "distance_m": 1}],
])
def test_parser_v2_rejects_non_exact_stop_sequences(skills) -> None:
    with pytest.raises(PlanParseError):
        MissionPlanParser().parse(json.dumps({"version": 1, "skills": skills}))


def test_strips_one_outer_code_fence() -> None:
    parser = MissionPlanParser()
    text = '```json\n{"version": 1, "skills": [{"name": "stop"}]}\n```'
    assert parser.parse(text).skills[0].name == "stop"


def test_int_and_float_distance_normalize() -> None:
    parser = MissionPlanParser()
    a = parser.parse('{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}')
    b = parser.parse('{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}]}')
    assert plans_equal(a, b)


@pytest.mark.parametrize("text, code", [
    ("这是一段说明，不是 JSON", "invalid_json"),
    ('{"version": 1} 后面还有字', "invalid_json"),
    ('```json\n{"version": 1, "skills": [{"name": "stop"}]}\n```\n多余文字', "fence"),
    ('```json {"version": 1, "skills": [{"name": "stop"}]} ```', "fence"),
    ('```\n{"version": 1, "skills": [{"name": "stop"}]}\n```\n```\n{}\n```', "fence"),
])
def test_rejects_prose_and_bad_fences(text: str, code: str) -> None:
    with pytest.raises(PlanParseError) as exc:
        MissionPlanParser().parse(text)
    assert exc.value.code == code


def test_rejects_duplicate_keys() -> None:
    text = '{"version": 1, "version": 1, "skills": [{"name": "stop"}]}'
    with pytest.raises(PlanParseError) as exc:
        MissionPlanParser().parse(text)
    assert exc.value.code == "duplicate_key"


def test_rejects_unknown_top_level_and_skill_fields() -> None:
    parser = MissionPlanParser()
    with pytest.raises(PlanParseError) as exc:
        parser.parse('{"version": 1, "mission_id": "m1", "skills": [{"name": "stop"}]}')
    assert exc.value.code == "unknown_field"
    with pytest.raises(PlanParseError) as exc:
        parser.parse('{"version": 1, "skills": [{"name": "stop", "distance_m": 1}]}')
    assert exc.value.code == "unknown_field"


def test_rejects_unknown_skill_empty_and_multiple_skills() -> None:
    parser = MissionPlanParser()
    with pytest.raises(PlanParseError) as exc:
        parser.parse('{"version": 1, "skills": [{"name": "turn_left"}]}')
    assert exc.value.code == "unsupported_skill"
    with pytest.raises(PlanParseError) as exc:
        parser.parse('{"version": 1, "skills": []}')
    assert exc.value.code == "empty_skills"
    with pytest.raises(PlanParseError) as exc:
        parser.parse(
            '{"version": 1, "skills": [{"name": "stop"}, {"name": "stop"}]}'
        )
    assert exc.value.code == "multiple_skills"


@pytest.mark.parametrize("distance", [True, "100", None, [], {}])
def test_rejects_non_numeric_distance(distance) -> None:
    text = json.dumps({
        "version": 1,
        "skills": [{"name": "go_forward", "distance_m": distance}],
    })
    with pytest.raises(PlanParseError) as exc:
        MissionPlanParser().parse(text)
    assert exc.value.code == "bad_distance"


@pytest.mark.parametrize("token", ["NaN", "Infinity", "-Infinity", "1e999"])
def test_rejects_non_finite_distance(token: str) -> None:
    text = (
        '{"version": 1, "skills": [{"name": "go_forward", "distance_m": '
        + token + "}]}"
    )
    with pytest.raises(PlanParseError) as exc:
        MissionPlanParser().parse(text)
    assert exc.value.code in ("non_finite", "bad_distance", "distance_out_of_range")


def test_rejects_huge_integer_distance_without_crashing() -> None:
    text = (
        '{"version": 1, "skills": [{"name": "go_forward", "distance_m": '
        + "1" + "0" * 400 + "}]}"
    )
    with pytest.raises(PlanParseError) as exc:
        MissionPlanParser().parse(text)
    assert exc.value.code == "bad_distance"


def test_rejects_out_of_range_distance() -> None:
    parser = MissionPlanParser(min_distance_m=1.0, max_distance_m=200.0)
    for value in (0.0, 0.5, 200.1, -3):
        text = json.dumps({
            "version": 1,
            "skills": [{"name": "go_forward", "distance_m": value}],
        })
        with pytest.raises(PlanParseError) as exc:
            parser.parse(text)
        assert exc.value.code == "distance_out_of_range"


@pytest.mark.parametrize("version", [True, 1.0, "1", 2, None])
def test_rejects_bad_version(version) -> None:
    text = json.dumps({"version": version, "skills": [{"name": "stop"}]})
    with pytest.raises(PlanParseError) as exc:
        MissionPlanParser().parse(text)
    assert exc.value.code == "version"


def test_validator_binds_identity_and_rejects_wrong_mission() -> None:
    parser = MissionPlanParser()
    validator = MissionValidator()
    request = _request()
    parsed = parser.parse('{"version": 1, "skills": [{"name": "stop"}]}')
    plan = validator.validate(
        parsed,
        request,
        _output('{"version": 1, "skills": [{"name": "stop"}]}'),
        mission_id="m1",
        plan_id="m1-p1",
        accepted_at_s=1.0,
    )
    assert plan.plan_id == "m1-p1"
    assert plan.as_dict()["plan"]["skills"][0]["name"] == "stop"
    with pytest.raises(PlanParseError) as exc:
        validator.validate(
            parsed,
            request,
            _output("{}"),
            mission_id="other",
            plan_id="other-p1",
        )
    assert exc.value.code == "mission_mismatch"


def test_validator_rejects_stale_observation_and_missing_qwen_model() -> None:
    parser = MissionPlanParser()
    validator = MissionValidator(max_observation_age_s=1.0)
    parsed = parser.parse('{"version": 1, "skills": [{"name": "stop"}]}')
    with pytest.raises(PlanParseError) as exc:
        validator.validate(
            parsed,
            _request(observation_timestamp=1.0),
            _output("{}"),
            mission_id="m1",
            plan_id="m1-p1",
            accepted_at_s=5.0,
        )
    assert exc.value.code == "stale_observation"

    with pytest.raises(PlanParseError) as exc:
        validator.validate(
            parsed,
            _request(),
            _output("{}", planner_type="qwen", model_id=None),
            mission_id="m1",
            plan_id="m1-p1",
        )
    assert exc.value.code == "missing_model_identity"
