"""任务计划的严格 schema、解析与校验。

模型或 JSON 文件只能提供**计划载荷**：

    {"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}]}
    {"version": 1, "skills": [{"name": "stop"}]}
    {"version": 1, "skills": [{"name": "stop_at_station", "station_id": "gate"}, {"name": "follow_route", "route_id": "campus"}]}

``mission_id / plan_id / revision`` 由运行器分配，不允许出现在载荷里。解析器
只接受整段文本（可去最外层代码围栏），不从散文里截取看似 JSON 的子串；重复键、
未知字段、非有限数、布尔冒充数值和越界距离都拒绝，而不是截断或猜测。
``mission-parser-v2`` 只额外归一化“一个 go_forward 后紧跟一个冗余 stop”的精确形式，
并在 ``normalization`` 中留痕；其他多技能组合仍按原规则拒绝。
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, Optional, Sequence, Tuple

from ..config import (
    MISSION_MAX_DISTANCE_M,
    MISSION_MAX_PLAN_OBSERVATION_AGE_S,
    MISSION_MIN_DISTANCE_M,
)

#: 超过这个长度的模型原文直接拒绝，避免把异常长文本写进记录。
MAX_PLAN_TEXT_CHARS = 20_000

#: JSON 载荷仍使用 version=1；解析／契约变更独立记录，避免旧任务文件失效。
MISSION_CONTRACT_VERSION = 2
MISSION_PARSER_VERSION = "mission-parser-v2"
REDUNDANT_TERMINAL_STOP_REMOVED = "redundant_terminal_stop_removed"

_TOP_LEVEL_FIELDS = {"version", "skills"}
_SKILL_FIELDS = {
    "go_forward": {"name", "distance_m"},
    "stop": {"name"},
    "follow_route": {"name", "route_id"},
    "stop_at_station": {"name", "station_id", "dwell_s", "stop_radius_m"},
}

#: 路线/车站技能。它们只在运行器注入了路线库与站点库、并把它们放进
#: ``MissionRequest.allowed_skills`` 时才生效——默认不进入 VLM 的候选集，
#: 避免模型在还没有路线的场景里凭空点名一条不存在的路线。
ROUTE_SKILLS: Tuple[str, ...] = ("follow_route", "stop_at_station")

#: 车站技能的默认停留与判定半径，与 ``docs/station_schema.md``（#14 提案）一致。
DEFAULT_STATION_DWELL_S = 10.0
DEFAULT_STATION_STOP_RADIUS_M = 5.0
_FENCE = re.compile(r"^```(?:json)?[ \t]*\r?\n(.*?)\r?\n```$", re.DOTALL | re.IGNORECASE)


class MissionState(str, Enum):
    """任务执行状态。BLOCKED 不是终态：障碍解除后仍回到原目标。"""

    WAITING_FOR_PLAN = "WAITING_FOR_PLAN"
    READY = "READY"
    EXECUTING = "EXECUTING"
    BLOCKED = "BLOCKED"
    STOPPING = "STOPPING"
    PAUSED = "PAUSED"
    SUCCEEDED = "SUCCEEDED"
    REJECTED = "REJECTED"
    ABORTED = "ABORTED"
    FAILED = "FAILED"


TERMINAL_STATES = frozenset({
    MissionState.SUCCEEDED,
    MissionState.REJECTED,
    MissionState.ABORTED,
    MissionState.FAILED,
})


class PlanParseError(ValueError):
    """计划解析/校验失败；``code`` 用于评估与日志分类。"""

    def __init__(self, code: str, message: str) -> None:
        self.code = str(code)
        super().__init__(f"{self.code}: {message}")


@dataclass(frozen=True)
class MissionSkill:
    """一个受限技能。

    首版是 ``go_forward(distance_m)`` 与 ``stop``；接入路线/车站后增加
    ``follow_route(route_id)`` 与 ``stop_at_station(station_id, dwell_s, stop_radius_m)``。

    计划里**只带 id，不带坐标**：坐标由运行器注入的路线库／站点库解析，
    这样模型无法凭空编造位置，坐标系口径也留在代码与库里。
    """

    name: str
    distance_m: Optional[float] = None
    route_id: Optional[str] = None
    station_id: Optional[str] = None
    dwell_s: Optional[float] = None
    stop_radius_m: Optional[float] = None

    def as_dict(self) -> Dict[str, Any]:
        payload: Dict[str, Any] = {"name": self.name}
        for key in ("distance_m", "dwell_s", "stop_radius_m"):
            value = getattr(self, key)
            if value is not None:
                payload[key] = float(value)
        for key in ("route_id", "station_id"):
            value = getattr(self, key)
            if value is not None:
                payload[key] = str(value)
        return payload


@dataclass(frozen=True)
class ParsedMissionPlan:
    """通过严格 schema、但还未绑定任务身份的计划载荷。"""

    version: int
    skills: Tuple[MissionSkill, ...]
    normalization: Optional[str] = None

    def canonical(self) -> Dict[str, Any]:
        return {
            "version": int(self.version),
            "skills": [skill.as_dict() for skill in self.skills],
        }


@dataclass(frozen=True)
class MissionRequest:
    """一次规划请求：当前图像、语言任务、允许技能与可追溯观测身份。

    ``frame`` 是当前 RGB（uint8, H, W, 3）。请求**不包含**障碍物真值
    （``truth_*``）；那些字段只用于评估和 ``mock`` 基线。
    """

    mission_id: str
    instruction: str
    observation_id: str
    observation_timestamp: float
    frame: Any
    route_progress_m: float
    speed_mps: float
    state: MissionState = MissionState.WAITING_FOR_PLAN
    recent_events: Tuple[str, ...] = ()
    allowed_skills: Tuple[str, ...] = ("go_forward", "stop")
    route_ids: Tuple[str, ...] = ()
    station_ids: Tuple[str, ...] = ()
    history: Any = None
    min_distance_m: float = MISSION_MIN_DISTANCE_M
    max_distance_m: float = MISSION_MAX_DISTANCE_M


@dataclass(frozen=True)
class PlannerOutput:
    """规划器原始输出与来源身份；解析器只消费 ``text``。"""

    text: str
    planner_type: str
    model_id: Optional[str] = None
    model_revision: Optional[str] = None
    prompt_version: Optional[str] = None
    model_commit_hash: Optional[str] = None
    runtime_versions: Optional[Dict[str, str]] = None
    started_at_wall: Optional[float] = None
    ended_at_wall: Optional[float] = None
    error: Optional[str] = None
    decode_config: Optional[Dict[str, Any]] = field(default=None)
    cuda_max_memory_mb: Optional[float] = None
    input_metadata: Optional[Dict[str, Any]] = None

    @property
    def latency_ms(self) -> Optional[float]:
        if self.started_at_wall is None or self.ended_at_wall is None:
            return None
        return max(0.0, (self.ended_at_wall - self.started_at_wall) * 1000.0)


@dataclass(frozen=True)
class ValidatedMissionPlan:
    """绑定任务身份、可以交给执行器的合法计划。"""

    mission_id: str
    plan_id: str
    revision: int
    planner_type: str
    payload: ParsedMissionPlan
    source_observation_id: str
    source_observation_timestamp: float
    model_id: Optional[str] = None
    model_revision: Optional[str] = None
    prompt_version: Optional[str] = None
    model_commit_hash: Optional[str] = None
    validation_status: str = "valid"
    parser_version: str = MISSION_PARSER_VERSION
    normalization: Optional[str] = None

    @property
    def skills(self) -> Tuple[MissionSkill, ...]:
        return self.payload.skills

    def as_dict(self) -> Dict[str, Any]:
        return {
            "mission_id": self.mission_id,
            "plan_id": self.plan_id,
            "revision": int(self.revision),
            "planner_type": self.planner_type,
            "source_observation_id": self.source_observation_id,
            "source_observation_timestamp": self.source_observation_timestamp,
            "model_id": self.model_id,
            "model_revision": self.model_revision,
            "model_commit_hash": self.model_commit_hash,
            "prompt_version": self.prompt_version,
            "validation_status": self.validation_status,
            "parser_version": self.parser_version,
            "normalization": self.normalization,
            "plan": self.payload.canonical(),
        }


def _reject_duplicate_pairs(pairs: Sequence[Tuple[str, Any]]) -> Dict[str, Any]:
    result: Dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise PlanParseError("duplicate_key", f"重复键 {key!r}")
        result[key] = value
    return result


def _reject_constant(token: str) -> Any:
    raise PlanParseError("non_finite", f"不允许非有限数 {token!r}")


def _is_finite_number(value: Any) -> bool:
    # bool 是 int 的子类，必须显式拒绝 True/False 冒充距离。
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (OverflowError, ValueError):
        # 超大整数转 float 会溢出；按非法距离拒绝，而不是让解析器崩掉。
        return False


class MissionPlanParser:
    """严格解析模型/文件文本为 ``ParsedMissionPlan``。"""

    def __init__(
        self,
        min_distance_m: float = MISSION_MIN_DISTANCE_M,
        max_distance_m: float = MISSION_MAX_DISTANCE_M,
    ) -> None:
        if not math.isfinite(float(min_distance_m)) or not math.isfinite(float(max_distance_m)):
            raise ValueError("距离上下界必须是有限数")
        if min_distance_m <= 0.0 or max_distance_m <= min_distance_m:
            raise ValueError("距离上下界必须为正且 max > min")
        self.min_distance_m = float(min_distance_m)
        self.max_distance_m = float(max_distance_m)

    def parse(self, text: str) -> ParsedMissionPlan:
        raw = self._strip_text(text)
        try:
            data = json.loads(
                raw,
                object_pairs_hook=_reject_duplicate_pairs,
                parse_constant=_reject_constant,
            )
        except PlanParseError:
            raise
        except json.JSONDecodeError as exc:
            raise PlanParseError("invalid_json", f"JSON 解析失败: {exc}") from exc
        return self._validate_payload(data)

    def _strip_text(self, text: Any) -> str:
        if not isinstance(text, str):
            raise PlanParseError("not_text", "计划原文必须是字符串")
        raw = text.lstrip("\ufeff").strip()
        if not raw:
            raise PlanParseError("empty_text", "计划原文为空")
        if len(raw) > MAX_PLAN_TEXT_CHARS:
            raise PlanParseError("too_long", f"计划原文超过 {MAX_PLAN_TEXT_CHARS} 字符")
        if raw.startswith("```"):
            match = _FENCE.match(raw)
            if match is None:
                raise PlanParseError(
                    "fence", "只允许整段文本被一对代码围栏包住，且围栏外不能有其它内容"
                )
            raw = match.group(1).strip()
            if not raw or "```" in raw:
                raise PlanParseError("fence", "代码围栏内容为空或仍含围栏")
        return raw

    def _validate_payload(self, data: Any) -> ParsedMissionPlan:
        if not isinstance(data, dict):
            raise PlanParseError("not_object", "计划顶层必须是 JSON 对象")
        unknown = set(data) - _TOP_LEVEL_FIELDS
        if unknown:
            raise PlanParseError("unknown_field", f"未知顶层字段: {sorted(unknown)}")

        version = data.get("version")
        if type(version) is not int or version != 1:
            raise PlanParseError("version", "version 必须是整数 1")

        skills = data.get("skills")
        if not isinstance(skills, list) or not skills:
            raise PlanParseError("empty_skills", "skills 必须是非空列表")
        if (
            len(skills) == 2
            and isinstance(skills[0], dict)
            and skills[0].get("name") == "go_forward"
            and isinstance(skills[1], dict)
            and skills[1].get("name") == "stop"
        ):
            forward = self._validate_payload({"version": version, "skills": [skills[0]]})
            self._validate_payload({"version": version, "skills": [skills[1]]})
            return ParsedMissionPlan(
                version=1,
                skills=forward.skills,
                normalization=REDUNDANT_TERMINAL_STOP_REMOVED,
            )
        if len(skills) != 1:
            if not all(
                isinstance(item, dict) and item.get("name") in ROUTE_SKILLS
                for item in skills
            ):
                raise PlanParseError(
                    "multiple_skills",
                    "go_forward/stop 保持单技能；多技能计划只允许有序路线技能",
                )
            parsed = [
                self._validate_payload({"version": version, "skills": [item]})
                for item in skills
            ]
            return ParsedMissionPlan(
                version=1,
                skills=tuple(item.skills[0] for item in parsed),
            )

        item = skills[0]
        if not isinstance(item, dict):
            raise PlanParseError("schema", "skills[0] 必须是对象")
        name = item.get("name")
        if not isinstance(name, str) or not name:
            raise PlanParseError("schema", "skills[0].name 必须是非空字符串")
        if name not in _SKILL_FIELDS:
            raise PlanParseError("unsupported_skill", f"未知技能 {name!r}")

        allowed_fields = _SKILL_FIELDS[name]
        unknown = set(item) - allowed_fields
        if unknown:
            raise PlanParseError("unknown_field", f"技能 {name} 不接受字段 {sorted(unknown)}")

        if name == "stop":
            return ParsedMissionPlan(version=1, skills=(MissionSkill(name="stop"),))

        if name == "follow_route":
            route_id = item.get("route_id")
            if not isinstance(route_id, str) or not route_id.strip():
                raise PlanParseError("bad_route", "follow_route.route_id 必须是非空字符串")
            return ParsedMissionPlan(
                version=1,
                skills=(MissionSkill(name="follow_route", route_id=route_id.strip()),),
            )

        if name == "stop_at_station":
            station_id = item.get("station_id")
            if not isinstance(station_id, str) or not station_id.strip():
                raise PlanParseError(
                    "bad_station", "stop_at_station.station_id 必须是非空字符串"
                )
            dwell = item.get("dwell_s", DEFAULT_STATION_DWELL_S)
            if not _is_finite_number(dwell) or float(dwell) < 0.0:
                raise PlanParseError("bad_dwell", "stop_at_station.dwell_s 必须是非负有限数")
            radius = item.get("stop_radius_m", DEFAULT_STATION_STOP_RADIUS_M)
            if not _is_finite_number(radius) or float(radius) <= 0.0:
                raise PlanParseError(
                    "bad_stop_radius", "stop_at_station.stop_radius_m 必须是正有限数"
                )
            return ParsedMissionPlan(
                version=1,
                skills=(
                    MissionSkill(
                        name="stop_at_station",
                        station_id=station_id.strip(),
                        dwell_s=float(dwell),
                        stop_radius_m=float(radius),
                    ),
                ),
            )

        distance = item.get("distance_m")
        if not _is_finite_number(distance):
            raise PlanParseError("bad_distance", "go_forward.distance_m 必须是有限数值")
        distance = float(distance)
        if distance < self.min_distance_m or distance > self.max_distance_m:
            raise PlanParseError(
                "distance_out_of_range",
                f"distance_m={distance} 不在 [{self.min_distance_m}, {self.max_distance_m}]",
            )
        return ParsedMissionPlan(
            version=1,
            skills=(MissionSkill(name="go_forward", distance_m=distance),),
        )


class MissionValidator:
    """把解析后的计划绑定到任务身份、观测来源和规划器 provenance。"""

    def __init__(
        self,
        max_observation_age_s: float = MISSION_MAX_PLAN_OBSERVATION_AGE_S,
    ) -> None:
        if max_observation_age_s <= 0.0:
            raise ValueError("计划观测有效期必须为正数")
        self.max_observation_age_s = float(max_observation_age_s)

    def validate(
        self,
        parsed: ParsedMissionPlan,
        request: MissionRequest,
        output: PlannerOutput,
        *,
        mission_id: str,
        plan_id: str,
        revision: int = 1,
        accepted_at_s: Optional[float] = None,
    ) -> ValidatedMissionPlan:
        if not mission_id or not isinstance(mission_id, str):
            raise PlanParseError("mission_id", "mission_id 必须由运行器显式提供")
        if not plan_id or not isinstance(plan_id, str):
            raise PlanParseError("plan_id", "plan_id 必须由运行器显式提供")
        if request.mission_id != mission_id:
            raise PlanParseError("mission_mismatch", "计划请求的 mission_id 与当前任务不一致")
        if type(revision) is not int or revision < 1:
            raise PlanParseError("revision", "revision 必须是正整数")
        if output.planner_type not in ("json", "qwen"):
            raise PlanParseError("planner_type", f"未知规划器类型 {output.planner_type!r}")
        if output.error:
            raise PlanParseError("planner_error", f"规划器返回错误: {output.error}")
        if not request.observation_id:
            raise PlanParseError("observation", "计划必须绑定来源观测 ID")
        if not math.isfinite(float(request.observation_timestamp)):
            raise PlanParseError("observation", "来源观测时刻必须是有限数")

        if accepted_at_s is not None:
            age = float(accepted_at_s) - float(request.observation_timestamp)
            if age < -1e-6:
                raise PlanParseError("observation_clock", "计划接受时刻早于来源观测")
            if age > self.max_observation_age_s:
                raise PlanParseError(
                    "stale_observation",
                    f"计划来源观测年龄 {age:.3f}s 超过 {self.max_observation_age_s}s",
                )

        if output.planner_type == "qwen" and not output.model_id:
            raise PlanParseError("missing_model_identity", "Qwen 计划必须记录模型身份")

        for skill in parsed.skills:
            if skill.name not in request.allowed_skills:
                raise PlanParseError(
                    "unsupported_skill", f"当前任务不允许技能 {skill.name!r}"
                )
            if skill.name == "go_forward":
                assert skill.distance_m is not None
                if (
                    skill.distance_m < request.min_distance_m
                    or skill.distance_m > request.max_distance_m
                ):
                    raise PlanParseError(
                        "distance_out_of_range",
                        f"distance_m={skill.distance_m} 不在任务允许范围",
                    )
            if skill.name == "follow_route" and skill.route_id not in request.route_ids:
                raise PlanParseError(
                    "unknown_route", f"路线 {skill.route_id!r} 不在当前路线库"
                )
            if (
                skill.name == "stop_at_station"
                and skill.station_id not in request.station_ids
            ):
                raise PlanParseError(
                    "unknown_station", f"站点 {skill.station_id!r} 不在当前站点库"
                )

        return ValidatedMissionPlan(
            mission_id=mission_id,
            plan_id=plan_id,
            revision=revision,
            planner_type=output.planner_type,
            payload=parsed,
            source_observation_id=request.observation_id,
            source_observation_timestamp=float(request.observation_timestamp),
            model_id=output.model_id,
            model_revision=output.model_revision,
            prompt_version=output.prompt_version,
            model_commit_hash=output.model_commit_hash,
            normalization=parsed.normalization,
        )


def plans_equal(left: ParsedMissionPlan, right: ParsedMissionPlan) -> bool:
    """规范化后比较技能和参数，不比较原始空格/键顺序。"""
    return left.canonical() == right.canonical()
