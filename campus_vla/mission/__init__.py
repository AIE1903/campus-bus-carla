"""VLM 自然语言任务 Agent：受限技能计划、确定性任务状态机与执行记录。

这一层不改变 ``Observation / Action / VLAAdapter`` 公共契约：模型只在低频
规划时产出受限技能计划，车辆动作仍由确定性执行器和现有安全底座产生。
"""

from .schema import (
    MISSION_CONTRACT_VERSION,
    MISSION_PARSER_VERSION,
    REDUNDANT_TERMINAL_STOP_REMOVED,
    MissionPlanParser,
    MissionRequest,
    MissionSkill,
    MissionState,
    MissionValidator,
    ParsedMissionPlan,
    PlanParseError,
    PlannerOutput,
    ValidatedMissionPlan,
    plans_equal,
)

__all__ = [
    "MISSION_CONTRACT_VERSION",
    "MISSION_PARSER_VERSION",
    "REDUNDANT_TERMINAL_STOP_REMOVED",
    "MissionPlanParser",
    "MissionRequest",
    "MissionSkill",
    "MissionState",
    "MissionValidator",
    "ParsedMissionPlan",
    "PlanParseError",
    "PlannerOutput",
    "ValidatedMissionPlan",
    "plans_equal",
]
