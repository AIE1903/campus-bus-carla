"""规划器共同接口与结构化 JSON 规划器。

JSON 规划器是显式对照/回退入口：它不从图像做判断，也不伪装成实时 VLM。
运行器必须把它的 run 标成 ``planner_type=json`` 和 ``realtime_vlm=false``。
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any, Dict, Optional, Protocol, runtime_checkable

from .schema import MissionRequest, PlannerOutput


class PlannerUnavailable(RuntimeError):
    """规划器依赖/模型不可用；调用方必须失败停车，不能静默换规划器。"""


class PlannerWorkerError(RuntimeError):
    """The model process exited before returning a response."""

    def __init__(self, operation: str, exit_code: Optional[int]) -> None:
        self.exit_code = exit_code
        code = "unknown" if exit_code is None else f"{exit_code} (0x{exit_code & 0xffffffff:08X})"
        super().__init__(f"Qwen worker exited during {operation}, code={code}")


@runtime_checkable
class MissionPlanner(Protocol):
    """任务规划器契约：低频、只产原始计划文本和 provenance。"""

    name: str
    planner_type: str
    requires_image: bool
    prompt_version: Optional[str]

    def ensure_available(self) -> None:
        """启动前检查依赖/文件；不可用抛 ``PlannerUnavailable``。"""
        ...

    def describe(self) -> Dict[str, Any]:
        """写入 run meta 的规划器配置。"""
        ...

    def plan(self, request: MissionRequest) -> PlannerOutput:
        """给定任务请求，返回原始文本与来源信息；解析由调用方负责。"""
        ...


class JsonMissionPlanner:
    """读取显式 ``--mission-file`` 的结构化规划器。"""

    name = "json_mission"
    planner_type = "json"
    requires_image = False
    prompt_version: Optional[str] = None

    def __init__(self, mission_file: Path) -> None:
        self.mission_file = Path(mission_file)
        self._text: Optional[str] = None

    def ensure_available(self) -> None:
        if not self.mission_file.is_file():
            raise PlannerUnavailable(f"找不到 mission 文件: {self.mission_file}")
        # 先读一次，避免 CARLA 启动后才发现文件不可读。
        self._load()

    def _load(self) -> str:
        if self._text is None:
            try:
                self._text = self.mission_file.read_text(encoding="utf-8")
            except OSError as exc:
                raise PlannerUnavailable(
                    f"读取 mission 文件失败: {self.mission_file}: {exc}"
                ) from exc
        return self._text

    def describe(self) -> Dict[str, Any]:
        return {
            "planner_type": self.planner_type,
            "mission_file": str(self.mission_file),
            "realtime_vlm": False,
        }

    def plan(self, request: MissionRequest) -> PlannerOutput:
        started = time.time()
        text = self._load()
        return PlannerOutput(
            text=text,
            planner_type=self.planner_type,
            started_at_wall=started,
            ended_at_wall=time.time(),
        )
