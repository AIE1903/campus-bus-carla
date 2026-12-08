"""Qwen2.5-VL 低频任务规划器。

模型只负责「当前图像 + 自然语言任务 → 受限技能计划」，不输出油门、制动、
转向、坐标或路线点。依赖是可选安装；缺依赖时抛 ``PlannerUnavailable``，由运行器
失败停车并明确提示，不能静默退回 JSON。
"""

from __future__ import annotations

import importlib.util
import json
import time
from typing import Any, Dict, List, Optional

from ..config import MISSION_MAX_DISTANCE_M, MISSION_MIN_DISTANCE_M
from .planner import PlannerUnavailable
from .review import MissionReviewRequest
from .schema import MissionRequest, PlannerOutput

PROMPT_VERSION = "mission-prompt-v6"
DEFAULT_MODEL_ID = "Qwen/Qwen2.5-VL-7B-Instruct"

_REQUIRED_MODULES = ("torch", "transformers", "qwen_vl_utils", "PIL")


def _system_prompt(
    min_distance_m: float,
    max_distance_m: float,
    allowed_skills=("go_forward", "stop"),
    route_ids=(),
    station_ids=(),
) -> str:
    skills = []
    if "go_forward" in allowed_skills:
        skills.append("go_forward(distance_m)：沿当前直道前进指定距离")
    if "stop" in allowed_skills:
        skills.append("stop：保持停车")
    if "follow_route" in allowed_skills:
        skills.append("follow_route(route_id)：沿指定路线到终点")
    if "stop_at_station" in allowed_skills:
        skills.append("stop_at_station(station_id, dwell_s, stop_radius_m)：到站停稳并停留")
    lines = [
        "你是校园自动驾驶系统的任务规划器。你只能输出一个 JSON 对象，不能输出解释、Markdown、代码围栏或多余文字。",
        "可用技能：",
        *[f"{index}. {text}" for index, text in enumerate(skills, 1)],
        f"distance_m 必须在 [{min_distance_m:.1f}, {max_distance_m:.1f}] 米之间。",
        "除有序路线技能外，skills 必须恰好只有 1 项，不能组合多个技能。",
        "go_forward 已包含到目标后自动减速、停车并确认停稳；即使用户说“后停车／停稳／保持静止”，也不要在 go_forward 后追加 stop，否则计划会因 multiple_skills 被拒绝。",
        "只有用户明确要求立即停车、保持停车，或当前道路不可通行时，才单独输出 stop。",
        "只根据当前图像判断道路是否可通行；被车辆、行人或障碍物占用时选择 stop。",
        "不输出坐标、油门、刹车、转向或未列出的技能；不确定时选择 stop。",
    ]
    if route_ids:
        lines.append("可选 route_id：" + ", ".join(route_ids))
    if station_ids:
        lines.append("可选 station_id：" + ", ".join(station_ids))
    if "follow_route" in allowed_skills or "stop_at_station" in allowed_skills:
        lines.append("路线任务可输出多个有序路线技能，但只能使用上面列出的 ID；站点任务完成后才执行下一段。")
    if "stop_at_station" in allowed_skills:
        lines.append("stop_at_station 已包含沿站点所属路线行驶；多站接驳只输出有序的 stop_at_station，不要额外添加 follow_route。")
    lines.extend([
        '输出 go_forward 时，skills 数组到这一项就结束，不得出现第二项。',
        '前进任务示例（用户：向前行驶50米，然后减速停下）：{"version": 1, "skills": [{"name": "go_forward", "distance_m": 50.0}]}',
        '另一前进任务示例（用户：沿当前直道前进100米）：{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}]}',
        '立即停车示例（用户：保持停车，不要起步）：{"version": 1, "skills": [{"name": "stop"}]}',
    ])
    return "\n".join(lines)


class QwenMissionPlanner:
    """Qwen2.5-VL 的惰性加载封装；首次 plan 时才载入权重。"""

    name = "qwen_mission"
    planner_type = "qwen"
    requires_image = True
    prompt_version = PROMPT_VERSION

    def __init__(
        self,
        model_id: str = DEFAULT_MODEL_ID,
        *,
        model_revision: Optional[str] = None,
        device_map: Optional[str] = "auto",
        max_new_tokens: int = 512,
        min_distance_m: float = MISSION_MIN_DISTANCE_M,
        max_distance_m: float = MISSION_MAX_DISTANCE_M,
    ) -> None:
        if min_distance_m <= 0.0 or max_distance_m <= min_distance_m:
            raise ValueError("距离上下界必须为正且 max > min")
        self.model_id = str(model_id)
        self.model_revision = model_revision
        self.device_map = device_map
        self.max_new_tokens = int(max_new_tokens)
        self.min_distance_m = float(min_distance_m)
        self.max_distance_m = float(max_distance_m)
        self._model: Any = None
        self._processor: Any = None
        self._model_commit_hash: Optional[str] = None
        self._model_name_or_path: Optional[str] = None
        self._runtime_versions: Dict[str, str] = {}
        self.last_output: Optional[PlannerOutput] = None

    # ------------------------------------------------------------ 依赖与加载

    def ensure_available(self) -> None:
        missing = [
            name for name in _REQUIRED_MODULES
            if importlib.util.find_spec(name) is None
        ]
        if missing:
            raise PlannerUnavailable(
                "Qwen 规划器缺少依赖: "
                + ", ".join(missing)
                + "。请先安装 requirements-qwen.txt；或使用 --planner json 跑结构化对照。"
            )

    def _load(self) -> None:
        if self._model is not None and self._processor is not None:
            return
        self.ensure_available()
        import torch
        try:
            from transformers import AutoProcessor, Qwen2_5_VLForConditionalGeneration
        except ImportError as exc:
            raise PlannerUnavailable(
                "当前 transformers 没有 Qwen2.5-VL 支持，请升级 transformers"
            ) from exc

        dtype = torch.float16 if torch.cuda.is_available() else torch.float32
        model_kwargs: Dict[str, Any] = {"torch_dtype": dtype}
        if self.device_map:
            model_kwargs["device_map"] = self.device_map
        if self.model_revision:
            model_kwargs["revision"] = self.model_revision
        self._model = Qwen2_5_VLForConditionalGeneration.from_pretrained(
            self.model_id, **model_kwargs
        )

        processor_kwargs: Dict[str, Any] = {}
        if self.model_revision:
            processor_kwargs["revision"] = self.model_revision
        self._processor = AutoProcessor.from_pretrained(self.model_id, **processor_kwargs)
        config = getattr(self._model, "config", None)
        self._model_commit_hash = getattr(config, "_commit_hash", None)
        self._model_name_or_path = (
            getattr(config, "name_or_path", None)
            or getattr(self._processor, "name_or_path", None)
        )
        self._runtime_versions = self._collect_runtime_versions()

    @staticmethod
    def _collect_runtime_versions() -> Dict[str, str]:
        versions: Dict[str, str] = {}
        try:
            import torch

            versions["torch"] = str(torch.__version__)
        except Exception:  # noqa: BLE001 - 版本诊断不能影响规划
            pass
        try:
            import transformers

            versions["transformers"] = str(transformers.__version__)
        except Exception:  # noqa: BLE001
            pass
        try:
            from importlib import metadata

            versions["qwen-vl-utils"] = metadata.version("qwen-vl-utils")
        except Exception:  # noqa: BLE001
            pass
        return versions

    # ------------------------------------------------------------ prompt

    def build_messages(self, request: MissionRequest) -> List[Dict[str, Any]]:
        """构造 Qwen chat messages；测试可直接检查文本部分。"""
        if request.frame is None:
            raise PlannerUnavailable("Qwen 规划需要当前图像，request.frame 为空")
        from PIL import Image
        import numpy as np

        def pil_image(frame):
            array = np.asarray(frame)
            if array.ndim != 3 or array.shape[2] != 3:
                raise ValueError("历史图像必须是 (H, W, 3) RGB")
            return Image.fromarray(array.astype(np.uint8, copy=False))

        history = request.history
        entries = tuple(history.entries) if history is not None else ()
        if len(entries) > 4:
            raise ValueError("Qwen 历史最多接受 4 帧")
        if entries:
            current = entries[-1]
            if current.observation_id != request.observation_id:
                raise ValueError("历史最后一帧 observation_id 与当前请求不一致")
            if abs(float(current.observation.timestamp) - float(request.observation_timestamp)) > 1e-6:
                raise ValueError("历史最后一帧时刻与当前请求不一致")
            if not np.array_equal(np.asarray(request.frame), np.asarray(current.observation.frame)):
                raise ValueError("历史最后一帧图像与当前请求不一致")

        user_content = []
        if entries:
            user_content.append({
                "type": "text",
                "text": "图像按 oldest→newest 排列；每帧文字给出 observation_id 和相对当前时刻。",
            })
            for entry in entries:
                user_content.append({
                    "type": "text",
                    "text": "%s | t=%+.3fs" % (
                        entry.observation_id,
                        float(entry.observation.timestamp) - float(request.observation_timestamp),
                    ),
                })
                user_content.append({"type": "image", "image": pil_image(entry.observation.frame)})
        else:
            user_content.append({"type": "image", "image": pil_image(request.frame)})
        user_content.append({"type": "text", "text": str(request.instruction)})

        return [
            {
                "role": "system",
                "content": [{
                    "type": "text",
                    "text": _system_prompt(
                        request.min_distance_m,
                        request.max_distance_m,
                        request.allowed_skills,
                        request.route_ids,
                        request.station_ids,
                    ),
                }],
            },
            {"role": "user", "content": user_content},
        ]

    # ------------------------------------------------------------ 推理

    def plan(self, request: MissionRequest) -> PlannerOutput:
        started = time.time()
        self._load()
        text = self._generate(request)
        ended = time.time()
        output = PlannerOutput(
            text=str(text),
            planner_type=self.planner_type,
            model_id=self.model_id,
            model_revision=self.model_revision,
            prompt_version=self.prompt_version,
            model_commit_hash=self._model_commit_hash,
            runtime_versions=dict(self._runtime_versions),
            started_at_wall=started,
            ended_at_wall=ended,
            decode_config={
                "do_sample": False,
                "max_new_tokens": self.max_new_tokens,
            },
            cuda_max_memory_mb=self._cuda_max_memory_mb(),
            input_metadata={
                "image_count": (
                    len(request.history.entries)
                    if request.history is not None and request.history.entries else 1
                ),
                "history": (
                    request.history.metadata()
                    if request.history is not None and request.history.entries else None
                ),
            },
        )
        self.last_output = output
        return output

    def _generate(self, request: MissionRequest) -> str:
        return self._generate_messages(self.build_messages(request), self.max_new_tokens)

    def build_review_messages(self, request: MissionReviewRequest) -> List[Dict[str, Any]]:
        from PIL import Image
        import numpy as np

        frame = np.asarray(request.frame)
        if frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError("任务反馈需要当前 RGB 图像")
        system = (
            "你是校巴任务监督器。车辆正在保持制动。依据乘客任务、执行事件、当前状态、"
            "前视图和可用 BEV 目标作一次任务级决定。"
            "只有 acknowledge 可选时，确认任务终态并选择 acknowledge。"
            "continue 只申请继续剩余的既定技能，低层安全层仍会检查。"
            "front_safety 是最新有效的前视障碍适配器判定：clear 表示规则检查过目标（含前视画面里的）"
            "后不要求制动，caution 表示请求减速，blocked 表示请求停车，unknown 表示当前没有可靠判定。"
            "front_safety.note 与 object_* 字段给出规则对具体目标的结论：类别、距离、横向位置、"
            "以及目标是否在本车道内。"
            "wait 是有界建议：它保持制动并等待场景变化，到期后由安全层裁决，"
            "安全层判定可通行时会继续。选 wait 必须能指名一个与起步冲突的具体目标，"
            "并说明它为什么与 front_safety 的结论不同。"
            "正常停站交接时，front_safety 为 clear 且车身 30 m 内 BEV 没有具体冲突，选 continue 进入下一站；"
            "图像里远处或不在本车道内的车辆、正常停稳、BEV 空列表，都不是单独等待的理由。"
            "如有车道内占用、行人或车辆的动作可能与起步冲突、或当前阻挡未解除，"
            "选 wait 等待新观测，任务无法完成时可选 abort。BEV 空列表不能单独证明净空。"
            "acknowledge 只确认已暂停或任务终态，不解除人工暂停。"
            "只能输出一个合法 JSON 对象，恰好包含 decision 字段。"
            "可选值：" + ", ".join(request.allowed_decisions)
        )
        context = json.dumps(
            {"instruction": request.instruction, **request.context}, ensure_ascii=False, allow_nan=False,
        )
        return [
            {"role": "system", "content": [{"type": "text", "text": system}]},
            {"role": "user", "content": [
                {"type": "image", "image": Image.fromarray(frame.astype(np.uint8, copy=False))},
                {"type": "text", "text": context},
            ]},
        ]

    def review(self, request: MissionReviewRequest) -> str:
        self._load()
        return self._generate_messages(self.build_review_messages(request), min(self.max_new_tokens, 48))

    def _generate_messages(self, messages: List[Dict[str, Any]], max_new_tokens: int) -> str:
        from qwen_vl_utils import process_vision_info

        text = self._processor.apply_chat_template(
            messages, tokenize=False, add_generation_prompt=True
        )
        image_inputs, video_inputs = process_vision_info(messages)
        inputs = self._processor(
            text=[text],
            images=image_inputs,
            videos=video_inputs,
            padding=True,
            return_tensors="pt",
        )
        inputs = inputs.to(self._model.device)
        generated = self._model.generate(
            **inputs,
            max_new_tokens=max_new_tokens,
            do_sample=False,
        )
        trimmed = [
            output[len(input_ids):]
            for input_ids, output in zip(inputs.input_ids, generated)
        ]
        return self._processor.batch_decode(
            trimmed,
            skip_special_tokens=True,
            clean_up_tokenization_spaces=False,
        )[0]

    def _cuda_max_memory_mb(self) -> Optional[float]:
        try:
            import torch

            if not torch.cuda.is_available():
                return None
            return round(torch.cuda.max_memory_allocated() / (1024.0 * 1024.0), 1)
        except Exception:  # noqa: BLE001 - 资源诊断不能影响规划结果
            return None

    def describe(self) -> Dict[str, Any]:
        return {
            "planner_type": self.planner_type,
            "model_id": self.model_id,
            "model_revision": self.model_revision,
            "model_commit_hash": self._model_commit_hash,
            "model_name_or_path": self._model_name_or_path,
            "prompt_version": self.prompt_version,
            "device_map": self.device_map,
            "max_new_tokens": self.max_new_tokens,
            "decode": {"do_sample": False},
            "distance_limits_m": [self.min_distance_m, self.max_distance_m],
            "runtime_versions": dict(self._runtime_versions),
            "realtime_vlm": True,
        }
