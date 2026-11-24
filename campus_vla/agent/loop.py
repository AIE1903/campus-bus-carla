"""闭环主循环：tick → 观测 → VLA → 控制。

为什么第一版就要有异步推理：

    VLA 单次推理 0.3–3 s，控制步长 20 Hz（50 ms）。同步等模型 = 车直接僵住。
    这里的策略是「保持上一条动作」（hold-last）：模型没回来就沿用上一条，
    回来了就换新的。

这条逻辑必须在换模型之前就位，因为不同模型的延迟能差 10 倍——
等换的时候再补，之前调好的所有参数都会被打乱。

场景运行时（行人横穿等）通过 ``on_tick`` 回调推进：每个仿真步调用一次，
参数是当前仿真时间。这样 loop 不需要知道场景里有什么。
"""

from __future__ import annotations

from concurrent.futures import Future, ThreadPoolExecutor
from typing import Any, Callable, Optional

from ..vla.base import Action, Observation


class AgentLoop:
    """把 CarlaEnv 和 VLAAdapter 接成闭环。"""

    def __init__(
        self,
        env: Any,
        adapter: Any,
        instruction: str = "沿车道行驶，遇到障碍物减速并停车",
        recorder: Any = None,
        max_inference_s: float = 5.0,
        on_tick: Optional[Callable[[float], None]] = None,
    ) -> None:
        self.env = env
        self.adapter = adapter
        self.instruction = instruction
        self.recorder = recorder
        self.max_inference_s = max_inference_s
        self.on_tick = on_tick

    def _safe_act(self, obs: Observation) -> Action:
        """模型抛异常不应该让车继续跑：兜底为全力刹车。"""
        try:
            return self.adapter.act(obs).clamped()
        except Exception:  # noqa: BLE001 - 这里就是要吞掉一切模型异常
            return Action(brake=1.0, intent="STOP")

    def run(self, duration_s: float = 60.0, stop_when=None) -> dict:
        """跑满 duration_s 秒仿真时间（或 stop_when() 为真），返回统计 dict。"""
        self.adapter.reset(self.instruction)

        start = self.env.world_time
        action = Action()                     # 静止起步
        speeds: list[float] = []
        frames = collisions = vla_calls = held = 0

        with ThreadPoolExecutor(max_workers=1) as pool:
            future: Optional[Future] = None

            while self.env.world_time - start < duration_s:
                applied = action              # 本帧真正执行的动作
                result = self.env.tick(applied)

                frames += 1
                speeds.append(result.speed_mps)
                collisions += int(result.collision)

                if self.on_tick is not None:
                    self.on_tick(result.timestamp)

                if self.recorder is not None:
                    self.recorder.write(result, applied)

                # 上一帧发出去的推理回来了吗？回来就换动作
                if future is not None and future.done():
                    action = future.result(timeout=self.max_inference_s)
                    future = None
                    vla_calls += 1
                elif future is not None:
                    held += 1

                # 空闲时发新推理（同一时刻最多一个在飞）
                if future is None:
                    obs = Observation(
                        timestamp=result.timestamp,
                        frame=result.frame,
                        speed_mps=result.speed_mps,
                        instruction=self.instruction,
                        extra={
                            # ★ 这是真值，只有 mock 允许吃。真模型不许看，
                            #   否则等于开卷考试（见 docs/vla-contract.md）。
                            "truth_distance_m": result.truth_distance_m,
                            "truth_in_corridor": result.truth_in_corridor,
                            # ★ 相机离地高度。单目测距 d = f*H/(v-v_horizon)
                            #   里的 H 就是它：装在挡风玻璃上还是贴地车头，
                            #   这个值差一倍，测出来的距离就差一倍。
                            "camera_height_m": self.env.camera_height_m,
                            "camera_pitch_deg": self.env.camera_pitch_deg,
                        },
                    )
                    future = pool.submit(self._safe_act, obs)

                if stop_when is not None and stop_when():
                    break

        duration = self.env.world_time - start
        return {
            "frames": frames,
            "duration_s": round(duration, 2),
            "mean_speed_mps": round(sum(speeds) / len(speeds), 3) if speeds else 0.0,
            "max_speed_mps": round(max(speeds), 3) if speeds else 0.0,
            "collisions": collisions,
            "vla_calls": vla_calls,
            "held_frames": held,
            "progress_m": round(self.env.progress_m, 1),
        }
