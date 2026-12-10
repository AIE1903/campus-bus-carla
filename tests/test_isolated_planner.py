"""Exercise the real spawn/pipe lifecycle without loading model weights."""

import os
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import pytest

from campus_vla.mission.isolated_planner import IsolatedMissionPlanner
from campus_vla.mission.planner import PlannerWorkerError


class WorkerProbe:
    name = "probe"
    planner_type = "qwen"
    requires_image = True
    prompt_version = "test"

    def __init__(self, marker: Path, behavior: str = "normal") -> None:
        self.marker = marker
        self.behavior = behavior
        self.plan_calls = 0

    def ensure_available(self):
        pass

    def describe(self):
        return {}

    def plan(self, request):
        self.plan_calls += 1
        return os.getpid(), threading.current_thread() is threading.main_thread()

    def review(self, request):
        if self.behavior == "exit" or (
            self.behavior == "exit_once" and not self.marker.exists()
        ):
            self.marker.touch()
            os._exit(47)
        if self.behavior == "hang":
            self.marker.touch()
            time.sleep(30.0)
        return os.getpid(), self.plan_calls, threading.current_thread() is threading.main_thread()


def _planner(tmp_path, behavior="normal"):
    planner = IsolatedMissionPlanner(WorkerProbe(tmp_path / "marker", behavior))
    planner.log_path = tmp_path / "qwen-worker.log"
    return planner


def test_planning_and_review_use_one_spawned_main_thread(tmp_path):
    planner = _planner(tmp_path)
    try:
        request = SimpleNamespace(mission_id="m-test")
        pid, main_thread = planner.plan(request)
        assert main_thread and pid != os.getpid()
        assert planner.review(request) == (pid, 1, True)
        assert planner.review(request) == (pid, 1, True)
    finally:
        planner.close()
    assert "finish review" in planner.log_path.read_text(encoding="utf-8")


@pytest.mark.parametrize("recovers", [True, False])
def test_worker_exit_restarts_at_most_once_and_retains_exit_code(tmp_path, recovers):
    planner = _planner(tmp_path, "exit_once" if recovers else "exit")
    try:
        request = SimpleNamespace(mission_id="m-test")
        pid, _ = planner.plan(request)
        if recovers:
            restarted_pid, _, main_thread = planner.review(request)
            assert main_thread and restarted_pid != pid
        else:
            with pytest.raises(PlannerWorkerError, match="0x0000002F") as error:
                planner.review(request)
            assert error.value.exit_code == 47
        assert planner.describe()["worker_restarts"] == 1
    finally:
        planner.close()
    assert "Qwen worker exited during review, code=47" in planner.log_path.read_text(encoding="utf-8")


def test_close_terminates_a_hung_model_without_leaking_the_rpc_caller(tmp_path):
    planner = _planner(tmp_path, "hang")
    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            future = pool.submit(planner.review, SimpleNamespace(mission_id="m-test"))
            marker = tmp_path / "marker"
            deadline = time.monotonic() + 8.0
            while not marker.exists() and time.monotonic() < deadline:
                time.sleep(0.01)
            assert marker.exists()
        finally:
            planner.close()
        with pytest.raises(PlannerWorkerError):
            future.result(timeout=2.0)
