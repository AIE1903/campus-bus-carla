"""One spawned model host for initial planning and execution reviews."""

from __future__ import annotations

import faulthandler
import multiprocessing
import os
import sys
import threading
import traceback
from contextlib import nullcontext
from pathlib import Path

from .planner import PlannerUnavailable, PlannerWorkerError


WORKER_LOG_NAME = "qwen-worker.log"


def _exit_with_parent(sentinel) -> None:
    from multiprocessing.connection import wait

    wait([sentinel])
    os._exit(1)


def _serve(planner, connection, log_path: Path | None) -> None:
    parent = multiprocessing.parent_process()
    if parent is not None:
        threading.Thread(target=_exit_with_parent, args=(parent.sentinel,), daemon=True).start()
    log_context = log_path.open("a", encoding="utf-8", buffering=1) if log_path else nullcontext(sys.stderr)
    with connection, log_context as log:
        faulthandler.enable(file=log)
        print(f"Qwen worker started pid={os.getpid()}", file=log, flush=True)
        try:
            while True:
                operation, request = connection.recv()
                request_id = getattr(request, "review_id", None) or request.mission_id
                print(f"start {operation} {request_id}", file=log, flush=True)
                try:
                    output = planner.plan(request) if operation == "plan" else planner.review(request)
                except Exception as exc:  # Report Python errors without killing the vehicle-control process.
                    traceback.print_exc(file=log)
                    connection.send(("error", (type(exc).__name__, str(exc))))
                else:
                    print(f"finish {operation} {request_id}", file=log, flush=True)
                    connection.send(("ok", output))
        except (EOFError, BrokenPipeError):
            pass
        finally:
            faulthandler.disable()


class IsolatedMissionPlanner:
    """Reuse warm weights on the main thread of a process with no CARLA state."""

    def __init__(self, planner) -> None:
        self._planner = planner
        self.name = planner.name
        self.planner_type = planner.planner_type
        self.requires_image = planner.requires_image
        self.prompt_version = planner.prompt_version
        self.log_path: Path | None = None
        self._context = multiprocessing.get_context("spawn")
        self._lifecycle_lock = threading.Lock()
        self._request_lock = threading.Lock()
        self._process = None
        self._connection = None
        self._closed = False
        self._restarts = 0

    def ensure_available(self) -> None:
        self._planner.ensure_available()

    def describe(self) -> dict:
        return {
            **self._planner.describe(),
            "worker_mode": "spawn_main_thread",
            "worker_log": WORKER_LOG_NAME,
            "worker_restarts": self._restarts,
        }

    def _worker(self):
        with self._lifecycle_lock:
            if self._closed:
                raise PlannerUnavailable("Qwen worker is closed")
            if self._process is None:
                parent, child = self._context.Pipe()
                process = self._context.Process(
                    target=_serve, args=(self._planner, child, self.log_path),
                    name="qwen-mission", daemon=True,
                )
                try:
                    process.start()
                except BaseException:
                    parent.close()
                    raise
                finally:
                    child.close()
                self._process, self._connection = process, parent
            return self._process, self._connection

    def _retire_worker(self, process) -> None:
        # Closing the host releases a caller blocked in recv without taking the RPC lock.
        with self._lifecycle_lock:
            if process is not self._process or process is None:
                return
            if process.is_alive():
                process.terminate()
            process.join(timeout=1.0)
            if process.is_alive():
                process.kill()
                process.join(timeout=1.0)
            self._connection.close()
            self._process = self._connection = None

    def _request(self, operation: str, request):
        with self._request_lock:
            while True:
                process, connection = self._worker()
                try:
                    connection.send((operation, request))
                    status, payload = connection.recv()
                except (EOFError, OSError) as exc:
                    process.join(timeout=0.5)
                    failure = PlannerWorkerError(operation, process.exitcode)
                    self._retire_worker(process)
                    if self.log_path is not None:
                        with self.log_path.open("a", encoding="utf-8") as log:
                            print(failure, file=log)
                    if operation == "review" and not self._closed and self._restarts == 0:
                        self._restarts += 1
                        continue
                    raise failure from exc
                if status == "ok":
                    return payload
                error_name, message = payload
                if error_name == "PlannerUnavailable":
                    raise PlannerUnavailable(message)
                raise RuntimeError(f"Qwen {operation}: {error_name}: {message}")

    def plan(self, request):
        return self._request("plan", request)

    def review(self, request) -> str:
        return self._request("review", request)

    def close(self) -> None:
        with self._lifecycle_lock:
            self._closed = True
            process = self._process
        self._retire_worker(process)
