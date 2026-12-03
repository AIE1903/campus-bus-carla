"""运行清单中的源码版本信息。"""

from __future__ import annotations

import subprocess
from pathlib import Path
from typing import Dict

ROOT = Path(__file__).resolve().parents[1]


def git_state() -> Dict[str, object]:
    try:
        commit = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
            timeout=2,
        ).stdout.strip()
        dirty = bool(subprocess.run(
            ["git", "status", "--porcelain"],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
            timeout=2,
        ).stdout.strip())
        return {"code_commit": commit, "code_dirty": dirty}
    except (OSError, subprocess.SubprocessError):
        return {"code_commit": None, "code_dirty": None}
