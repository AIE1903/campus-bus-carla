"""复核一个校园验收 run（不重跑仿真，只读产物）。

用法::

    python scripts/verify_campus_run.py runs/<run_id>
    python scripts/verify_campus_run.py runs/<run_id> --allow-protection watchdog_frames
    python scripts/verify_campus_run.py runs/<batch_id>/... --json out.json

期望从 ``meta.json`` 的 ``required_plan.plan`` 重建（见 ``expected_from_meta``）：
没有 required_plan 的 run 不是校园验收运行，直接拒绝复核，避免把普通直道
run 也判成「校园通过」。

退出码：0 全部通过；1 有断言失败；2 产物缺失／不是校园验收运行。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission import campus_accept  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="复核校园验收 run 产物")
    parser.add_argument("run_dir", help="runs/<run_id> 目录")
    parser.add_argument("--allow-protection", nargs="*", default=None,
                        help="覆盖 meta 中允许的保护介入；缺省使用 run 自带声明")
    parser.add_argument("--json", default=None, help="把断言结果写成 JSON")
    parser.add_argument("--quiet", action="store_true", help="只输出结论行")
    parser.add_argument("--diagnostic", action="store_true",
                        help="该 run 是诊断用例（JSON 任务／非实时 VLM）：按诊断口径复核")
    args = parser.parse_args()

    evidence, read_errors = campus_accept.load_run(Path(args.run_dir))
    if read_errors:
        print("产物不完整：", file=sys.stderr)
        for text in read_errors:
            print(f"  - {text}", file=sys.stderr)
        return 2
    try:
        expected = campus_accept.expected_from_meta(
            evidence.meta,
            allow_protection=(
                None if args.allow_protection is None else tuple(args.allow_protection)
            ),
        )
    except (ValueError, TypeError) as exc:
        print(f"不是校园验收运行: {exc}", file=sys.stderr)
        return 2
    if args.diagnostic:
        expected["diagnostic"] = True

    checks = campus_accept.check_run(
        meta=evidence.meta,
        summary=evidence.summary,
        expected=expected,
        frames=evidence.frames,
        mission_events=evidence.mission_events,
        artifacts=evidence.artifacts,
    )
    ok = campus_accept.all_ok(checks)
    if not args.quiet:
        print(f"run    : {Path(args.run_dir).name}")
        print(f"map    : {evidence.meta.get('map')}")
        print(f"vehicle: {evidence.meta.get('vehicle_dynamics_blueprint')}")
        print(f"plan   : {campus_accept.signature_text(campus_accept.plan_signature(expected['plan']))}")
        print(campus_accept.format_checks(checks))
    print(f"{'PASS' if ok else 'FAIL'} campus acceptance: {Path(args.run_dir).name}")
    if args.json:
        Path(args.json).write_text(
            json.dumps({"ok": ok, "expected": expected, "checks": checks},
                       ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        print(f"RESULT {args.json}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
