"""把一批校园验收 run 收成证据 ZIP（含哈希），失败 run 同样保留。

用法::

    python scripts/pack_campus_evidence.py --batch-id campus-integrated_20261206_101500_ab12cd `
        --source-manifest frozen/agentfix0754/manifest.json `
        --preflight evidence/preflight.json --video evidence/screen.mp4 `
        --screenshots evidence/shots --out evidence

    python scripts/pack_campus_evidence.py --run runs/xxx --run runs/yyy --tag manual

默认不收逐帧／推理图片（体积大）；确需时加 ``--include-images``。
批次内的 run 目录按 ``manifest.json`` 里的 ``run_id`` 自动找，找不到记进
``index.json`` 的 failures，不会静默跳过。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.config import RUNS_DIR  # noqa: E402
from campus_vla.evidence import pack_evidence  # noqa: E402


def _runs_from_batch(batch_dir: Path) -> tuple[list[Path], list[str]]:
    manifest_path = batch_dir / "manifest.json"
    missing: list[str] = []
    if not manifest_path.is_file():
        return [], [f"批次清单不存在: {manifest_path}"]
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    runs: list[Path] = []
    for case in manifest.get("cases") or []:
        run_id = case.get("run_id")
        if not run_id:
            continue
        candidate = Path(RUNS_DIR) / run_id
        if (candidate / "summary.json").is_file() or (candidate / "meta.json").is_file():
            runs.append(candidate)
        else:
            missing.append(f"{run_id}（case={case.get('id')}）目录或产物缺失")
    return runs, missing


def main() -> int:
    parser = argparse.ArgumentParser(description="打包校园验收证据")
    parser.add_argument("--batch-id", action="append", default=[],
                        help="runs/batches/<batch_id>，可多次给")
    parser.add_argument("--run", action="append", default=[], help="额外指定 run 目录（可多次）")
    parser.add_argument("--tag", default=None, help="证据标识；默认用 batch_id 或时间戳")
    parser.add_argument("--out", default="evidence", help="输出目录（默认 evidence/）")
    parser.add_argument("--source-manifest", default=None, help="冻结源码 manifest.json")
    parser.add_argument("--preflight", default=None, help="预检报告 JSON")
    parser.add_argument("--video", default=None, help="录屏文件")
    parser.add_argument("--screenshots", default=None, help="关键截图目录")
    parser.add_argument("--include-images", action="store_true", help="连同逐帧／推理图片一起收")
    parser.add_argument("--notes", default=None, help="一句话说明这一轮的范围")
    args = parser.parse_args()

    batch_dirs: list[Path] = []
    run_dirs = [Path(item) for item in args.run]
    missing: list[str] = []
    for batch_code in args.batch_id:
        batch_dir = Path(RUNS_DIR) / "batches" / batch_code
        if not batch_dir.is_dir():
            parser.error(f"批次目录不存在: {batch_dir}")
        batch_dirs.append(batch_dir)
        auto_runs, batch_missing = _runs_from_batch(batch_dir)
        run_dirs.extend(auto_runs)
        missing.extend(batch_missing)
    if not run_dirs:
        parser.error("没有任何可打包的 run（--batch-id/--run 都为空或产物缺失）")

    tag = args.tag or (args.batch_id[0] if args.batch_id else "campus_evidence")
    out = Path(args.out)
    index = pack_evidence(
        tag=tag,
        out_dir=out,
        run_dirs=run_dirs,
        batch_dirs=batch_dirs,
        source_manifest=Path(args.source_manifest) if args.source_manifest else None,
        preflight_report=Path(args.preflight) if args.preflight else None,
        video=Path(args.video) if args.video else None,
        screenshots=Path(args.screenshots) if args.screenshots else None,
        include_images=args.include_images,
        notes=args.notes,
    )
    index["missing_runs"] = missing
    (out / tag / "index.json").write_text(
        json.dumps(index, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )

    print(f"runs     : {len(run_dirs)}")
    for item in index["runs"]:
        print(
            "  - {run_id}: state={mission_state} succeeded={mission_succeeded} "
            "collision={collision} missing={missing}".format(**item)
        )
    for text in missing:
        print(f"  [缺失] {text}")
    print(f"ZIP      : {index['zip']['path']}")
    print(f"SHA-256  : {index['zip']['sha256']}")
    print(f"SIZE     : {index['zip']['size']} 字节")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
