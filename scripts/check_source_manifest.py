"""核对源码快照与 ``manifest.json`` 是否一致（云端第一步）。

用法::

    python scripts/check_source_manifest.py --manifest frozen/agentfix0754/manifest.json
    python scripts/check_source_manifest.py --manifest ... --json out.json

退出码：0 全部一致；1 有缺失／内容不符／多出文件／补丁不一致；2 清单本身不合法。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.source_freeze import (  # noqa: E402
    format_report,
    load_manifest,
    summarize,
    verify_snapshot,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="核对源码快照清单")
    parser.add_argument("--manifest", required=True, help="manifest.json 路径")
    parser.add_argument("--source", default=None,
                        help="源码目录；默认用 manifest 同级的 source/")
    parser.add_argument("--json", default=None, help="把核对结果写成 JSON")
    parser.add_argument("--quiet", action="store_true", help="只输出结论行")
    args = parser.parse_args()

    manifest_path = Path(args.manifest)
    try:
        manifest = load_manifest(manifest_path)
    except (OSError, ValueError, UnicodeError) as exc:
        print(f"MANIFEST_INVALID {manifest_path}: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2

    source = Path(args.source) if args.source else manifest_path.parent / "source"
    result = verify_snapshot(source, manifest)
    if not args.quiet:
        print(summarize(manifest))
    print(format_report(result))
    if args.json:
        Path(args.json).write_text(
            json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        print(f"RESULT {args.json}")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
