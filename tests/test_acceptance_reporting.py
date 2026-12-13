"""验收汇总表的纯 Python 测试：md 的碰撞数必须和 CSV 同口径。

CSV 的 ``collision`` 列是「碰撞传感器为真的帧数」（83 / 81 / 95 …），不是 0/1
布尔量。汇总曾经用 ``in (1, "1", True)`` 过滤它，真实值一个都匹配不上，于是
``acceptance.md`` 的碰撞列恒为 0、和同一份 CSV 自相矛盾 —— 不报错，但报告里的
数字是假的。这里钉住「md 的碰撞帧数 == CSV 原值」。

不需要 CARLA、不需要跑仿真：直接喂行给 ``write_reports``。
"""
import csv
import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
SCRIPT = ROOT / "scripts" / "run_acceptance.py"


def load_acceptance():
    spec = importlib.util.spec_from_file_location("run_acceptance_reporting", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def acceptance():
    return load_acceptance()


def _row(acceptance, **overrides):
    row = {field: "" for field in acceptance.FIELDS}
    row.update(overrides)
    return row


def _table(md: str):
    """把 md 里第一张表解析成 {组名: {列名: 单元格}}。"""
    lines = [line for line in md.splitlines() if line.startswith("|")]
    header = [cell.strip() for cell in lines[0].strip("|").split("|")]
    body = {}
    for line in lines[2:]:  # lines[1] 是 |---|---| 分隔行
        cells = [cell.strip() for cell in line.strip("|").split("|")]
        body[cells[0]] = dict(zip(header, cells))
    return header, body


# 83 是实机 CSV 里的真实量级；"83" 是重读 CSV（DictReader 全是字符串）的形态。
@pytest.mark.parametrize("collision", [83, "83"])
def test_markdown_collision_column_matches_csv_frame_count(
        acceptance, tmp_path: Path, collision):
    rows = [
        _row(acceptance, case_id="cross_v3_d20", group="crossing", scheme="rule",
             status="valid", collision=collision),
        _row(acceptance, case_id="lead_medium", group="lead", scheme="rule",
             status="valid", collision=0),
    ]
    acceptance.write_reports(rows, tmp_path)

    md = (tmp_path / "acceptance.md").read_text(encoding="utf-8")
    assert "碰撞帧数" in md, "表头必须写清单位/含义，别让人读成独立撞击次数"
    _, body = _table(md)
    assert body["crossing"]["碰撞帧数"] == "83", "碰撞帧 83 被写成了 0"
    assert body["lead"]["碰撞帧数"] == "0"

    with (tmp_path / "acceptance.csv").open(encoding="utf-8-sig", newline="") as handle:
        csv_collision = {r["case_id"]: r["collision"] for r in csv.DictReader(handle)}
    assert csv_collision["cross_v3_d20"] == "83"
    # 核心断言：md 与 CSV 是同一个数，不是两套口径。
    assert body["crossing"]["碰撞帧数"] == csv_collision["cross_v3_d20"]
