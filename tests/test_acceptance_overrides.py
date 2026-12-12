"""验收基础设施的纯 Python 测试：场景覆盖、前车减速曲线。"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla import scenarios  # noqa: E402
from campus_vla.sim.scenario import ScriptedLead  # noqa: E402


def test_apply_overrides_sets_nested_and_indexed_fields():
    spec = {"ego": {"initial_speed_mps": 5}, "targets": [{"offset_m": 41}, {"trigger_ego_progress_m": 28}]}
    out = scenarios.apply_overrides(spec, ["ego.initial_speed_mps=3", "targets[1].trigger_ego_progress_m=25"])
    assert out["ego"]["initial_speed_mps"] == 3
    assert out["targets"][1]["trigger_ego_progress_m"] == 25
    # 原 dict 不被修改
    assert spec["ego"]["initial_speed_mps"] == 5


def test_apply_overrides_parses_yaml_scalars():
    spec = {"targets": [{"decel_mps2": None}]}
    out = scenarios.apply_overrides(spec, ["targets[0].decel_mps2=3.0"])
    assert out["targets"][0]["decel_mps2"] == 3.0


def test_apply_overrides_rejects_missing_equals():
    with pytest.raises(ValueError):
        scenarios.apply_overrides({}, ["ego.initial_speed_mps"])


def test_scripted_lead_reaches_zero_at_stop_with_target_decel():
    lead = ScriptedLead(actor=None, speed_mps=4.0, stop_s=6.0, release_s=18.0, decel_mps2=3.0)
    v0 = lead._speed_at(0.0)
    peak = 0.0
    prev = v0
    for step in range(1, 601):
        t = step * 0.01
        speed = lead._speed_at(t)
        peak = max(peak, (prev - speed) / 0.01)
        prev = speed
    assert v0 == pytest.approx(4.0)
    assert lead._speed_at(6.0) == pytest.approx(0.0, abs=0.05)
    assert peak == pytest.approx(3.0, abs=0.2)


def test_scripted_lead_resumes_after_release():
    lead = ScriptedLead(actor=None, speed_mps=4.0, stop_s=6.0, release_s=18.0, decel_mps2=3.0)
    assert lead._speed_at(10.0) == pytest.approx(0.0)
    assert lead._speed_at(18.5) == pytest.approx(1.5, abs=0.05)
    assert lead._speed_at(25.0) == pytest.approx(4.0)


def test_scripted_lead_without_decel_keeps_old_binary_behaviour():
    lead = ScriptedLead(actor=None, speed_mps=4.0, stop_s=6.0, release_s=18.0)
    assert lead._speed_at(5.9) == pytest.approx(4.0)
    assert lead._speed_at(6.1) == pytest.approx(0.0)
    assert lead._speed_at(18.1) == pytest.approx(4.0)


def test_acceptance_runner_decodes_child_output_as_utf8():
    """回归：子进程被注入 PYTHONIOENCODING=utf-8，父进程必须显式按 utf-8 解码。

    中文 Windows 上系统默认编码是 GBK，``subprocess.run(..., text=True)`` 会用它解码，
    遇到子进程输出的中文直接抛 UnicodeDecodeError（发生在 _readerthread 里，主流程看不到），
    结果是整段输出被丢弃、csv 里只剩 300 字尾巴，排查时极容易误判成仿真器问题。
    """
    source = (ROOT / "scripts" / "run_acceptance.py").read_text(encoding="utf-8")
    start = source.index("subprocess.run(")
    call = source[start:start + 400]
    assert 'encoding="utf-8"' in call, "run_acceptance.py 的 subprocess.run 必须显式指定 encoding"
    assert "errors=" in call, "解码失败要降级而不是抛异常"
