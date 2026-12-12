"""世界设置的纯 Python 测试：同步模式下的物理子步配置。"""

class _FakeSettings:
    def __init__(self, substepping=True, max_substep_delta_time=0.01, max_substeps=10):
        self.substepping = substepping
        self.max_substep_delta_time = max_substep_delta_time
        self.max_substeps = max_substeps
        self.synchronous_mode = False
        self.fixed_delta_seconds = None
        self.no_rendering_mode = False


def test_fit_substepping_raises_max_substeps_for_low_fps():
    from campus_vla.sim.world import fit_substepping

    settings = _FakeSettings()
    assert fit_substepping(settings, 0.2) is True
    # 0.2 <= 0.01 * 20，刚好合规；子步长保持细粒度不变
    assert settings.max_substeps == 20
    assert settings.max_substep_delta_time == 0.01


def test_fit_substepping_leaves_compliant_settings_untouched():
    from campus_vla.sim.world import fit_substepping

    settings = _FakeSettings()
    # fps 20 -> 0.05 s，默认 0.1 s 上限本来就够
    assert fit_substepping(settings, 0.05) is False
    assert settings.max_substeps == 10


def test_fit_substepping_skips_when_substepping_disabled():
    from campus_vla.sim.world import fit_substepping

    settings = _FakeSettings(substepping=False)
    assert fit_substepping(settings, 0.2) is False
    assert settings.max_substeps == 10


def test_fit_substepping_handles_zero_substep_dt():
    from campus_vla.sim.world import fit_substepping

    settings = _FakeSettings(max_substep_delta_time=0.0)
    assert fit_substepping(settings, 0.2) is True
    assert settings.max_substep_delta_time == 0.01
    assert settings.max_substeps == 20
