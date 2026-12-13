"""世界设置的纯 Python 测试：同步模式下的物理子步配置。"""

import pytest

class _FakeSettings:
    def __init__(self, substepping=True, max_substep_delta_time=0.01, max_substeps=10):
        self.substepping = substepping
        self.max_substep_delta_time = max_substep_delta_time
        self.max_substeps = max_substeps
        self.synchronous_mode = False
        self.fixed_delta_seconds = None
        self.no_rendering_mode = False


def test_fit_substepping_widens_substep_dt_when_limit_bites():
    """fps 5 时两条约束无法同时满足：子步数顶到 16，子步长放宽到 0.0125。"""
    from campus_vla.sim.world import MAX_SUBSTEPS_LIMIT, fit_substepping

    settings = _FakeSettings()
    assert fit_substepping(settings, 0.2) is True
    assert settings.max_substeps == MAX_SUBSTEPS_LIMIT == 16
    # 0.2 <= 0.0125 * 16，两条约束同时成立
    assert settings.max_substep_delta_time == pytest.approx(0.0125)
    assert settings.max_substep_delta_time * settings.max_substeps >= 0.2


def test_fit_substepping_keeps_fine_substeps_when_they_fit():
    """fps 10 时 0.01 * 16 = 0.16 >= 0.1，子步长不该被牺牲。"""
    from campus_vla.sim.world import fit_substepping

    settings = _FakeSettings()  # 0.01 * 10 = 0.1，本来就刚好合规
    assert fit_substepping(settings, 0.1) is False
    assert settings.max_substep_delta_time == pytest.approx(0.01)
    assert settings.max_substeps == 10


def test_fit_substepping_clamps_out_of_range_server_default():
    """服务端默认 max_substeps=20 已经越界，要压回 16 而不是照抄。"""
    from campus_vla.sim.world import fit_substepping

    settings = _FakeSettings(max_substeps=20)
    assert fit_substepping(settings, 0.05) is True
    assert settings.max_substeps == 16
    assert settings.max_substep_delta_time == pytest.approx(0.01)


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
    # 子步长退回默认 0.01 后仍然算不下 0.2 s，于是按上限 16 放宽到 0.0125
    assert settings.max_substep_delta_time == pytest.approx(0.0125)
    assert settings.max_substeps == 16


class _Vec:
    def __init__(self, x=0.0, y=0.0):
        self.x = x
        self.y = y


class _Loc:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _FakeCarla:
    Location = _Loc
    Transform = staticmethod(lambda loc, rot=None: (loc, rot))


class _FakeWorld:
    """第 N 次 try_spawn_actor 之前一律返回 None，用来模拟落点碰撞。"""

    def __init__(self, succeed_on=0):
        self.succeed_on = succeed_on
        self.calls = []

    def try_spawn_actor(self, blueprint, transform):
        self.calls.append(transform)
        return object() if len(self.calls) > self.succeed_on else None


def test_spawn_with_nudges_returns_actor_on_first_try():
    from campus_vla.sim.world import spawn_with_nudges

    world = _FakeWorld(succeed_on=0)
    actor = spawn_with_nudges(world, _FakeCarla, "bp", _Loc(10, 0, 1), None, _Vec(1, 0))
    assert actor is not None
    assert len(world.calls) == 1
    assert world.calls[0][0].x == 10


def test_spawn_with_nudges_retries_along_forward_axis():
    from campus_vla.sim.world import SPAWN_NUDGES, spawn_with_nudges

    world = _FakeWorld(succeed_on=3)  # 前 3 个落点都判碰撞
    actor = spawn_with_nudges(world, _FakeCarla, "bp", _Loc(10, 0, 1), None, _Vec(1, 0))
    assert actor is not None
    assert len(world.calls) == 4
    # 第三次偏移是 (1.5, 0.5)，沿前向 +x 1.5 m、抬高 0.5 m
    loc = world.calls[3][0]
    assert loc.x == pytest.approx(10 + SPAWN_NUDGES[3][0])
    assert loc.z == pytest.approx(1 + SPAWN_NUDGES[3][1])


def test_spawn_with_nudges_raises_when_all_offsets_collide():
    from campus_vla.sim.world import SPAWN_NUDGES, spawn_with_nudges

    world = _FakeWorld(succeed_on=len(SPAWN_NUDGES))
    with pytest.raises(RuntimeError) as excinfo:
        spawn_with_nudges(world, _FakeCarla, "bp", _Loc(), None, _Vec(1, 0))
    assert "collision" in str(excinfo.value)
    assert len(world.calls) == len(SPAWN_NUDGES)
