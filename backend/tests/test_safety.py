import numpy as np
import pytest

from openteleop.safety.limits import (
    CommandRejected,
    RateLimiter,
    SequenceGuard,
    clamp_to_limits,
    clamp_to_workspace,
    rate_limit,
)


def test_joint_limits_clamp_and_flag() -> None:
    lo, hi = np.array([-1.0, 0.0]), np.array([1.0, 2.0])
    c = clamp_to_limits(np.array([1.5, -0.1]), lo, hi)
    assert c.clamped and np.allclose(c.value, [1.0, 0.0])
    assert not clamp_to_limits(np.array([0.5, 1.0]), lo, hi).clamped


@pytest.mark.parametrize("bad", [np.nan, np.inf, -np.inf])
def test_non_finite_rejected(bad: float) -> None:
    with pytest.raises(CommandRejected) as e:
        clamp_to_limits(np.array([0.0, bad]), np.zeros(2) - 1, np.ones(2))
    assert e.value.code == "non_finite"
    with pytest.raises(CommandRejected):
        clamp_to_workspace(np.array([0.0, 0.0, bad]), -np.ones(3), np.ones(3))


def test_velocity_limit() -> None:
    out = rate_limit(np.zeros(2), np.array([1.0, -1.0]), np.array([2.0, 0.5]), 0.01)
    assert np.allclose(out, [0.02, -0.005])


def test_stale_and_reordered_commands_rejected() -> None:
    g = SequenceGuard()
    g.accept(0)
    g.accept(5)
    for s in (5, 3):
        with pytest.raises(CommandRejected) as e:
            g.accept(s)
        assert e.value.code == "stale_command"


def test_rate_limiter() -> None:
    rl = RateLimiter(rate_hz=10, burst=2)
    assert rl.allow(0.0) and rl.allow(0.0) and not rl.allow(0.0)
    assert rl.allow(0.1)  # one token refilled after 100 ms
