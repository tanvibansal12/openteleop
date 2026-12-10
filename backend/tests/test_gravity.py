"""Controller-side gravity feed-forward (ALOHA): removes servo sag without altering physics."""

import dataclasses

import mujoco
import numpy as np
import pytest

from openteleop.control.gravity import GravityFeedforward
from openteleop.robots import registry
from openteleop.runtime.runtime import Runtime


def _static_drift_mm(rt: Runtime, seconds: float = 3.0) -> float:
    h = rt.adapter.get_state().ee_pos.copy()
    for _ in range(int(seconds / rt.control_dt)):
        rt.tick()
    return float(1000 * np.max(np.linalg.norm(rt.adapter.get_state().ee_pos - h, axis=1)))


@pytest.fixture
def aloha_without_ff(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setitem(registry.ROBOTS, "aloha", dataclasses.replace(registry.ALOHA, gravity_feedforward=False))


def test_feedforward_removes_sag() -> None:
    rt = Runtime("aloha", "cubes")
    assert rt.adapter.gravity_ff is not None
    assert _static_drift_mm(rt) < 0.5
    assert np.max(np.abs(rt.adapter.get_state().q - rt.cmd_q)) < 1e-3


def test_physics_still_has_gravity(aloha_without_ff: None) -> None:
    """Same model without the controller feature sags: gravity was never removed from the physics."""
    rt = Runtime("aloha", "cubes")
    assert rt.adapter.gravity_ff is None
    assert not np.any(rt.adapter.model.body_gravcomp > 0)
    assert _static_drift_mm(rt) > 10.0


def test_ctrl_matches_closed_form() -> None:
    """For a plain position servo, ctrl = q_cmd + g(q_cmd) / kp with g from inverse dynamics."""
    rt = Runtime("aloha", "cubes")
    a = rt.adapter
    ff = a.gravity_ff
    assert ff is not None
    rng = np.random.default_rng(0)
    q = rng.uniform(a.lower * 0.5, a.upper * 0.5)
    m = a.model
    d = mujoco.MjData(m)
    d.qpos[:] = a.data.qpos
    d.qpos[a.arm_qadr] = q
    mujoco.mj_forward(m, d)  # qvel = 0 -> qfrc_bias is pure gravity
    g = d.qfrc_bias[a.arm_vadr]
    kp = m.actuator_gainprm[a.arm_act, 0]
    np.testing.assert_allclose(ff.ctrl(a.data.qpos, q), q + g / kp, atol=1e-12)


def test_rejects_non_position_actuators() -> None:
    """Panda's gripper actuator drives a tendon: the feed-forward model does not apply to it."""
    rt = Runtime("franka_panda", "cubes")
    m = rt.adapter.model
    act = np.array([rt.adapter.grip_act[0]])
    with pytest.raises(ValueError):
        GravityFeedforward(m, rt.adapter.arm_qadr[:1], rt.adapter.arm_vadr[:1], act)


def test_command_replay_stays_exact_with_feedforward() -> None:
    rt = Runtime("aloha", "cubes")
    rt.set_armed(True)
    rt.start_recording()
    p = rt.adapter.get_state().ee_pos[0]
    for k in range(120):
        rt.cartesian_target(k + 1, (p + [0.0005 * k, 0.0, -0.0003 * k]).tolist(), None, "test", "left")
        rt.tick()
    ep = rt.stop_recording()
    rt.start_playback(ep, "command")
    while not rt.playback.done:  # type: ignore[union-attr]
        rt.tick()
    st = rt.playback.status()  # type: ignore[union-attr]
    assert st["max_q_divergence"] == 0.0 and st["max_object_divergence"] == 0.0
    rt.stop_playback()
