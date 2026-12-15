"""Runtime driving the (UNTESTED) SO-101 hardware adapter against the FAKE LeRobot follower.

Checks the hardware code path: twin mirroring, velocity-limited setpoints through LeRobot's
per-step clamp, IK on hardware, refusals of sim-only features, and disconnects. It says
nothing about the real arm (no real bus, no real dynamics)."""

import math

import numpy as np
import pytest

from openteleop.adapters.fake_follower import FakeSO101Follower
from openteleop.adapters.so101_lerobot import ENABLE_ENV, So101LerobotAdapter
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


START_DEG = {
    "shoulder_pan": 10.0,
    "shoulder_lift": -40.0,
    "elbow_flex": 35.0,
    "wrist_flex": 70.0,
    "wrist_roll": 0.0,
    "gripper": 50.0,
}


@pytest.fixture
def hw(monkeypatch: pytest.MonkeyPatch) -> tuple[Runtime, FakeSO101Follower, Clock]:
    monkeypatch.setenv(ENABLE_ENV, "so101")
    clock = Clock()
    holder: dict[str, FakeSO101Follower] = {}

    def factory(port: str, name: str, max_rel: float) -> FakeSO101Follower:
        holder["f"] = FakeSO101Follower(port, name, max_rel, start_deg=dict(START_DEG), clock=clock)
        return holder["f"]

    adapter = So101LerobotAdapter("fake", activate=True, follower_factory=factory)
    rt = Runtime("so101", "cubes")
    rt.load("so101", "cubes", hardware=adapter)
    return rt, holder["f"], clock


def _ticks(rt: Runtime, clock: Clock, n: int) -> None:
    for _ in range(n):
        clock.t += rt.control_dt
        rt.tick()


def test_load_mirrors_the_arm_and_starts_from_where_it_is(hw: tuple[Runtime, FakeSO101Follower, Clock]) -> None:
    rt, fake, _ = hw
    assert fake.connected and rt.hw is not None and not rt.simulated
    q = rt.adapter.get_state().q
    expected = np.radians([START_DEG[m] for m in So101LerobotAdapter.MOTORS])  # identity placeholder calibration
    assert np.allclose(q, expected) and np.allclose(rt.goal_q, q) and np.allclose(rt.cmd_q, q)
    assert rt.gripper_goal[0] == pytest.approx(0.5)  # 50 % with the placeholder 0..100 % mapping
    caps = rt.capabilities_dict()
    assert caps["simulated"] is False and caps["backend"] == "hardware:so101_lerobot" and caps["cameras"] == []
    assert caps["hardware"]["untested"] is True and "unvalidated_calibration" in caps["hardware"]["optional"]
    assert caps["scene"] == "empty" and rt.adapter.object_ids == []  # no fictional objects next to a real arm
    # The twin's end effector is forward kinematics of the measured joints.
    rt.ik["arm"].set_context(rt.adapter.data.qpos)
    p_fk, _ = rt.ik["arm"].fk(q)
    assert np.allclose(rt.adapter.get_state().ee_pos[0], p_fk, atol=1e-9)


def test_joint_target_reaches_the_arm_through_both_limiters(hw: tuple[Runtime, FakeSO101Follower, Clock]) -> None:
    rt, fake, clock = hw
    rt.set_armed(True)
    rt.joint_targets(1, {"shoulder_pan": math.radians(60.0)})
    prev = rt.cmd_q.copy()
    for _ in range(300):  # 3 s
        clock.t += rt.control_dt
        rt.tick()
        assert np.all(np.abs(rt.cmd_q - prev) <= rt.vmax * rt.control_dt + 1e-12)  # runtime velocity limit
        prev = rt.cmd_q.copy()
    assert fake.present["shoulder_pan"] == pytest.approx(60.0, abs=0.05)
    assert rt.adapter.get_state().q[0] == pytest.approx(math.radians(60.0), abs=1e-3)  # twin mirrors


def test_cartesian_target_on_hardware(hw: tuple[Runtime, FakeSO101Follower, Clock]) -> None:
    rt, _, clock = hw
    rt.set_armed(True)
    p0 = rt.adapter.get_state().ee_pos[0]
    target = p0 + np.array([0.02, -0.03, -0.02])
    rep = rt.cartesian_target(1, target.tolist(), None, "test")
    assert rep.result.status == "converged"
    _ticks(rt, clock, 300)
    # No gravity or compliance in the fake: the measured EE reaches the IK target closely.
    assert np.linalg.norm(rt.adapter.get_state().ee_pos[0] - target) < 2e-3


def test_sim_only_features_are_refused(hw: tuple[Runtime, FakeSO101Follower, Clock]) -> None:
    rt, _, _ = hw
    for call in (rt.reset, lambda: rt.start_task("pick_place_red")):
        with pytest.raises(CommandRejected) as e:
            call()
        assert e.value.code == "not_on_hardware"
    rt.start_recording()
    ep_rec = rt.recorder
    assert ep_rec is not None and ep_rec.meta["simulated"] is False and ep_rec.meta["cameras"] == []
    ep = rt.stop_recording()
    with pytest.raises(CommandRejected) as e:
        rt.start_playback(ep, "state")
    assert e.value.code == "not_on_hardware"


def test_stop_holds_measured_and_switch_disconnects(hw: tuple[Runtime, FakeSO101Follower, Clock]) -> None:
    rt, fake, clock = hw
    rt.set_armed(True)
    rt.joint_targets(
        1, {"shoulder_pan": math.radians(-45.0)}
    )  # (elbow to 80 deg here would put the jaw ~12 mm into the floor)
    _ticks(rt, clock, 20)
    rt.stop()
    held = rt.adapter.get_state().q.copy()
    assert not rt.armed and np.allclose(rt.goal_q, held)
    _ticks(rt, clock, 100)
    assert np.allclose(rt.adapter.get_state().q, held, atol=math.radians(5.0) + 1e-9)  # at most one clamp step
    rt.load("franka_panda", "cubes")
    assert not fake.connected and rt.hw is None and rt.simulated


def test_wrong_robot_hardware_is_rejected(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv(ENABLE_ENV, "so101")
    adapter = So101LerobotAdapter("fake", activate=True, follower_factory=lambda p, n, m: FakeSO101Follower(p, n, m))
    rt = Runtime("so101", "cubes")
    with pytest.raises(ValueError):
        rt.load("franka_panda", "cubes", hardware=adapter)


def test_fake_follower_applies_lerobot_clamp() -> None:
    clock = Clock()
    f = FakeSO101Follower(max_relative_target_deg=5.0, clock=clock, speed_deg_s=1000.0)
    f.connect(calibrate=False)
    sent = f.send_action({"shoulder_pan.pos": 30.0})
    assert sent["shoulder_pan.pos"] == pytest.approx(5.0)  # clamped to +5 deg from present 0
    clock.t += 1.0
    assert f.get_observation()["shoulder_pan.pos"] == pytest.approx(5.0)
    with pytest.raises(RuntimeError):
        FakeSO101Follower(clock=clock).connect(calibrate=True)  # never runs interactive calibration


def test_collision_checks_protect_the_hardware_path(hw: tuple[Runtime, FakeSO101Follower, Clock]) -> None:
    """The twin mirrors the measured arm, so colliding commands are refused before reaching the bus."""
    rt, fake, clock = hw
    rt.set_armed(True)
    _ticks(rt, clock, 5)
    sent_before = len(fake.actions)
    goal_before = rt.goal_q.copy()
    with pytest.raises(CommandRejected) as e:  # every joint at its upper limit: lower arm into the shoulder
        rt.joint_targets(1, {n: hi for n, hi in zip(rt.robot.arm_joints, rt.adapter.upper)})
    assert e.value.code == "collision"
    assert np.array_equal(rt.goal_q, goal_before)
    _ticks(rt, clock, 50)
    held = np.radians([START_DEG[m] for m in So101LerobotAdapter.MOTORS])
    assert np.allclose(rt.adapter.get_state().q, held, atol=1e-6)  # the arm did not move
    assert len(fake.actions) > sent_before  # (setpoints keep streaming: holding position, not silence)
