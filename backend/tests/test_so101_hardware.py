"""SO-101 hardware adapter skeleton, against a fake LeRobot follower. No hardware involved:
these tests check the gates and the unit conversions, not that the real arm behaves."""

from typing import Any

import numpy as np
import pytest

from openteleop.adapters.base import RobotAdapter
from openteleop.adapters.mujoco_sim import MujocoAdapter
from openteleop.adapters.so101_lerobot import (
    ENABLE_ENV,
    HardwareNotEnabled,
    JointMap,
    So101Calibration,
    So101LerobotAdapter,
)
from openteleop.robots.registry import ROBOTS


class FakeFollower:
    def __init__(self, port: str, name: str, max_rel: float, calibrated: bool = True):
        self.port, self.name, self.max_rel = port, name, max_rel
        self.is_calibrated = calibrated
        self.connected = False
        self.connect_calibrate: bool | None = None
        self.sent: list[dict[str, Any]] = []
        self.obs: dict[str, Any] = {f"{m}.pos": 0.0 for m in So101LerobotAdapter.MOTORS} | {"gripper.pos": 0.0}

    def connect(self, calibrate: bool = True) -> None:
        self.connect_calibrate = calibrate
        self.connected = True

    def disconnect(self) -> None:
        self.connected = False

    def get_observation(self) -> dict[str, Any]:
        return dict(self.obs)

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        self.sent.append(action)
        return action


@pytest.fixture
def enabled(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv(ENABLE_ENV, "so101")


def make(
    calibration: So101Calibration | None = None, calibrated: bool = True
) -> tuple[So101LerobotAdapter, FakeFollower]:
    fakes: list[FakeFollower] = []

    def factory(port: str, name: str, max_rel: float) -> FakeFollower:
        fakes.append(FakeFollower(port, name, max_rel, calibrated))
        return fakes[0]

    ad = So101LerobotAdapter("/dev/fake", activate=True, calibration=calibration, follower_factory=factory)
    return ad, fakes[0]


def test_refuses_without_both_activation_gates(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv(ENABLE_ENV, raising=False)
    with pytest.raises(HardwareNotEnabled):
        So101LerobotAdapter("/dev/fake", activate=True, follower_factory=FakeFollower)
    monkeypatch.setenv(ENABLE_ENV, "so101")
    with pytest.raises(HardwareNotEnabled):
        So101LerobotAdapter("/dev/fake", follower_factory=FakeFollower)  # activate defaults to False
    monkeypatch.setenv(ENABLE_ENV, "1")
    with pytest.raises(HardwareNotEnabled):
        So101LerobotAdapter("/dev/fake", activate=True, follower_factory=FakeFollower)


def test_not_exposed_by_the_server_registry() -> None:
    assert all(b == "mujoco" for r in ROBOTS.values() for b in r.backends)


@pytest.mark.usefixtures("enabled")
def test_connect_never_calibrates_and_requires_existing_calibration() -> None:
    ad, f = make()
    assert f.max_rel == 5.0  # LeRobot's per-step clamp is always on
    with pytest.raises(RuntimeError, match="not connected"):
        ad.get_state()
    ad.connect()
    assert f.connect_calibrate is False
    ad2, f2 = make(calibrated=False)
    with pytest.raises(RuntimeError, match="calibration"):
        ad2.connect()
    assert not f2.connected


@pytest.mark.usefixtures("enabled")
def test_protocol_and_capabilities_flag_untested() -> None:
    ad, _ = make()
    assert isinstance(ad, RobotAdapter)
    caps = ad.capabilities()
    assert caps.simulated is False and caps.backend == "hardware:so101_lerobot"
    assert {"untested", "unvalidated_calibration"} <= caps.optional
    assert [j.name for j in caps.arm_joints] == list(So101LerobotAdapter.MOTORS)


@pytest.mark.usefixtures("enabled")
def test_unit_conversion_round_trip_and_limits() -> None:
    cal = So101Calibration(
        joints={"elbow_flex": JointMap(sign=-1.0, offset=0.1)}, gripper_closed_pct=2.0, gripper_open_pct=80.0
    )
    ad, f = make(cal)
    ad.connect()
    q = np.array([0.3, -1.0, 0.65, 1.2, -0.4])
    a = ad.to_lerobot_action(q, 0.5)
    assert a["shoulder_pan.pos"] == pytest.approx(np.degrees(0.3))
    assert a["elbow_flex.pos"] == pytest.approx(np.degrees(-(0.65 - 0.1)))
    assert a["gripper.pos"] == pytest.approx(41.0)
    q2, opening = ad.from_lerobot_observation(a)
    assert np.allclose(q2, q) and opening == pytest.approx(0.5)
    ad.set_joint_targets(np.array([10.0, -10.0, 0.0, 0.0, 0.0]))  # far outside the limits
    sent = f.sent[-1]
    assert set(sent) == {f"{m}.pos" for m in So101LerobotAdapter.MOTORS}
    assert sent["shoulder_pan.pos"] == pytest.approx(np.degrees(ad.upper[0]))
    assert sent["shoulder_lift.pos"] == pytest.approx(np.degrees(ad.lower[1]))
    with pytest.raises(ValueError):
        ad.set_joint_targets(np.array([np.nan, 0, 0, 0, 0]))
    ad.set_grippers(np.array([2.0]))
    assert f.sent[-1] == {"gripper.pos": pytest.approx(80.0)}


@pytest.mark.usefixtures("enabled")
def test_state_fk_matches_the_simulator_and_stop_holds_measured() -> None:
    ad, f = make()
    ad.connect()
    q = np.array([0.2, -0.8, 0.9, 1.1, 0.3])
    f.obs = {f"{m}.pos": float(np.degrees(v)) for m, v in zip(ad.MOTORS, q)} | {"gripper.pos": 100.0}
    st = ad.get_state()
    sim = MujocoAdapter(ad.robot, "empty")
    sim.data.qpos[sim.arm_qadr] = q
    import mujoco

    mujoco.mj_kinematics(sim.model, sim.data)
    ref = sim.get_state()
    assert np.allclose(st.q, q) and np.allclose(st.ee_pos, ref.ee_pos, atol=1e-12)
    assert np.allclose(np.abs(st.ee_quat), np.abs(ref.ee_quat), atol=1e-9)
    assert st.gripper_q[0] == pytest.approx(ad.gripper.ctrl_open)
    ad.stop()
    assert np.allclose([f.sent[-1][f"{m}.pos"] for m in ad.MOTORS], np.degrees(q))
    with pytest.raises(NotImplementedError):
        ad.reset()
    assert ad.observations() == {}
    ad.disconnect()
    assert not f.connected
