import mujoco
import numpy as np
import pytest

from openteleop.kinematics.ik import IkSolver
from openteleop.robots.registry import ROBOTS, ArmSpec, RobotSpec
from openteleop.simulation.scene import build_scene

ARMS = [(r, a) for r in ROBOTS.values() for a in r.arms]
ARM_IDS = [f"{r.id}/{a.id}" for r, a in ARMS]


def _solver(r: RobotSpec, a: ArmSpec) -> tuple[IkSolver, mujoco.MjModel]:
    m = build_scene(r, "empty").model
    s = IkSolver(m, a.ee_site, a.joints)
    s.set_context(m.qpos0.copy())
    return s, m


def _sample_q(s: IkSolver, rng: np.random.Generator) -> np.ndarray:
    # Stay 10% inside limits so targets are genuinely reachable.
    span = s.upper - s.lower
    return rng.uniform(s.lower + 0.1 * span, s.upper - 0.1 * span)


@pytest.mark.parametrize(("r", "a"), ARMS, ids=ARM_IDS)
def test_fk_of_ik_solution_hits_target(r: RobotSpec, a: ArmSpec) -> None:
    """Round trip: target = FK(q_true); solve from a perturbed seed; FK(q_ik) ~= target."""
    s, _ = _solver(r, a)
    rng = np.random.default_rng(0)
    failures = 0
    n = 50
    for _ in range(n):
        q_true = _sample_q(s, rng)
        p, quat = s.fk(q_true)
        seed = np.clip(q_true + rng.normal(0, 0.3, q_true.shape), s.lower, s.upper)
        res = s.solve(seed, p, quat if a.ik_mode == "pose" else None)
        if res.status != "converged":
            failures += 1
            continue
        p_ik, quat_ik = s.fk(res.q)
        assert np.linalg.norm(p_ik - p) < 1e-3
        assert np.all(res.q >= s.lower - 1e-9) and np.all(res.q <= s.upper + 1e-9)
        if a.ik_mode == "pose":
            # |<q1,q2>| = cos(theta/2); 0.01 rad tolerance.
            assert abs(float(np.dot(quat_ik, quat))) > np.cos(0.005)
    # Local solver from a 0.3 rad perturbed seed: demand a high success rate, not 100%.
    assert failures <= 0.1 * n, f"{failures}/{n} reachable targets failed"


@pytest.mark.parametrize(("r", "a"), ARMS, ids=ARM_IDS)
def test_unreachable_target_is_reported_not_faked(r: RobotSpec, a: ArmSpec) -> None:
    s, _ = _solver(r, a)
    res = s.solve(np.array(a.home), np.array([5.0, 0.0, 0.5]))  # metres; far outside any workspace
    assert res.status == "unreachable"
    assert res.position_error > 1.0
    assert np.all(res.q >= s.lower - 1e-9) and np.all(res.q <= s.upper + 1e-9)


def test_nan_target_rejected() -> None:
    r = ROBOTS["so101"]
    s, _ = _solver(r, r.arms[0])
    res = s.solve(np.array(r.arms[0].home), np.array([np.nan, 0.0, 0.1]))
    assert res.status == "invalid"


def test_small_target_motion_gives_small_joint_motion() -> None:
    """Seeding with the previous solution must keep successive solutions continuous."""
    r = ROBOTS["franka_panda"]
    s, _ = _solver(r, r.arms[0])
    q = np.array(r.arms[0].home)
    p, quat = s.fk(q)
    for k in range(50):
        target = p + np.array([0.0, 0.002 * k, 0.0])  # 2 mm steps
        res = s.solve(q, target, quat)
        assert res.status == "converged"
        assert np.max(np.abs(res.q - q)) < 0.05
        q = res.q


def _pitch(s: IkSolver, q: np.ndarray, axis: int) -> float:
    s.fk(q)
    return float(np.degrees(np.arcsin(s.data.site_xmat[s.site_id].reshape(3, 3)[2, axis])))


def test_so101_drag_holds_gripper_pitch() -> None:
    """Regression: a 10 cm drag in each direction used to tilt the SO-101 gripper 15-33 deg (the
    minimum-norm step spreads translation over the wrist). The null-space task holds the pitch
    without costing position accuracy."""
    r = ROBOTS["so101"]
    a = r.arms[0]
    assert a.approach_axis is not None
    s, m = _solver(r, a)
    s = IkSolver(m, a.ee_site, a.joints, hold_axis=a.approach_axis, locked=a.ik_locked_joints)
    q0 = np.array(a.home)
    p0, _ = s.fk(q0)
    pitch0 = _pitch(s, q0, a.approach_axis)
    roll = a.joints.index("wrist_roll")
    for d in ([0.1, 0, 0], [0, 0.1, 0], [0, -0.1, 0], [0, 0, -0.06]):
        q = q0.copy()
        for k in range(1, 51):
            res = s.solve(q, p0 + np.array(d) * k / 50)
            assert res.status == "converged", (d, k, res)
            q = res.q
        assert abs(_pitch(s, q, a.approach_axis) - pitch0) < 0.5, d
        assert q[roll] == q0[roll], d  # locked: a drag never spins the wrist


def test_commanded_pitch_is_reached_and_position_keeps_priority() -> None:
    r = ROBOTS["so101"]
    a = r.arms[0]
    assert a.approach_axis is not None
    s, _ = _solver(r, a)
    s.hold_axis = a.approach_axis
    q0 = np.array(a.home)
    target = np.array([0.22, 0.03, 0.03])  # low, in front: a top-down grasp height
    res = s.solve(q0, target, hold_value=float(np.sin(np.radians(-80.0))))
    assert res.status == "converged" and res.position_error < 1e-3
    assert abs(_pitch(s, res.q, a.approach_axis) + 80.0) < 0.5
    # Unachievable pitch (straight up at that point): position still converges, pitch yields.
    res = s.solve(q0, target, hold_value=1.0)
    assert res.status == "converged" and res.position_error < 1e-3
