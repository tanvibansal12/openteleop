import mujoco
import numpy as np
import pytest

from openteleop.kinematics.ik import IkSolver
from openteleop.robots.registry import ROBOTS
from openteleop.simulation.scene import build_scene


def _solver(robot_id: str) -> tuple[IkSolver, mujoco.MjModel]:
    r = ROBOTS[robot_id]
    m = build_scene(r, "empty").model
    s = IkSolver(m, r.ee_site, r.arm_joints)
    s.set_context(m.qpos0.copy())
    return s, m


def _sample_q(s: IkSolver, rng: np.random.Generator) -> np.ndarray:
    # Stay 10% inside limits so targets are genuinely reachable.
    span = s.upper - s.lower
    return rng.uniform(s.lower + 0.1 * span, s.upper - 0.1 * span)


@pytest.mark.parametrize("robot_id", list(ROBOTS))
def test_fk_of_ik_solution_hits_target(robot_id: str) -> None:
    """Round trip: target = FK(q_true); solve from a perturbed seed; FK(q_ik) ~= target."""
    s, _ = _solver(robot_id)
    r = ROBOTS[robot_id]
    rng = np.random.default_rng(0)
    failures = 0
    n = 50
    for _ in range(n):
        q_true = _sample_q(s, rng)
        p, quat = s.fk(q_true)
        seed = np.clip(q_true + rng.normal(0, 0.3, q_true.shape), s.lower, s.upper)
        res = s.solve(seed, p, quat if r.ik_mode == "pose" else None)
        if res.status != "converged":
            failures += 1
            continue
        p_ik, quat_ik = s.fk(res.q)
        assert np.linalg.norm(p_ik - p) < 1e-3
        assert np.all(res.q >= s.lower - 1e-9) and np.all(res.q <= s.upper + 1e-9)
        if r.ik_mode == "pose":
            # |<q1,q2>| = cos(theta/2); 0.01 rad tolerance.
            assert abs(float(np.dot(quat_ik, quat))) > np.cos(0.005)
    # Local solver from a 0.3 rad perturbed seed: demand a high success rate, not 100%.
    assert failures <= 0.1 * n, f"{failures}/{n} reachable targets failed"


@pytest.mark.parametrize("robot_id", list(ROBOTS))
def test_unreachable_target_is_reported_not_faked(robot_id: str) -> None:
    s, _ = _solver(robot_id)
    q0 = np.array(ROBOTS[robot_id].home)
    res = s.solve(q0, np.array([5.0, 0.0, 0.5]))  # metres; far outside any workspace
    assert res.status == "unreachable"
    assert res.position_error > 1.0
    assert np.all(res.q >= s.lower - 1e-9) and np.all(res.q <= s.upper + 1e-9)


def test_nan_target_rejected() -> None:
    s, _ = _solver("so101")
    res = s.solve(np.array(ROBOTS["so101"].home), np.array([np.nan, 0.0, 0.1]))
    assert res.status == "invalid"


def test_small_target_motion_gives_small_joint_motion() -> None:
    """Seeding with the previous solution must keep successive solutions continuous."""
    s, _ = _solver("franka_panda")
    r = ROBOTS["franka_panda"]
    q = np.array(r.home)
    p, quat = s.fk(q)
    for k in range(50):
        target = p + np.array([0.0, 0.002 * k, 0.0])  # 2 mm steps
        res = s.solve(q, target, quat)
        assert res.status == "converged"
        assert np.max(np.abs(res.q - q)) < 0.05
        q = res.q
