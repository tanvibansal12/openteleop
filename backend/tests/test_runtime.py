import itertools

import numpy as np
import pytest

from openteleop.robots.registry import ROBOTS
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected


@pytest.fixture(params=list(ROBOTS))
def rt(request: pytest.FixtureRequest) -> Runtime:
    return Runtime(request.param, "cubes")


def test_motion_requires_arming(rt: Runtime) -> None:
    with pytest.raises(CommandRejected) as e:
        rt.joint_targets(0, {rt.robot.arm_joints[0]: 0.1})
    assert e.value.code == "not_armed"


def test_reset_is_deterministic(rt: Runtime) -> None:
    def run() -> np.ndarray:
        rt.reset()
        rt.set_armed(True)
        rt.joint_targets(1, {rt.robot.arm_joints[0]: 0.4})
        for _ in range(50):
            rt.tick()
        return rt.adapter.data.qpos.copy()

    a, b = run(), run()
    assert np.array_equal(a, b)  # bitwise: same initial state + same commands


def test_joint_target_is_tracked_by_physics(rt: Runtime) -> None:
    """Actual (simulated) joint position reaches the commanded target under the velocity limit."""
    rt.set_armed(True)
    j = rt.robot.arm_joints[0]
    rt.joint_targets(1, {j: 0.5})
    for _ in range(200):  # 2 s of simulated time
        rt.tick()
    q = rt.adapter.get_state().q
    assert abs(q[0] - 0.5) < 0.02


def test_joint_targets_clamped_to_limits(rt: Runtime) -> None:
    rt.set_armed(True)
    j = rt.robot.arm_joints[0]
    assert rt.joint_targets(1, {j: 100.0}) is True
    assert rt.goal_q[0] == pytest.approx(rt.adapter.upper[0])
    with pytest.raises(CommandRejected):
        rt.joint_targets(2, {"not_a_joint": 0.0})


def test_velocity_limit_respected_per_tick(rt: Runtime) -> None:
    rt.set_armed(True)
    # A large step on every joint (0.5 rad from home), kept collision-free. Every-joint-at-upper-limit
    # used to be the goal here, but on SO-101 and ALOHA that pose is a self-collision (see below).
    home = np.array(rt.robot.home)
    q = rt.adapter.data.qpos.copy()
    goal = None
    for signs in itertools.product((1.0, -1.0), repeat=len(home)):  # deterministic search
        cand = np.clip(home + 0.5 * np.array(signs), rt.adapter.lower, rt.adapter.upper)
        q[rt.adapter.arm_qadr] = cand
        if not rt.collision.check(q):
            goal = cand
            break
    assert goal is not None, "precondition: a collision-free +/-0.5 rad goal exists"
    rt.joint_targets(1, dict(zip(rt.robot.arm_joints, goal.tolist())))
    prev = rt.cmd_q.copy()
    rt.tick()
    assert np.max(np.abs(goal - prev)) > 10 * rt.control_dt * rt.vmax.max()  # a genuinely large step
    assert np.all(np.abs(rt.cmd_q - prev) <= rt.vmax * rt.control_dt + 1e-12)


def test_cartesian_target_reached_in_simulation(rt: Runtime) -> None:
    rt.set_armed(True)
    p0 = rt.adapter.get_state().ee_pos[0]
    target = p0 + np.array([0.0, 0.03, -0.02])
    rep = rt.cartesian_target(1, target.tolist(), None)
    assert rep.result.status == "converged"
    for _ in range(300):
        rt.tick()
    # Steady-state error = position-servo compliance under gravity (SO-101 sags; Panda has
    # physics gravcomp; ALOHA has controller gravity feed-forward). 1 cm bound in sim.
    assert np.linalg.norm(rt.adapter.get_state().ee_pos[0] - target) < 0.01


def test_unreachable_cartesian_reported(rt: Runtime) -> None:
    rt.set_armed(True)
    rep = rt.cartesian_target(1, [0.0, 0.0, 5.0], None)
    assert rep.workspace_clamped  # 5 m is outside the declared workspace box
    rep = rt.cartesian_target(2, [rt.ws_hi[0], rt.ws_hi[1], rt.ws_hi[2]], None)
    assert rep.result.status == "unreachable" and rep.result.position_error > 0.01


def test_stop_disarms_and_holds(rt: Runtime) -> None:
    rt.set_armed(True)
    rt.joint_targets(1, {rt.robot.arm_joints[0]: 1.0})
    for _ in range(10):
        rt.tick()
    rt.stop()
    assert not rt.armed
    held = rt.goal_q.copy()
    for _ in range(50):
        rt.tick()
    assert np.allclose(rt.goal_q, held)
    with pytest.raises(CommandRejected):
        rt.joint_targets(2, {rt.robot.arm_joints[0]: 0.0})


def test_rearm_does_not_resume_old_goal(rt: Runtime) -> None:
    rt.set_armed(True)
    rt.joint_targets(1, {rt.robot.arm_joints[0]: 1.0})
    rt.tick()
    rt.set_armed(False)
    rt.set_armed(True)
    assert np.allclose(rt.goal_q, rt.adapter.get_state().q)


@pytest.mark.parametrize("robot_id", ["so101", "aloha"])
def test_self_colliding_pose_is_refused(robot_id: str) -> None:
    """Every joint at its upper limit puts SO-101's lower arm ~27 mm into the shoulder and ALOHA's
    wrist ~66 mm into its base: the command must be refused and the goal left unchanged."""
    rt = Runtime(robot_id, "cubes")
    rt.set_armed(True)
    before = rt.goal_q.copy()
    with pytest.raises(CommandRejected) as e:
        rt.joint_targets(1, {n: hi for n, hi in zip(rt.robot.arm_joints, rt.adapter.upper)})
    assert e.value.code == "collision" and "self" in str(e.value)
    assert np.array_equal(rt.goal_q, before)


def test_camera_names_are_plain_identifiers() -> None:
    """Camera names become dataset keys (observation.images.<name>): no '/' from mount prefixes."""
    import re

    from openteleop.simulation.scene import build_scene

    for r in ROBOTS.values():
        m = build_scene(r, "empty").model
        names = {m.camera(i).name for i in range(m.ncam)}
        for c in r.cameras:
            assert c in names, f"{r.id}: camera {c} not in the scene"
            assert re.fullmatch(r"[A-Za-z0-9_]+", c), f"{r.id}: camera name {c!r}"
