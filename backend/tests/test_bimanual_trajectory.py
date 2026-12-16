"""Waypoint trajectories for several arms at once (ALOHA): one timeline, checked together."""

import numpy as np
import pytest

from openteleop.control.trajectory import Waypoint
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected


def _aloha() -> Runtime:
    rt = Runtime("aloha", "cubes")
    rt.set_armed(True)
    for _ in range(30):
        rt.tick()
    return rt


def _ee(rt: Runtime) -> np.ndarray:
    return rt.adapter.get_state().ee_pos.copy()


def _run(rt: Runtime) -> list[np.ndarray]:
    """Tick to the end of the run; returns the EE positions at every tick."""
    out = []
    while rt.trajectory is not None and rt.trajectory.status == "running":
        rt.tick()
        out.append(_ee(rt))
    for _ in range(100):
        rt.tick()
    return out


def test_both_arms_move_together_and_reach_their_waypoints() -> None:
    rt = _aloha()
    e0 = _ee(rt)
    gl = e0[0] + [0.0, 0.08, -0.05]
    gr = e0[1] + [0.0, -0.06, 0.04]
    plan = rt.plan_paths([("left", [Waypoint(gl)]), ("right", [Waypoint(gr, gripper=0.0)])], 0.05)
    assert plan.arms == ["left", "right"]
    rt.run_trajectory(1, plan)
    path = np.array(_run(rt))
    assert np.array_equal(rt.goal_q, plan.q[-1])  # executes exactly the validated end setpoint
    assert np.linalg.norm(plan.ee[-1, 0] - gl) < 1e-3 and np.linalg.norm(plan.ee[-1, 1] - gr) < 1e-3
    for _ in range(900):  # ALOHA's simulated servos settle slowly: 2.2 -> 1.0 -> 0.14 mm at 1 / 3 / 10 s
        rt.tick()
    e1 = _ee(rt)
    assert np.linalg.norm(e1[0] - gl) < 1e-3 and np.linalg.norm(e1[1] - gr) < 1e-3
    # simultaneous, not one after the other: half-way through, both have moved well along
    mid = path[len(path) // 4]
    assert np.linalg.norm(mid[0] - e0[0]) > 0.01 and np.linalg.norm(mid[1] - e0[1]) > 0.01
    # the right gripper closed on arrival; the left (no event) did not change
    assert rt.gripper_goal[1] == 0.0 and rt.gripper_goal[0] != 0.0
    st = rt.trajectory.status_dict()
    assert st["status"] == "done" and st["reached"] == {"left": 1, "right": 1}


def test_shorter_arm_path_finishes_and_holds() -> None:
    rt = _aloha()
    e0 = _ee(rt)
    short = e0[0] + [0.0, 0.02, 0.0]
    far = [Waypoint(e0[1] + [0.0, 0.08, 0.0]), Waypoint(e0[1] + [0.0, 0.08, -0.08])]
    plan = rt.plan_paths([("left", [Waypoint(short)]), ("right", far)], 0.05)
    left_done = plan.arrivals["left"][-1]
    assert left_done < plan.duration / 2
    sl = rt.adapter.arm_slices["left"]
    after = plan.t >= left_done
    assert np.allclose(plan.q[after][:, sl], plan.q[-1, sl], atol=1e-12)  # holds exactly


def test_paths_safe_alone_but_colliding_together_are_rejected() -> None:
    rt = _aloha()
    e0 = _ee(rt)
    centre = np.array([0.0, e0[0][1], e0[0][2] - 0.05])
    # Each arm alone can reach the centre (the other arm stays home, out of the way) ...
    for arm in ("left", "right"):
        rt.plan_paths([(arm, [Waypoint(centre)])], 0.05)
    # ... but both going there at once would drive the grippers into each other.
    goal = rt.goal_q.copy()
    with pytest.raises(CommandRejected) as e:
        rt.plan_paths([("left", [Waypoint(centre)]), ("right", [Waypoint(centre)])], 0.05)
    assert e.value.code == "trajectory_collision" and "together" in str(e.value)
    assert np.array_equal(rt.goal_q, goal) and rt.trajectory is None


@pytest.mark.parametrize(
    ("robot", "paths"),
    [("aloha", [("left", 1), ("left", 1)]), ("so101", [(None, 1), (None, 1)]), ("aloha", [])],
)
def test_invalid_path_sets_are_rejected(robot: str, paths: list[tuple[str | None, int]]) -> None:
    rt = Runtime(robot, "cubes")
    rt.set_armed(True)
    p = _ee(rt)[0]
    with pytest.raises(CommandRejected) as e:
        rt.plan_paths([(a, [Waypoint(p + [0.0, 0.01, 0.0])] * n) for a, n in paths], 0.05)
    assert e.value.code == "trajectory_invalid"
