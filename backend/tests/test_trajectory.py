"""Waypoint trajectories: validated before motion, executed exactly, cancellable."""

import numpy as np
import pytest
from test_pick import _hold

from openteleop.control.trajectory import VEL_MARGIN, Waypoint
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected


def _armed(robot_id: str, task: str | None = None) -> Runtime:
    rt = Runtime(robot_id, "cubes")
    if task:
        rt.start_task(task)
    rt.set_armed(True)
    _hold(rt, 0.3)
    return rt


def _cube(rt: Runtime, name: str = "cube_0") -> np.ndarray:
    return rt.adapter.data.xpos[rt.adapter.model.body(name).id].copy()


def _wp(rt: Runtime, p: np.ndarray, gripper: float | None = None) -> Waypoint:
    a = rt.robot.arms[0]
    quat = rt.adapter.get_state().ee_quat[0] if a.ik_mode == "pose" else None
    return Waypoint(np.asarray(p, float), quat, a.top_down_pitch, gripper)


def _run(rt: Runtime, seconds: float = 60.0) -> None:
    assert rt.trajectory is not None
    for _ in range(int(seconds / rt.control_dt)):
        if rt.trajectory.status != "running":
            break
        rt.tick()


@pytest.mark.parametrize("robot_id", ["so101", "franka_panda"])
def test_pick_and_place_by_trajectory_succeeds(robot_id: str) -> None:
    """The whole pick-place task done by one waypoint trajectory (no streaming input)."""
    rt = _armed(robot_id, "pick_place_red")
    c = _cube(rt)
    (zx, zy), _ = rt.robot.place_zone  # type: ignore[misc]
    z = np.array([zx, zy, c[2] + 0.002])
    up = np.array([0.0, 0.0, 0.08])
    wps = [_wp(rt, c + up, 1.0), _wp(rt, c), _wp(rt, c, 0.0), _wp(rt, c + up)]
    wps += [_wp(rt, z + up), _wp(rt, z), _wp(rt, z, 1.0), _wp(rt, z + up)]
    plan = rt.plan_trajectory(None, wps, 0.08)
    rt.run_trajectory(1, plan)
    _run(rt)
    assert rt.trajectory.status == "done"
    _hold(rt, 1.5)
    assert rt.finished[-1].meta["outcome"] == "success", rt.task.checks if rt.task else None
    assert rt.finished[-1].meta["task_id"] == "pick_place_red"


def test_timing_respects_speed_and_joint_velocity_limits() -> None:
    rt = _armed("franka_panda")
    p0 = rt.adapter.get_state().ee_pos[0]
    speed = 0.1
    plan = rt.plan_trajectory(None, [_wp(rt, p0 + [0.0, 0.25, -0.1]), _wp(rt, p0 + [0.1, -0.1, 0.0])], speed)
    dt = np.diff(plan.t)
    move = dt > 0
    cart = np.linalg.norm(np.diff(plan.ee[:, 0], axis=0), axis=1)[move] / dt[move]
    joint = (np.abs(np.diff(plan.q, axis=0))[move] / dt[move, None]).max(axis=0)
    assert cart.max() <= speed * (1 + 1e-9)
    assert np.all(joint <= VEL_MARGIN * rt.vmax * (1 + 1e-9))
    # Executed path: the commanded setpoint tracks the plan (the rate limiter never binds).
    rt.run_trajectory(1, plan)
    lag = 0.0
    while rt.trajectory is not None and rt.trajectory.status == "running":
        rt.tick()
        lag = max(lag, float(np.max(np.abs(rt.cmd_q - rt.goal_q))))
    assert lag < 1e-9


def _assert_rejected_without_motion(rt: Runtime, wps: list[Waypoint], code: str) -> str:
    goal = rt.goal_q.copy()
    with pytest.raises(CommandRejected) as e:
        rt.plan_trajectory(None, wps, 0.1)
    assert e.value.code == code, e.value
    assert rt.trajectory is None and np.array_equal(rt.goal_q, goal)
    return str(e.value)


def test_unreachable_waypoint_rejects_whole_trajectory() -> None:
    rt = _armed("so101")
    p0 = rt.adapter.get_state().ee_pos[0]
    far = np.array([0.44, 0.44, 0.44])  # inside the workspace box corner, beyond the arm's reach (~0.4 m)
    msg = _assert_rejected_without_motion(rt, [_wp(rt, p0 + [0.02, 0, 0]), _wp(rt, far)], "trajectory_unreachable")
    assert "waypoint 2" in msg


def test_path_into_the_table_is_rejected_as_collision() -> None:
    rt = _armed("franka_panda")
    p0 = rt.adapter.get_state().ee_pos[0]
    below = np.array([p0[0], p0[1], 0.0])  # gripper frame at table level: fingers go through it
    msg = _assert_rejected_without_motion(rt, [_wp(rt, below)], "trajectory_collision")
    assert "waypoint 1" in msg


def test_outside_workspace_is_invalid() -> None:
    rt = _armed("so101")
    _assert_rejected_without_motion(rt, [_wp(rt, np.array([0.2, 0.0, -0.05]))], "trajectory_invalid")


@pytest.mark.parametrize("how", ["stop", "manual", "disarm", "reset"])
def test_run_is_cancelled_and_motion_stops(how: str) -> None:
    rt = _armed("so101")
    p0 = rt.adapter.get_state().ee_pos[0]
    rt.run_trajectory(1, rt.plan_trajectory(None, [_wp(rt, p0 + [0.0, 0.12, 0.0])], 0.05))
    _hold(rt, 0.5)
    tr = rt.trajectory
    assert tr is not None and tr.status == "running"
    if how == "stop":
        rt.stop()
    elif how == "manual":
        rt.gripper(2, 0.5)
    elif how == "disarm":
        rt.set_armed(False)
    else:
        rt.reset()
    assert tr.status == "cancelled" and tr.reason
    goal = rt.goal_q.copy()
    _hold(rt, 0.5)
    assert np.array_equal(rt.goal_q, goal)  # the run no longer drives the goal


def test_stale_plan_is_rejected() -> None:
    rt = _armed("so101")
    p0 = rt.adapter.get_state().ee_pos[0]
    plan = rt.plan_trajectory(None, [_wp(rt, p0 + [0.0, 0.05, 0.0])], 0.05)
    rt.joint_targets(1, {"shoulder_pan": 0.2})  # the robot moves on before the run starts
    with pytest.raises(CommandRejected) as e:
        rt.run_trajectory(2, plan)
    assert e.value.code == "trajectory_stale"


def test_trajectory_over_websocket() -> None:
    from fastapi.testclient import TestClient
    from test_server import _recv_until

    from openteleop.api.server import app

    with TestClient(app) as c, c.websocket_connect("/ws") as ws:
        _recv_until(ws, "welcome")
        ws.send_json({"type": "set_armed", "seq": 1, "armed": True})
        st = _recv_until(ws, "state")
        while not st["armed"]:
            st = _recv_until(ws, "state")
        p = st["ee"][0]["pos"]
        wp = {"position": [p[0], p[1] + 0.05, p[2]], "approach_pitch": -1.2}
        ws.send_json({"type": "trajectory_run", "seq": 2, "paths": [{"waypoints": [wp]}], "speed": 0.1})
        acc = _recv_until(ws, "trajectory_accepted")
        assert acc["seq"] == 2 and acc["duration"] > 0
        st = _recv_until(ws, "state")
        while st["trajectory"] is None or st["trajectory"]["status"] == "running":
            st = _recv_until(ws, "state")
        assert st["trajectory"]["status"] == "done" and st["trajectory"]["reached"] == {"arm": 1}
        ws.send_json(
            {
                "type": "trajectory_run",
                "seq": 3,
                "paths": [{"waypoints": [{"position": [0.44, 0.44, 0.44]}]}],
                "speed": 0.1,
            }
        )
        assert _recv_until(ws, "error")["code"] == "trajectory_unreachable"
