import dataclasses

import mujoco
import numpy as np
import pytest
from test_pick import _align_roll, _hold, _move

from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected

ROBOTS = ["so101", "franka_panda"]


def _start(robot_id: str) -> tuple[Runtime, list[int], list[float] | None]:
    rt = Runtime(robot_id, "cubes")
    rt.start_task("pick_place_red")
    rt.set_armed(True)
    _hold(rt, 0.3)
    st = rt.adapter.get_state()
    quat = st.ee_quat[0].tolist() if rt.robot.arms[0].ik_mode == "pose" else None
    return rt, [0], quat


def _cube(rt: Runtime) -> np.ndarray:
    m = rt.adapter.model
    return rt.adapter.data.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cube_0")].copy()


def _grasp_and_carry(rt: Runtime, seq: list[int], quat: list[float] | None, dest_xy: np.ndarray) -> np.ndarray:
    """Pick cube_0 and lower it to resting height at dest_xy, still gripped. Returns the place pose."""
    c0 = _cube(rt)
    up = np.array([0.0, 0.0, 0.08])
    pitch = rt.robot.arms[0].top_down_pitch  # operator's "Top-down" preset (position-only arms)
    rt.gripper(1, 1.0)
    p = rt.adapter.get_state().ee_pos[0]
    _move(rt, seq, p, c0 + up, quat, 1.5, pitch)
    _align_roll(rt, seq, "cube_0")
    _move(rt, seq, c0 + up, c0, quat, 1.0, pitch)
    seq[0] += 1
    rt.gripper(seq[0], 0.0)
    _hold(rt, 0.8)
    place = np.array([dest_xy[0], dest_xy[1], c0[2] + 0.002])
    _move(rt, seq, c0, c0 + up, quat, 1.0, pitch)
    _move(rt, seq, c0 + up, place + up, quat, 2.0, pitch)
    _move(rt, seq, place + up, place, quat, 1.0, pitch)
    _hold(rt, 0.3)
    return place


def _release_and_retreat(rt: Runtime, seq: list[int], quat: list[float] | None, place: np.ndarray) -> None:
    seq[0] += 1
    rt.gripper(seq[0], 1.0)
    _hold(rt, 0.6)
    _move(rt, seq, place, place + np.array([0.0, 0.0, 0.08]), quat, 1.0)


@pytest.mark.parametrize("robot_id", ROBOTS)
def test_pick_place_success_detected(robot_id: str) -> None:
    rt, seq, quat = _start(robot_id)
    zone = np.array(rt.robot.place_zone[0])  # type: ignore[index]
    place = _grasp_and_carry(rt, seq, quat, zone)
    assert rt.task is not None and rt.task.status == "running"
    assert rt.task.checks["in_zone"] and not rt.task.checks["released"]
    _release_and_retreat(rt, seq, quat, place)
    _hold(rt, 1.0)
    assert rt.task.status == "success", rt.task.checks
    assert rt.recorder is None  # episode closed automatically
    ep = rt.finished[-1]
    assert ep.meta["outcome"] == "success" and ep.meta["end_reason"] == "task_success"
    assert ep.meta["task_id"] == "pick_place_red" and "zone_center" in ep.meta["success_criteria"]
    assert ep.events[-2]["kind"] == "task_success"


@pytest.mark.parametrize("robot_id", ROBOTS)
def test_held_in_zone_is_not_success(robot_id: str) -> None:
    rt, seq, quat = _start(robot_id)
    _grasp_and_carry(rt, seq, quat, np.array(rt.robot.place_zone[0]))  # type: ignore[index]
    _hold(rt, 2.0)  # cube sits in the zone but is still gripped
    assert rt.task is not None and rt.task.status == "running"
    assert rt.task.checks["in_zone"] and not rt.task.checks["released"]


def test_released_outside_zone_is_not_success() -> None:
    rt, seq, quat = _start("so101")
    c0 = _cube(rt)
    place = _grasp_and_carry(rt, seq, quat, c0[:2] + np.array([0.0, 0.04]))  # stays outside the zone
    _release_and_retreat(rt, seq, quat, place)
    _hold(rt, 1.5)
    assert rt.task is not None and rt.task.status == "running"
    assert not rt.task.checks["in_zone"] and rt.task.checks["released"] and rt.task.checks["resting"]


def test_timeout_is_failure() -> None:
    rt, _, _ = _start("so101")
    assert rt.task is not None
    rt.task.spec = dataclasses.replace(rt.task.spec, time_limit_s=0.5)
    _hold(rt, 0.5)
    assert rt.task.status == "failure" and rt.task.end_reason == "task_timeout"
    assert rt.finished[-1].meta["outcome"] == "failure"


@pytest.mark.parametrize(("action", "reason"), [("abort", "aborted"), ("reset", "reset"), ("switch", "robot_switch")])
def test_abort_reset_switch_record_failure(action: str, reason: str) -> None:
    rt, _, _ = _start("so101")
    _hold(rt, 0.2)
    if action == "abort":
        rt.abort_task()
        assert rt.task is not None and rt.task.status == "failure"
        rt.abort_task()  # second call dismisses the finished task
        assert rt.task is None
    elif action == "reset":
        rt.reset()
    else:
        rt.load("franka_panda", "cubes")
    ep = rt.finished[-1]
    assert ep.meta["outcome"] == "failure" and ep.meta["end_reason"] == reason


def test_task_start_is_deterministic_and_validated() -> None:
    rt = Runtime("so101", "cubes")
    rt.start_task("pick_place_red")
    q1 = rt.adapter.data.qpos.copy()
    rt.abort_task()
    rt.start_task("pick_place_red")
    assert np.array_equal(q1, rt.adapter.data.qpos) and rt.scene == "pick_place"
    with pytest.raises(CommandRejected) as e:
        rt.start_task("pick_place_red")  # already recording
    assert e.value.code == "busy"
    with pytest.raises(CommandRejected) as e:
        rt.stop_recording("success")  # cannot hand-label a running task attempt
    assert e.value.code == "task_active"
    rt.abort_task()
    with pytest.raises(CommandRejected):
        rt.start_task("no_such_task")


@pytest.mark.parametrize("task_id", ["pick_place_red", "place_in_box"])
def test_pushed_into_goal_without_lifting_is_not_success(task_id: str) -> None:
    """Regression: the cube was shoved into the zone with a closed gripper and never lifted
    (observed: 6.4 mm max lift on the SO-101). Every other check holds, but it is not a pick."""
    rt = Runtime("so101", "cubes")
    rt.start_task(task_id)
    m, d = rt.adapter.model, rt.adapter.data
    adr = m.jnt_qposadr[m.body_jntadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cube_0")]]
    (zx, zy), _ = rt.robot.place_zone  # type: ignore[misc]
    h = rt.robot.cube_half_size
    d.qpos[adr : adr + 3] = [zx, zy, h + 0.006]  # slid in, bumped 6 mm: below the one-cube-width lift
    mujoco.mj_forward(m, d)
    _hold(rt, 1.5)
    assert rt.task is not None and rt.task.status == "running"
    c = rt.task.checks
    assert c["resting"] and c["released"] and not c["lifted"]
    assert c.get("in_zone", c.get("in_container"))
    assert 0.005 < rt.task.max_lift < 2 * h
