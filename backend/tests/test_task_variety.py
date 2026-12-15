"""Seeded task starts and the container / stack goals."""

import mujoco
import numpy as np
import pytest
from test_pick import _align_roll, _hold, _move

from openteleop.robots.registry import ROBOTS
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected
from openteleop.simulation.scene import container_height
from openteleop.tasks.tasks import TASKS


def _body(rt: Runtime, name: str) -> int:
    return int(mujoco.mj_name2id(rt.adapter.model, mujoco.mjtObj.mjOBJ_BODY, name))


def _set_cube(rt: Runtime, name: str, xyz: list[float]) -> None:
    """Test fixture: place a cube directly (axis-aligned, at rest)."""
    m, d = rt.adapter.model, rt.adapter.data
    adr = int(m.jnt_qposadr[int(m.body_jntadr[_body(rt, name)])])
    d.qpos[adr : adr + 7] = [*xyz, 1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(m, d)


def _yaw(q: np.ndarray) -> float:
    w, x, y, z = q
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


@pytest.mark.parametrize("robot_id", list(ROBOTS))
def test_seeded_layout_is_deterministic_valid_and_settles(robot_id: str) -> None:
    r = ROBOTS[robot_id]
    rt = Runtime(robot_id, "cubes")
    layouts = {}
    for seed in (1, 1, 2):
        rt.reset(seed)
        layouts.setdefault(seed, []).append(rt.adapter.data.qpos.copy())
    assert np.array_equal(layouts[1][0], layouts[1][1])  # same seed -> same state
    assert not np.array_equal(layouts[1][0], layouts[2][0])  # different seed -> different layout
    rt.reset(7)
    d, h = rt.adapter.data, r.cube_half_size
    (x0, x1), (y0, y1) = r.object_region
    pos = np.array([d.xpos[b] for b in rt.adapter.object_ids])
    assert np.all((pos[:, 0] >= x0) & (pos[:, 0] <= x1) & (pos[:, 1] >= y0) & (pos[:, 1] <= y1))
    for i in range(len(pos)):
        for j in range(i + 1, len(pos)):
            assert np.linalg.norm(pos[i, :2] - pos[j, :2]) >= 2.2 * 2 * h - 1e-9
    yaws = [_yaw(d.xquat[b]) for b in rt.adapter.object_ids]
    assert all(abs(y) <= r.object_yaw_range + 1e-9 for y in yaws)
    _hold(rt, 1.0)  # cubes settle on the surface without popping or toppling
    after = np.array([d.xpos[b] for b in rt.adapter.object_ids])
    assert np.allclose(after[:, 2], h, atol=1e-3) and np.allclose(after[:, :2], pos[:, :2], atol=2e-3)


def test_seed_is_recorded_and_command_replay_stays_exact() -> None:
    rt = Runtime("so101", "cubes")
    rt.start_task("pick_place_red", seed=12345)
    assert rt.scene_seed == 12345
    rt.set_armed(True)
    p = rt.adapter.get_state().ee_pos[0]
    for k in range(80):
        rt.cartesian_target(k + 1, (p + [0.0004 * k, 0.0, -0.0003 * k]).tolist(), None)
        rt.tick()
    rt.abort_task()
    ep = rt.finished[-1]
    assert ep.meta["scene_seed"] == 12345 and ep.meta["task_id"] == "pick_place_red"
    rt.start_playback(ep, "command")
    while not rt.playback.done:  # type: ignore[union-attr]
        rt.tick()
    assert rt.playback.status()["max_q_divergence"] == 0.0  # type: ignore[union-attr]
    assert rt.playback.status()["max_object_divergence"] == 0.0  # type: ignore[union-attr]


def test_default_layout_unchanged_without_seed() -> None:
    a, b = Runtime("so101", "cubes"), Runtime("so101", "cubes")
    a.reset()
    b.reset(None)
    assert np.array_equal(a.adapter.data.qpos, b.adapter.data.qpos) and a.scene_seed is None


def test_task_availability() -> None:
    def ids(robot_id: str) -> set[str]:
        return {t.id for t in TASKS.values() if t.available_for(ROBOTS[robot_id])}

    assert ids("so101") == ids("franka_panda") == {"pick_place_red", "place_in_box", "stack_blue_on_red"}
    assert ids("aloha") == {"handover_red"}
    rt = Runtime("aloha", "cubes")
    with pytest.raises(CommandRejected):
        rt.start_task("stack_blue_on_red")


def _scripted(robot_id: str, task_id: str, seed: int | None) -> Runtime:
    """Operator-like scripted attempt: grasp the task's cube top-down (yaw-matched on pose-IK
    arms), carry it over the destination, lower, release, retreat."""
    rt = Runtime(robot_id, "cubes")
    rt.start_task(task_id, seed)
    rt.set_armed(True)
    _hold(rt, 0.4)
    assert rt.task is not None
    spec, d, h = rt.task.spec, rt.adapter.data, rt.robot.cube_half_size
    obj = _body(rt, spec.object)
    c0 = d.xpos[obj].copy()
    quat = None
    if rt.robot.arms[0].ik_mode == "pose":
        yaw = (_yaw(d.xquat[obj]) + np.pi / 4) % (np.pi / 2) - np.pi / 4  # cube symmetry
        q = np.empty(4)
        mujoco.mju_mulQuat(q, np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]), rt.adapter.get_state().ee_quat[0])
        quat = q.tolist()
    if spec.goal == "stack":
        assert spec.base_object is not None
        dest = d.xpos[_body(rt, spec.base_object)].copy() + [0, 0, 2 * h + 0.003]
    else:
        assert rt.robot.place_zone is not None
        (zx, zy), _ = rt.robot.place_zone
        dest = np.array([zx, zy, h + 0.003])
    up, seq = np.array([0.0, 0.0, 0.10]), [1]
    # Position-only arms: the operator selects the "Top-down" pitch preset before grasping, and
    # the IK holds it for the whole attempt. (A slanted grasp holds the cube tilted in the jaws, so
    # it lands measurably off-centre on a stack.)
    pitch = rt.robot.arms[0].top_down_pitch
    rt.gripper(1, 1.0)
    _move(rt, seq, rt.adapter.get_state().ee_pos[0], c0 + up, quat, 1.5, pitch)
    _align_roll(rt, seq, spec.object)
    _move(rt, seq, c0 + up, c0, quat, 1.0, pitch)
    seq[0] += 1
    rt.gripper(seq[0], 0.0)
    _hold(rt, 0.8)
    _move(rt, seq, c0, c0 + up, quat, 1.0, pitch)
    # Place by where the cube is, not where the gripper frame is: the grasp holds the cube a few
    # mm off the gripper frame, which an operator corrects for by eye.
    held = rt.adapter.get_state().ee_pos[0] - d.xpos[obj]
    dest = dest + np.array([held[0], held[1], 0.0])
    _move(rt, seq, c0 + up, dest + up, quat, 1.5, pitch)
    _move(rt, seq, dest + up, dest, quat, 1.0, pitch)
    _hold(rt, 0.4)
    seq[0] += 1
    rt.gripper(seq[0], 1.0)
    _hold(rt, 0.6)
    _move(rt, seq, dest, dest + up, quat, 1.0, pitch)
    _hold(rt, 1.5)
    return rt


@pytest.mark.parametrize(
    ("robot_id", "task_id", "seed"),
    [
        ("so101", "place_in_box", 1),
        ("so101", "stack_blue_on_red", None),
        ("franka_panda", "place_in_box", 2),
        ("franka_panda", "stack_blue_on_red", 3),  # random layout with cube yaw: yaw-matched grasp
    ],
)
def test_new_tasks_succeed_with_scripted_operator(robot_id: str, task_id: str, seed: int | None) -> None:
    rt = _scripted(robot_id, task_id, seed)
    assert rt.task is not None and rt.task.status == "success", rt.task.checks if rt.task else None
    ep = rt.finished[-1]
    assert ep.meta["outcome"] == "success" and ep.meta["task_id"] == task_id and ep.meta["scene_seed"] == seed


def _monitor_after(rt: Runtime, seconds: float = 0.6) -> dict[str, bool]:
    _hold(rt, seconds)
    assert rt.task is not None
    return dict(rt.task.checks)


def test_stack_checks_from_exact_fixtures() -> None:
    rt = Runtime("franka_panda", "cubes")
    h = rt.robot.cube_half_size
    tol = TASKS["stack_blue_on_red"].stack_xy_tolerance_cubes * h
    # Neat stack: blue centred on red, untouched -> success.
    rt.start_task("stack_blue_on_red")
    _set_cube(rt, "cube_0", [0.5, 0.0, h])
    _set_cube(rt, "cube_1", [0.5, 0.0, 3 * h + 0.0005])
    _hold(rt, 1.0)
    assert rt.task is not None and rt.task.status == "success"
    # Supported but sloppy: offset between the alignment tolerance and the half-size.
    rt.start_task("stack_blue_on_red")
    _set_cube(rt, "cube_0", [0.5, 0.0, h])
    _set_cube(rt, "cube_1", [0.5 + 1.4 * tol, 0.0, 3 * h + 0.0005])
    c = _monitor_after(rt)
    assert c["on_top"] and c["resting"] and c["released"] and not c["aligned"]
    assert rt.task is not None and rt.task.status == "running"
    # Side by side on the table: aligned in x-y is impossible, and not on top.
    rt.abort_task()
    rt.start_task("stack_blue_on_red")
    _set_cube(rt, "cube_0", [0.5, 0.0, h])
    _set_cube(rt, "cube_1", [0.5, 0.12, h])
    c = _monitor_after(rt)
    assert not c["on_top"] and not c["aligned"]


def test_container_checks_from_exact_fixtures() -> None:
    rt = Runtime("so101", "cubes")
    h = rt.robot.cube_half_size
    assert rt.robot.place_zone is not None
    (zx, zy), zh = rt.robot.place_zone
    # Released above the rim, falls onto the box floor -> success. (Teleporting it onto the floor
    # would not count: the cube was never lifted; see test_pushed_into_goal_without_lifting.)
    rt.start_task("place_in_box")
    _set_cube(rt, "cube_0", [zx, zy, container_height(rt.robot) + h + 0.005])
    _hold(rt, 1.5)
    assert rt.task is not None and rt.task.status == "success", rt.task.checks
    # Balanced on top of a wall: inside the footprint in x-y would be wrong to count -> not in box.
    rt.start_task("place_in_box")
    wall_top = container_height(rt.robot)
    _set_cube(rt, "cube_0", [zx + zh + 0.004, zy, wall_top + h + 0.0005])
    c = _monitor_after(rt, 0.3)
    assert not c["in_container"]
    # Outside the box on the table -> not in box.
    rt.abort_task()
    rt.start_task("place_in_box")
    _set_cube(rt, "cube_0", [zx, zy - zh - 0.05, h])
    c = _monitor_after(rt)
    assert not c["in_container"] and c["resting"]


def test_container_walls_are_solid() -> None:
    """A cube pushed against a wall stays outside: the walls collide."""
    rt = Runtime("so101", "cubes")
    rt.load("so101", "container")
    h = rt.robot.cube_half_size
    assert rt.robot.place_zone is not None
    (zx, zy), zh = rt.robot.place_zone
    m, d = rt.adapter.model, rt.adapter.data
    b = _body(rt, "cube_0")
    adr = int(m.jnt_qposadr[int(m.body_jntadr[b])])
    vadr = int(m.jnt_dofadr[int(m.body_jntadr[b])])
    d.qpos[adr : adr + 7] = [zx, zy - zh - 0.004 - h - 0.01, h, 1, 0, 0, 0]  # just outside the -y wall
    d.qvel[vadr : vadr + 3] = [0.0, 0.4, 0.0]  # slide towards the wall
    mujoco.mj_forward(m, d)
    _hold(rt, 0.5)
    assert d.xpos[b][1] < zy - zh  # did not pass through
