"""Collision-aware commands: links vs environment, links vs links, and backing out."""

import numpy as np
import pytest

from openteleop.robots.registry import ROBOTS
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected

PANDA_SELF_COLLISION = [
    -0.288,
    1.045,
    -1.561,
    -2.916,
    -0.553,
    0.731,
    -2.371,
]  # hand ~47 mm into link1 (found by search)


@pytest.mark.parametrize("robot_id", list(ROBOTS))
def test_home_and_default_scene_are_collision_free(robot_id: str) -> None:
    rt = Runtime(robot_id, "cubes")
    assert rt.collision.check(rt.adapter.data.qpos) == []


def test_ik_target_inside_an_obstacle_is_refused_and_reported() -> None:
    rt = Runtime("so101", "cubes")
    rt.load("so101", "container")
    rt.set_armed(True)
    assert rt.robot.place_zone is not None
    (zx, zy), zh = rt.robot.place_zone
    before = rt.goal_q.copy()
    wall_x = zx + zh + 0.004  # centre of the +x wall
    rep = rt.cartesian_target(1, [wall_x, zy, 0.012], None, "test")
    assert rep.collision is not None and rep.collision.kind == "environment"
    assert "world" in rep.collision.describe()
    assert np.array_equal(rt.goal_q, before)  # not applied
    snap = rt.snapshot()["ik"]["arm"]
    assert snap["collision"] is not None and "environment" in snap["collision"]
    # A nearby free-space target above the box is still accepted.
    rep = rt.cartesian_target(2, [zx, zy, 0.10], None, "test")
    assert rep.collision is None and not np.array_equal(rt.goal_q, before)


def test_arm_through_the_floor_is_refused() -> None:
    rt = Runtime("franka_panda", "cubes")
    rt.set_armed(True)
    with pytest.raises(CommandRejected) as e:
        rt.joint_targets(1, {"joint2": 1.7, "joint4": -0.1}, "test")  # straight arm tipped past horizontal
    assert e.value.code == "collision" and "environment" in str(e.value)


def test_self_collision_by_joint_command_is_refused() -> None:
    rt = Runtime("franka_panda", "cubes")
    rt.set_armed(True)
    with pytest.raises(CommandRejected) as e:
        rt.joint_targets(1, dict(zip(rt.robot.arm_joints, PANDA_SELF_COLLISION)), "test")
    assert e.value.code == "collision"


def test_aloha_arms_cannot_be_driven_into_each_other() -> None:
    rt = Runtime("aloha", "cubes")
    rt.set_armed(True)
    meet = [0.0, 0.0, 0.15]
    left = rt.cartesian_target(1, meet, None, "test", "left")
    assert left.collision is None
    right = rt.cartesian_target(2, meet, None, "test", "right")
    assert right.collision is not None and right.collision.kind == "self"
    assert {right.collision.body_a.split("/")[0], right.collision.body_b.split("/")[0]} == {"left", "right"}


def test_backing_out_of_contact_is_always_allowed() -> None:
    rt = Runtime("franka_panda", "cubes")
    rt.set_armed(True)
    home = rt.goal_q.copy()
    deep = np.array(PANDA_SELF_COLLISION)
    rt.goal_q, rt.cmd_q = deep.copy(), deep.copy()  # fixture: already in collision (e.g. after a bad reset)
    q = rt.adapter.data.qpos.copy()
    q[rt.adapter.arm_qadr] = deep
    assert rt.collision.excess(q) > 0.0
    mid = deep + 0.3 * (home - deep)  # toward home: less penetration
    rt.joint_targets(1, dict(zip(rt.robot.arm_joints, mid.tolist())), "test")
    assert np.allclose(rt.goal_q, mid)
    with pytest.raises(CommandRejected):  # and deeper is still refused
        rt.joint_targets(
            2,
            dict(
                zip(rt.robot.arm_joints, (deep + 0.2 * (deep - home)).clip(rt.adapter.lower, rt.adapter.upper).tolist())
            ),
            "test",
        )
