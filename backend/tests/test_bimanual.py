"""Bimanual behaviour (ALOHA; YAM pair): per-arm commands, recording shapes, and real handovers."""

from collections.abc import Callable

import mujoco
import numpy as np
import pytest

from openteleop.recording.episode import EpisodeStore
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected


def _down(side: str) -> list[float]:
    """Top-down grasp orientation: gripper +x -> world -z, keeping each arm's facing."""
    yaw = 0.0 if side == "left" else np.pi
    qz = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
    qy = np.array([np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0])
    out = np.empty(4)
    mujoco.mju_mulQuat(out, qz, qy)
    return out.tolist()


def _yam_down(side: str) -> list[float]:
    """YAM top-down grasp: grasp_site z (out of the gripper) -> world -z; both arms face +x."""
    return [0.0, 0.0, 1.0, 0.0]  # 180 deg about y


class Driver:
    """Drives the runtime the way an operator would: interpolated per-arm Cartesian targets."""

    def __init__(self, rt: Runtime, down: Callable[[str], list[float]] = _down):
        self.rt = rt
        self.down = down
        self.seq = 0
        self.pos = {a.id: rt.adapter.get_state().ee_pos[i].copy() for i, a in enumerate(rt.robot.arms)}

    def _next(self) -> int:
        self.seq += 1
        return self.seq

    def move(self, arm: str, goal: list[float] | np.ndarray, seconds: float) -> None:
        start, goal = self.pos[arm].copy(), np.asarray(goal, float)
        n = int(seconds / self.rt.control_dt)
        for k in range(1, n + 1):
            p = start + (goal - start) * min(1.0, k / (0.7 * n))
            self.rt.cartesian_target(self._next(), p.tolist(), self.down(arm), "test", arm)
            self.rt.tick()
        self.pos[arm] = goal

    def grip(self, arm: str, opening: float, settle: float = 0.6) -> None:
        self.rt.gripper(self._next(), opening, "test", arm)
        self.hold(settle)

    def hold(self, seconds: float) -> None:
        for _ in range(int(seconds / self.rt.control_dt)):
            self.rt.tick()


def test_per_arm_commands_are_independent() -> None:
    rt = Runtime("aloha", "cubes")
    rt.set_armed(True)
    left, right = rt.adapter.arm_slices["left"], rt.adapter.arm_slices["right"]
    q_right = rt.goal_q[right].copy()
    p = rt.adapter.get_state().ee_pos[0]
    rep = rt.cartesian_target(1, (p + [0.03, 0.02, -0.05]).tolist(), _down("left"), arm="left")
    assert rep.result.status == "converged"
    assert np.array_equal(rt.goal_q[right], q_right)  # the other arm's goal is untouched
    assert not np.allclose(rt.goal_q[left], rt.robot.arms[0].home)
    rt.gripper(2, 0.0, arm="right")
    assert rt.gripper_goal.tolist() == [1.0, 0.0]
    for code, call in [
        ("unknown_arm", lambda: rt.cartesian_target(3, p.tolist(), None, arm="middle")),
        ("unknown_arm", lambda: rt.gripper(4, 0.5, arm="middle")),
    ]:
        with pytest.raises(CommandRejected) as e:
            call()
        assert e.value.code == code
    snap = rt.snapshot()
    assert [e["arm"] for e in snap["ee"]] == ["left", "right"] and set(snap["ik"]) == {"left"}
    caps = rt.capabilities_dict()
    assert [a["id"] for a in caps["arms"]] == ["left", "right"] and len(caps["joints"]) == 12


def test_recording_shapes_and_legacy_upgrade(tmp_path) -> None:  # type: ignore[no-untyped-def]
    rt = Runtime("aloha", "cubes")
    rt.start_recording()
    for _ in range(5):
        rt.tick()
    ep = rt.stop_recording()
    a = ep.arrays
    assert a["ee_pos"].shape == (5, 2, 3) and a["ee_quat"].shape == (5, 2, 4)
    assert a["action_gripper"].shape == (5, 2) and a["ik_status"].shape == (5, 2)
    assert a["obs_q"].shape == (5, 12) and ep.meta["arms"] == ["left", "right"]
    # Schema 0.1 (single-arm) episodes are upgraded on load.
    meta = {"schema": "openteleop.episode/0.1"}
    legacy = {
        "ee_pos": np.zeros((4, 3)),
        "ee_quat": np.zeros((4, 4)),
        "action_gripper": np.zeros(4),
        "ik_status": np.zeros(4),
        "ik_position_error": np.zeros(4),
    }
    EpisodeStore._upgrade(meta, legacy)
    assert legacy["ee_pos"].shape == (4, 1, 3) and legacy["action_gripper"].shape == (4, 1)
    assert meta["arms"] == ["arm"]


def test_handover_requires_both_arms() -> None:
    """A cube that ends up in the zone without both arms touching it is not a success."""
    rt = Runtime("aloha", "cubes")
    rt.start_task("handover_red")
    m, d = rt.adapter.model, rt.adapter.data
    body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cube_0")
    adr = m.jnt_qposadr[m.body_jntadr[body]]
    (zx, zy), _ = rt.robot.place_zone  # type: ignore[misc]
    d.qpos[adr : adr + 3] = [zx, zy, rt.robot.cube_half_size]  # test fixture: place the cube directly
    mujoco.mj_forward(m, d)
    for _ in range(100):
        rt.tick()
    assert rt.task is not None and rt.task.status == "running"
    assert rt.task.checks["in_zone"] and rt.task.checks["resting"] and rt.task.checks["released"]
    assert rt.task.checks["all_arms"] is False


def test_handover_task_on_aloha_succeeds() -> None:
    """Left arm picks the red cube and sets it on the centre line; right arm picks it up and
    places it in the zone. Neither arm can do both ends alone (checked IK reachability)."""
    rt = Runtime("aloha", "cubes")
    rt.start_task("handover_red")
    rt.set_armed(True)
    dr = Driver(rt)
    m, d = rt.adapter.model, rt.adapter.data
    cube = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cube_0")
    dr.hold(0.3)
    c0 = d.xpos[cube].copy()
    up = np.array([0.0, 0.0, 0.10])
    mid = np.array([0.0, c0[1], c0[2]])
    (zx, zy), _ = rt.robot.place_zone  # type: ignore[misc]
    zone = np.array([zx, zy, c0[2]])

    dr.move("left", c0 + up, 2.0)
    dr.move("left", c0, 1.0)
    dr.grip("left", 0.0, 0.8)
    dr.move("left", c0 + up, 1.0)
    dr.move("left", mid + up, 1.5)
    dr.move("left", mid + [0, 0, 0.003], 1.0)
    dr.grip("left", 1.0)
    dr.move("left", mid + up, 0.8)
    dr.move("left", np.array([-0.2, c0[1], 0.25]), 1.0)  # clear the centre for the right arm
    assert rt.task is not None and rt.task.arms_contacted == {"left"}

    dr.move("right", mid + up, 2.0)
    dr.move("right", mid, 1.0)
    dr.grip("right", 0.0, 0.8)
    dr.move("right", mid + up, 1.0)
    dr.move("right", zone + up, 1.5)
    dr.move("right", zone + [0, 0, 0.003], 1.0)
    dr.grip("right", 1.0)
    dr.move("right", zone + up, 0.8)
    dr.hold(1.0)

    assert rt.task.arms_contacted == {"left", "right"}
    assert rt.task.status == "success", (rt.task.checks, d.xpos[cube])
    ep = rt.finished[-1]
    assert ep.meta["outcome"] == "success" and ep.meta["task_id"] == "handover_red"
    assert ep.arrays["ee_pos"].shape[1] == 2


def test_handover_task_on_yam_pair_succeeds() -> None:
    """Same handover on two YAMs side by side: the left arm takes the red cube to the centre
    line, the right arm carries it to the zone. Measured: the left arm reaches none of the zone
    top-down, the right arm only the cube region's nearest corner."""
    rt = Runtime("yam_bimanual", "cubes")
    rt.start_task("handover_red")
    rt.set_armed(True)
    dr = Driver(rt, _yam_down)
    m, d = rt.adapter.model, rt.adapter.data
    cube = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cube_0")
    dr.hold(0.3)
    c0 = d.xpos[cube].copy()
    up = np.array([0.0, 0.0, 0.10])
    mid = np.array([c0[0], 0.0, c0[2]])
    (zx, zy), _ = rt.robot.place_zone  # type: ignore[misc]
    zone = np.array([zx, zy, c0[2]])

    dr.move("left", c0 + up, 2.0)
    dr.move("left", c0, 1.0)
    dr.grip("left", 0.0, 0.8)
    dr.move("left", c0 + up, 1.0)
    dr.move("left", mid + up, 1.5)
    dr.move("left", mid + [0, 0, 0.003], 1.0)
    dr.grip("left", 1.0)
    dr.move("left", mid + up, 0.8)
    dr.move("left", np.array([0.20, 0.30, 0.25]), 1.0)  # back over its own base, clear of the centre
    assert rt.task is not None and rt.task.arms_contacted == {"left"}

    dr.move("right", mid + up, 2.0)
    dr.move("right", mid, 1.0)
    dr.grip("right", 0.0, 0.8)
    dr.move("right", mid + up, 1.0)
    dr.move("right", zone + up, 1.5)
    dr.move("right", zone + [0, 0, 0.003], 1.0)
    dr.grip("right", 1.0)
    dr.move("right", zone + up, 0.8)
    dr.hold(1.0)

    assert rt.task.arms_contacted == {"left", "right"}
    assert rt.task.status == "success", (rt.task.checks, d.xpos[cube])
    ep = rt.finished[-1]
    assert ep.meta["outcome"] == "success" and ep.meta["robot_id"] == "yam_bimanual"
