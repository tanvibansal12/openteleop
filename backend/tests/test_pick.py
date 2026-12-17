"""End-to-end physics check: grasp and lift a cube using only the teleop command API
(Cartesian targets + gripper), exactly as an operator would through the UI.
Contact, friction and gravity are simulated by MuJoCo; nothing is scripted on the object."""

import mujoco
import numpy as np
import pytest

from openteleop.runtime.runtime import Runtime


def _move(
    rt: Runtime,
    seq: list[int],
    start: np.ndarray,
    goal: np.ndarray,
    quat: list[float] | None,
    seconds: float,
    pitch: float | None = None,
) -> None:
    n = int(seconds / rt.control_dt)
    for k in range(1, n + 1):
        seq[0] += 1
        p = (start + (goal - start) * min(1.0, k / (0.7 * n))).tolist()
        rt.cartesian_target(seq[0], p, quat, approach_pitch=pitch)
        rt.tick()


def _hold(rt: Runtime, seconds: float) -> None:
    for _ in range(int(seconds / rt.control_dt)):
        rt.tick()


def _align_roll(rt: Runtime, seq: list[int], body: str) -> None:
    """Operator step for arms whose wrist roll is not moved by Cartesian IK (SO-101): roll the
    wrist so the jaws close across a pair of the cube's faces, as one would with the roll control.
    The jaws close along the EE-site z axis; rolling by d about the approach axis a turns that
    axis's heading by -d * a_z (measured: +10 deg roll at a_z = -0.98 turns it +10 deg)."""
    arm = rt.robot.arms[0]
    if "wrist_roll" not in arm.ik_locked_joints:
        return
    m, d = rt.adapter.model, rt.adapter.data
    i = arm.joints.index("wrist_roll")
    for _ in range(3):
        R = d.site_xmat[rt.adapter.site_ids[0]].reshape(3, 3)
        jaw = float(np.arctan2(R[1, 2], R[0, 2]))
        q = d.xquat[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, body)]
        cube = float(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))
        err = (cube - jaw + np.pi / 4) % (np.pi / 2) - np.pi / 4  # 90 deg cube symmetry
        if abs(err) < np.radians(1.0):
            return
        a_z = float(R[2, arm.approach_axis or 0])
        seq[0] += 1
        rt.joint_targets(seq[0], {arm.joints[i]: float(rt.goal_q[i] - err / a_z)})
        _hold(rt, 0.6)


@pytest.mark.parametrize("robot_id", ["so101", "franka_panda", "yam"])
def test_pick_lift_and_carry_cube(robot_id: str) -> None:
    rt = Runtime(robot_id, "cubes")
    rt.set_armed(True)
    seq = [0]
    m, d = rt.adapter.model, rt.adapter.data
    cube = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cube_1")  # middle cube
    _hold(rt, 0.5)  # let cubes settle
    c0 = d.xpos[cube].copy()
    ee = rt.adapter.get_state()
    # Panda: keep a top-down grasp (current orientation is jaws-down at home). SO-101: position
    # plus the "Top-down" pitch preset (the IK holds the commanded pitch).
    quat = ee.ee_quat[0].tolist() if rt.robot.arms[0].ik_mode == "pose" else None
    pitch = rt.robot.arms[0].top_down_pitch

    rt.gripper(1, 1.0)
    above = c0 + np.array([0.0, 0.0, 0.08])
    grasp = c0.copy()  # EE site at cube centre
    _move(rt, seq, ee.ee_pos[0], above, quat, 2.0, pitch)
    _align_roll(rt, seq, "cube_1")
    _move(rt, seq, above, grasp, quat, 1.5, pitch)
    _hold(rt, 0.3)
    seq[0] += 1
    rt.gripper(seq[0], 0.0)
    _hold(rt, 1.0)
    lifted = grasp + np.array([0.0, 0.0, 0.10])
    _move(rt, seq, grasp, lifted, quat, 2.0, pitch)
    _hold(rt, 0.5)

    rise = d.xpos[cube][2] - c0[2]
    assert rise > 0.07, f"{robot_id}: cube rose only {rise * 1000:.1f} mm"

    # Carry sideways: a held cube keeps a fixed offset to the end effector.
    off0 = d.xpos[cube] - rt.adapter.get_state().ee_pos[0]
    _move(rt, seq, lifted, lifted + np.array([0.0, 0.06, 0.0]), quat, 1.5, pitch)
    _hold(rt, 0.5)
    off1 = d.xpos[cube] - rt.adapter.get_state().ee_pos[0]
    assert d.xpos[cube][1] - c0[1] > 0.04
    assert np.linalg.norm(off1 - off0) < 0.015, "cube slipped during carry"
