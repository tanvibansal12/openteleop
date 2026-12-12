"""MuJoCo simulation adapter. Authoritative physics state lives in `self.data`."""

from __future__ import annotations

import mujoco
import numpy as np
from numpy.typing import NDArray

from openteleop.adapters.base import ArmInfo, Capabilities, JointInfo, RobotState
from openteleop.control.gravity import GravityFeedforward
from openteleop.robots.registry import RobotSpec
from openteleop.simulation.scene import build_scene


def _id(model: mujoco.MjModel, obj: mujoco.mjtObj, name: str) -> int:
    i = int(mujoco.mj_name2id(model, obj, name))
    if i < 0:
        raise ValueError(f"{obj.name} '{name}' not found in model")
    return i


def subtree_bodies(model: mujoco.MjModel, root: int) -> set[int]:
    out = {root}
    for b in range(root + 1, model.nbody):  # MuJoCo bodies are topologically ordered
        if int(model.body_parentid[b]) in out:
            out.add(b)
    return out


class MujocoAdapter:
    def __init__(self, robot: RobotSpec, scene: str = "cubes", seed: int = 0):
        self.robot = robot
        self.scene = scene
        built = build_scene(robot, scene, seed)
        self.model = built.model
        self.object_bodies = built.object_bodies
        self.data = mujoco.MjData(self.model)
        m = self.model
        J = mujoco.mjtObj.mjOBJ_JOINT
        jids = [_id(m, J, j) for j in robot.arm_joints]
        self.arm_qadr = np.array([m.jnt_qposadr[j] for j in jids])
        self.arm_vadr = np.array([m.jnt_dofadr[j] for j in jids])
        self.arm_act = np.array([_id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a) for a in robot.arm_actuators])
        self.lower = np.array([m.jnt_range[j][0] for j in jids])
        self.upper = np.array([m.jnt_range[j][1] for j in jids])
        self.joint_types = [
            "prismatic" if int(m.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_SLIDE) else "revolute" for j in jids
        ]
        # Per arm: slice into the flat joint vector, EE site, gripper actuator, body subtree.
        self.arm_ids = [a.id for a in robot.arms]
        self.arm_slices: dict[str, slice] = {}
        k = 0
        for a in robot.arms:
            self.arm_slices[a.id] = slice(k, k + len(a.joints))
            k += len(a.joints)
        self.site_ids = np.array([_id(m, mujoco.mjtObj.mjOBJ_SITE, a.ee_site) for a in robot.arms])
        self.grip_act = [
            (_id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a.gripper.actuator) if a.gripper else -1) for a in robot.arms
        ]
        self.grip_qadr = np.array(
            [m.jnt_qposadr[_id(m, J, j)] for a in robot.arms if a.gripper for j in a.gripper.joints], dtype=int
        )
        self.arm_bodies = {a.id: subtree_bodies(m, _id(m, mujoco.mjtObj.mjOBJ_BODY, a.root_body)) for a in robot.arms}
        self.object_ids = [_id(m, mujoco.mjtObj.mjOBJ_BODY, b) for b in self.object_bodies]
        self._obj_index = {b: i for i, b in enumerate(self.object_ids)}
        self._f6 = np.zeros(6)
        self.gravity_ff = (
            GravityFeedforward(m, self.arm_qadr, self.arm_vadr, self.arm_act) if robot.gravity_feedforward else None
        )
        self.reset()

    # ---- RobotAdapter -------------------------------------------------------
    def connect(self) -> None:
        pass  # in-process

    def disconnect(self) -> None:
        pass

    def capabilities(self) -> Capabilities:
        r = self.robot
        joints = tuple(
            JointInfo(n, t, float(lo), float(hi), float(v))
            for n, t, lo, hi, v in zip(r.arm_joints, self.joint_types, self.lower, self.upper, r.max_joint_velocity)
        )
        arms = tuple(ArmInfo(a.id, a.joints, a.ee_site, a.ik_mode, a.gripper is not None) for a in r.arms)
        return Capabilities(
            robot_id=r.id,
            backend="mujoco",
            simulated=True,
            arm_joints=joints,
            arms=arms,
            optional=frozenset({"contact_sensing", "object_poses"}),
        )

    def get_state(self) -> RobotState:
        d = self.data
        quats = np.empty((len(self.site_ids), 4))
        for i, sid in enumerate(self.site_ids):
            mujoco.mju_mat2Quat(quats[i], d.site_xmat[sid])
        return RobotState(
            time=float(d.time),
            q=d.qpos[self.arm_qadr].copy(),
            qd=d.qvel[self.arm_vadr].copy(),
            gripper_q=d.qpos[self.grip_qadr].copy(),
            ee_pos=d.site_xpos[self.site_ids].copy(),
            ee_quat=quats,
        )

    def set_joint_targets(self, q: NDArray[np.float64]) -> None:
        if self.gravity_ff is not None:
            self.data.ctrl[self.arm_act] = self.gravity_ff.ctrl(self.data.qpos, q)
        else:
            self.data.ctrl[self.arm_act] = q

    def set_grippers(self, openings: NDArray[np.float64]) -> None:
        for a, act, o in zip(self.robot.arms, self.grip_act, openings):
            if a.gripper is None:
                continue
            g = a.gripper
            self.data.ctrl[act] = g.ctrl_closed + float(np.clip(o, 0.0, 1.0)) * (g.ctrl_open - g.ctrl_closed)

    def reset(self, seed: int | None = None) -> None:
        """Deterministic reset: registry home for the arms, zero velocity, and objects at the
        scene's default layout (seed None) or at a layout drawn from `seed`."""
        mujoco.mj_resetData(self.model, self.data)
        if seed is not None:
            self._place_objects(seed)
        home = np.array(self.robot.home)
        self.data.qpos[self.arm_qadr] = home
        self.set_joint_targets(home)
        self.set_grippers(np.array([a.gripper_home for a in self.robot.arms]))
        mujoco.mj_forward(self.model, self.data)

    def _place_objects(self, seed: int) -> None:
        """Seeded object layout: uniform positions in the robot's object region with a minimum
        centre spacing of 2.2 cube widths (room for the gripper), uniform yaw within
        +/- object_yaw_range, resting on the surface. Deterministic for a given seed."""
        r = self.robot
        rng = np.random.default_rng(seed)
        (x0, x1), (y0, y1) = r.object_region
        h = r.cube_half_size
        min_sep = 2.2 * 2.0 * h
        placed: list[NDArray[np.float64]] = []
        # Greedy placement can dead-end in a narrow region (e.g. ALOHA's 60 x 200 mm strip), so a
        # failed layout is resampled from scratch; the rng stream keeps it deterministic per seed.
        for _layout in range(1_000):
            placed = []
            for _ in range(len(self.object_ids)):
                for _attempt in range(200):
                    p = np.array([rng.uniform(x0, x1), rng.uniform(y0, y1)])
                    if all(np.linalg.norm(p - q) >= min_sep for q in placed):
                        placed.append(p)
                        break
                else:
                    break  # dead end: resample the whole layout
            if len(placed) == len(self.object_ids):
                break
        else:
            raise ValueError(
                f"{r.id}: cannot place {len(self.object_ids)} objects {min_sep:.3f} m apart in {r.object_region}"
            )
        m, d = self.model, self.data
        for b, p in zip(self.object_ids, placed):
            adr = int(m.jnt_qposadr[int(m.body_jntadr[b])])
            yaw = float(rng.uniform(-r.object_yaw_range, r.object_yaw_range))
            d.qpos[adr : adr + 7] = [p[0], p[1], h + 0.0005, np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]

    def stop(self) -> None:
        """Hold the current measured position."""
        self.set_joint_targets(self.data.qpos[self.arm_qadr].copy())

    def observations(self) -> dict[str, object]:
        d = self.data
        return {
            "object_poses": {
                name: (d.xpos[i].tolist(), d.xquat[i].tolist()) for name, i in zip(self.object_bodies, self.object_ids)
            },
            "contacts": int(d.ncon),
        }

    def object_contact_forces(self) -> NDArray[np.float64]:
        """Per object: sum of contact normal force magnitudes [N] over its active contacts."""
        out = np.zeros(len(self.object_ids))
        m, d = self.model, self.data
        for k in range(d.ncon):
            c = d.contact[k]
            idx = [self._obj_index.get(int(m.geom_bodyid[g])) for g in (c.geom1, c.geom2)]
            if idx[0] is None and idx[1] is None:
                continue
            mujoco.mj_contactForce(m, d, k, self._f6)
            fn = abs(float(self._f6[0]))  # contact frame: x = normal
            for i in idx:
                if i is not None:
                    out[i] += fn
        return out

    # ---- simulation-only ----------------------------------------------------
    def step(self, n: int) -> None:
        mujoco.mj_step(self.model, self.data, nstep=n)

    def body_poses(self) -> NDArray[np.float64]:
        """(nbody, 7): position [m] + quaternion (w,x,y,z), world frame."""
        return np.hstack([self.data.xpos, self.data.xquat])
