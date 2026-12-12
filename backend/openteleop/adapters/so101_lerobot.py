"""SO-101 hardware adapter SKELETON via LeRobot's `SO101Follower`.

    ****************************************************************************************
    *  UNTESTED. This has never been run against a physical SO-101. The joint zero offsets, *
    *  signs and gripper range below are placeholders, not a validated calibration.         *
    *  It is not registered in the server or the UI, and the Runtime cannot drive it yet    *
    *  (the Runtime still assumes the MuJoCo adapter: model/data, step()).                  *
    ****************************************************************************************

What it does: implements the `RobotAdapter` protocol on top of LeRobot's Feetech bus driver,
converting between OpenTeleop's units (rad, simulator joint zero, normalised gripper opening)
and LeRobot's (`use_degrees=True`: calibrated degrees; gripper 0..100 %).

Safety gates (all required before any motor is touched):
  * `activate=True` in the constructor AND the environment variable
    `OPENTELEOP_ENABLE_HARDWARE=so101`.
  * An existing LeRobot calibration for `robot_name` (this adapter never runs the interactive
    calibration; do that with `lerobot-calibrate` first).
  * LeRobot's own `max_relative_target` per-step clamp is always set (default 5 degrees).
  * Targets are clipped to the simulator's joint limits before conversion.
The software STOP is not an emergency stop. Use an independent, physical power cut-off.

Before anyone relies on this: measure each joint's sign and zero offset between the Menagerie
model and the calibrated arm (`JointMap`), measure the gripper's closed/open percentages, and
validate at low speed with the arm unloaded and an e-stop in reach.
"""

from __future__ import annotations

import math
import os
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any, Protocol

import mujoco
import numpy as np
from numpy.typing import NDArray

from openteleop.adapters.base import ArmInfo, Capabilities, JointInfo, RobotState
from openteleop.robots.registry import RobotSpec, get_robot
from openteleop.simulation.scene import build_scene

ENABLE_ENV = "OPENTELEOP_ENABLE_HARDWARE"
ENABLE_VALUE = "so101"


class HardwareNotEnabled(RuntimeError):
    pass


@dataclass(frozen=True)
class JointMap:
    """q_sim [rad] = sign * radians(deg_lerobot) + offset. PLACEHOLDER values: not measured."""

    sign: float = 1.0
    offset: float = 0.0  # [rad]

    def to_sim(self, deg: float) -> float:
        return self.sign * math.radians(deg) + self.offset

    def to_lerobot(self, q: float) -> float:
        return math.degrees((q - self.offset) / self.sign)


@dataclass(frozen=True)
class So101Calibration:
    joints: dict[str, JointMap] = field(default_factory=dict)  # missing joint -> identity placeholder
    gripper_closed_pct: float = 0.0  # LeRobot gripper.pos for opening 0 (PLACEHOLDER)
    gripper_open_pct: float = 100.0  # LeRobot gripper.pos for opening 1 (PLACEHOLDER)
    validated: bool = False  # set True only after measuring the above on the physical arm

    def joint(self, name: str) -> JointMap:
        return self.joints.get(name, JointMap())


class FollowerLike(Protocol):
    """The subset of `lerobot.robots.so_follower.SOFollower` used here (lets tests inject a fake)."""

    is_calibrated: bool

    def connect(self, calibrate: bool = True) -> None: ...
    def disconnect(self) -> None: ...
    def get_observation(self) -> dict[str, Any]: ...
    def send_action(self, action: dict[str, Any]) -> dict[str, Any]: ...


def _lerobot_follower(port: str, robot_name: str, max_relative_target_deg: float) -> FollowerLike:
    try:
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    except ImportError as e:  # pragma: no cover - optional dependency
        raise RuntimeError('SO-101 hardware needs the optional dependency: pip install -e "backend[hardware]"') from e
    cfg = SO101FollowerConfig(port=port, id=robot_name, use_degrees=True, max_relative_target=max_relative_target_deg)
    follower: FollowerLike = SO101Follower(cfg)
    return follower


class So101LerobotAdapter:
    """RobotAdapter for a physical SO-101 follower arm. UNTESTED (see module docstring)."""

    MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")

    def __init__(
        self,
        port: str,
        robot_name: str = "openteleop_so101",
        *,
        activate: bool = False,
        calibration: So101Calibration | None = None,
        max_relative_target_deg: float = 5.0,
        follower_factory: Callable[[str, str, float], FollowerLike] = _lerobot_follower,
    ):
        if not activate or os.environ.get(ENABLE_ENV) != ENABLE_VALUE:
            raise HardwareNotEnabled(
                f"SO-101 hardware adapter is untested and disabled: pass activate=True and set "
                f"{ENABLE_ENV}={ENABLE_VALUE}, with a physical e-stop in reach."
            )
        self.robot: RobotSpec = get_robot("so101")
        arm = self.robot.arms[0]
        if tuple(arm.joints) != self.MOTORS or arm.gripper is None:
            raise RuntimeError("registry SO-101 joints no longer match LeRobot's motor names")
        self.arm = arm
        self.gripper = arm.gripper
        self.calibration = calibration or So101Calibration()
        self.port, self.robot_name = port, robot_name
        self._follower = follower_factory(port, robot_name, max_relative_target_deg)
        self._connected = False
        # Kinematics-only model for end-effector FK (same compiled model as the simulator).
        self._model = build_scene(self.robot, "empty", 0).model
        self._data = mujoco.MjData(self._model)
        J = mujoco.mjtObj.mjOBJ_JOINT
        self._qadr = np.array([self._model.jnt_qposadr[mujoco.mj_name2id(self._model, J, j)] for j in arm.joints])
        self._site = int(mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_SITE, arm.ee_site))
        jids = [mujoco.mj_name2id(self._model, J, j) for j in arm.joints]
        self.lower = np.array([self._model.jnt_range[j][0] for j in jids])
        self.upper = np.array([self._model.jnt_range[j][1] for j in jids])
        self._last: tuple[float, NDArray[np.float64]] | None = None  # (monotonic time, q) for qd

    # ---- unit conversion (pure) ---------------------------------------------------------
    def to_lerobot_action(self, q: NDArray[np.float64], opening: float | None) -> dict[str, float]:
        qc = np.clip(np.asarray(q, dtype=float), self.lower, self.upper)
        out = {f"{n}.pos": self.calibration.joint(n).to_lerobot(float(v)) for n, v in zip(self.MOTORS, qc)}
        if opening is not None:
            out["gripper.pos"] = self.gripper_pct(opening)
        return out

    def gripper_pct(self, opening: float) -> float:
        c = self.calibration
        o = float(np.clip(opening, 0.0, 1.0))
        return c.gripper_closed_pct + o * (c.gripper_open_pct - c.gripper_closed_pct)

    def from_lerobot_observation(self, obs: dict[str, Any]) -> tuple[NDArray[np.float64], float]:
        """-> (arm q [rad], gripper opening in [0, 1])."""
        q = np.array([self.calibration.joint(n).to_sim(float(obs[f"{n}.pos"])) for n in self.MOTORS])
        c = self.calibration
        span = c.gripper_open_pct - c.gripper_closed_pct
        opening = float(np.clip((float(obs["gripper.pos"]) - c.gripper_closed_pct) / span, 0.0, 1.0))
        return q, opening

    # ---- RobotAdapter -------------------------------------------------------------------
    def connect(self) -> None:
        self._follower.connect(calibrate=False)  # never start the interactive calibration from here
        if not self._follower.is_calibrated:
            self._follower.disconnect()
            raise RuntimeError(f"no LeRobot calibration for '{self.robot_name}': run lerobot-calibrate first")
        self._connected = True

    def disconnect(self) -> None:
        if self._connected:
            self._follower.disconnect()  # LeRobot default disables torque: the arm will go limp
            self._connected = False

    def capabilities(self) -> Capabilities:
        joints = tuple(
            JointInfo(n, "revolute", float(lo), float(hi), float(v))
            for n, lo, hi, v in zip(self.arm.joints, self.lower, self.upper, self.arm.max_joint_velocity)
        )
        arms = (ArmInfo(self.arm.id, self.arm.joints, self.arm.ee_site, self.arm.ik_mode, True),)
        return Capabilities(
            robot_id="so101",
            backend="hardware:so101_lerobot",
            simulated=False,
            arm_joints=joints,
            arms=arms,
            optional=frozenset({"untested"} | (set() if self.calibration.validated else {"unvalidated_calibration"})),
        )

    def _require(self) -> None:
        if not self._connected:
            raise RuntimeError("not connected")

    def get_state(self) -> RobotState:
        self._require()
        now = time.monotonic()
        q, opening = self.from_lerobot_observation(self._follower.get_observation())
        qd = np.zeros_like(q)
        if self._last is not None and now > self._last[0]:
            qd = (q - self._last[1]) / (now - self._last[0])  # finite difference: the bus reports no velocity
        self._last = (now, q)
        self._data.qpos[self._qadr] = q
        mujoco.mj_kinematics(self._model, self._data)
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, self._data.site_xmat[self._site])
        g = self.gripper
        return RobotState(
            time=now,
            q=q,
            qd=qd,
            gripper_q=np.array([g.ctrl_closed + opening * (g.ctrl_open - g.ctrl_closed)]),  # sim-equivalent jaw angle
            ee_pos=self._data.site_xpos[self._site].copy()[None, :],
            ee_quat=quat[None, :],
        )

    def set_joint_targets(self, q: NDArray[np.float64]) -> None:
        self._require()
        if not np.all(np.isfinite(q)) or len(q) != len(self.MOTORS):
            raise ValueError("joint targets must be 5 finite values")
        self._follower.send_action(self.to_lerobot_action(q, None))

    def set_grippers(self, openings: NDArray[np.float64]) -> None:
        self._require()
        if len(openings) != 1 or not np.isfinite(openings[0]):
            raise ValueError("expected one finite gripper opening")
        self._follower.send_action({"gripper.pos": self.gripper_pct(float(openings[0]))})

    def reset(self) -> None:
        raise NotImplementedError("a physical arm cannot be reset; move it home under supervision")

    def stop(self) -> None:
        """Hold the measured position (software stop; NOT an emergency stop)."""
        self.set_joint_targets(self.get_state().q)

    def observations(self) -> dict[str, object]:
        return {}  # no object poses or contacts on hardware
