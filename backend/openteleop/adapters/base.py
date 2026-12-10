"""Robot adapter interface: the boundary between the runtime and a simulator or real robot.

The runtime owns command validation, velocity limiting and IK; an adapter only
executes already-validated joint-space position targets and reports measured state.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol, runtime_checkable

import numpy as np
from numpy.typing import NDArray


@dataclass(frozen=True)
class JointInfo:
    name: str
    type: str  # "revolute" | "prismatic"
    lower: float  # [rad] or [m]
    upper: float
    max_velocity: float  # [rad/s] or [m/s]


@dataclass(frozen=True)
class ArmInfo:
    id: str
    joints: tuple[str, ...]
    ee_site: str
    ik_mode: str
    has_gripper: bool


@dataclass(frozen=True)
class Capabilities:
    robot_id: str
    backend: str  # "mujoco" | "hardware:<name>"
    simulated: bool
    arm_joints: tuple[JointInfo, ...]  # all arms, flat (arm order, then joint order)
    arms: tuple[ArmInfo, ...]
    optional: frozenset[str] = field(default_factory=frozenset)  # e.g. {"contact_sensing", "object_poses"}


@dataclass
class RobotState:
    time: float  # [s] backend clock (sim time for MuJoCo)
    q: NDArray[np.float64]  # all arm joint positions (flat)
    qd: NDArray[np.float64]  # all arm joint velocities (flat)
    gripper_q: NDArray[np.float64]  # raw gripper joint positions (all arms, flat)
    ee_pos: NDArray[np.float64]  # (n_arms, 3) [m] world
    ee_quat: NDArray[np.float64]  # (n_arms, 4) (w, x, y, z) world


@runtime_checkable
class RobotAdapter(Protocol):
    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def capabilities(self) -> Capabilities: ...
    def get_state(self) -> RobotState: ...
    def set_joint_targets(self, q: NDArray[np.float64]) -> None: ...
    def set_grippers(self, openings: NDArray[np.float64]) -> None: ...  # per arm, normalised
    def reset(self) -> None: ...
    def stop(self) -> None: ...
    def observations(self) -> dict[str, object]: ...
