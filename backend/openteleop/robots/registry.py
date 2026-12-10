"""Robot registry: declarative description of every supported embodiment.

Nothing in the runtime, kinematics, safety layer or frontend is robot-specific; it
all reads from a `RobotSpec`. Adding a robot means adding an entry here (plus its
MJCF), not touching control code.

Conventions (see docs/ARCHITECTURE.md §Conventions):
  * SI units: metres, radians, seconds.
  * World frame: MuJoCo world, +Z up, right-handed. Robot base sits at the origin.
  * Quaternions: (w, x, y, z), Hamilton, as MuJoCo.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal

REPO_ROOT = Path(__file__).resolve().parents[3]
VENDOR = REPO_ROOT / "robots" / "_vendor" / "mujoco_menagerie"

ControlMode = Literal["joint", "direct", "cartesian"]
IkMode = Literal["position", "pose"]


@dataclass(frozen=True)
class GripperSpec:
    """Maps a normalised opening in [0, 1] (0 = closed, 1 = open) to actuator ctrl."""

    actuator: str
    ctrl_closed: float
    ctrl_open: float
    # Joint(s) whose position is reported as gripper feedback.
    joints: tuple[str, ...]


@dataclass(frozen=True)
class SiteSpec:
    """An extra site injected into the vendored MJCF at scene-build time."""

    name: str
    body: str
    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class RobotSpec:
    id: str
    display_name: str
    description: str
    mjcf: Path
    source: str
    license: str
    # Joints driven by IK / arm controls, in kinematic order. Each must have a
    # position actuator with the same name listed in `arm_actuators`.
    arm_joints: tuple[str, ...]
    arm_actuators: tuple[str, ...]
    home: tuple[float, ...]  # arm joint positions [rad or m]
    max_joint_velocity: tuple[float, ...]  # [rad/s or m/s], enforced by the safety layer
    ee_site: str
    ik_mode: IkMode
    gripper: GripperSpec | None
    gripper_home: float  # normalised opening
    control_modes: tuple[ControlMode, ...]
    topology: Literal["single_arm", "bimanual", "dexterous"] = "single_arm"
    backends: tuple[str, ...] = ("mujoco",)
    sensors: tuple[str, ...] = ("joint_position", "joint_velocity")
    extra_sites: tuple[SiteSpec, ...] = ()
    # Axis-aligned workspace box in world frame [m]; Cartesian targets are clamped to it.
    workspace_min: tuple[float, float, float] = (-1.0, -1.0, 0.0)
    workspace_max: tuple[float, float, float] = (1.0, 1.0, 1.0)
    # Object spawn region for scenes (world frame, metres).
    object_region: tuple[tuple[float, float], tuple[float, float]] = ((0.2, 0.3), (-0.1, 0.1))
    cube_half_size: float = 0.02
    # Model the vendor controller's gravity compensation (MuJoCo body `gravcomp`). Only
    # true when the real robot's own low-level controller compensates gravity.
    gravity_compensation: bool = False
    # Pick-and-place target zone on the work surface: ((x, y) centre [m], half-width [m]).
    # Must be IK-reachable at cube height; None disables place tasks for this robot.
    place_zone: tuple[tuple[float, float], float] | None = None
    notes: tuple[str, ...] = field(default_factory=tuple)


SO101 = RobotSpec(
    id="so101",
    display_name="SO-101",
    description="The Robot Studio SO-101: low-cost 5-DoF arm + 1-DoF parallel jaw (Feetech STS3215 servos).",
    mjcf=VENDOR / "robotstudio_so101" / "so101.xml",
    source="google-deepmind/mujoco_menagerie robotstudio_so101",
    license="Apache-2.0",
    arm_joints=("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"),
    arm_actuators=("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"),
    # "Ready" pose: EE ~(0.20, 0, 0.12) m, jaws ~30 deg from vertical, >=0.26 rad from all limits.
    home=(0.0, -1.0, 0.65, 1.4, 0.0),
    # STS3215 no-load speed is ~0.222 s/60deg (~4.7 rad/s); we cap well below it.
    max_joint_velocity=(1.5, 1.5, 1.5, 2.0, 2.5),
    ee_site="gripperframe",
    # 5 DoF cannot track an arbitrary 6-DoF pose: drag controls position only.
    ik_mode="position",
    gripper=GripperSpec(actuator="gripper", ctrl_closed=-0.17, ctrl_open=1.4, joints=("gripper",)),
    gripper_home=0.0,
    control_modes=("direct", "joint", "cartesian"),
    workspace_min=(-0.45, -0.45, 0.0),
    workspace_max=(0.45, 0.45, 0.45),
    object_region=((0.18, 0.26), (-0.08, 0.08)),
    cube_half_size=0.0125,
    place_zone=((0.20, 0.14), 0.035),
    notes=("Orientation is not independently controllable (5-DoF arm).",),
)

FRANKA = RobotSpec(
    id="franka_panda",
    display_name="Franka Emika Panda",
    description="Franka Emika Panda: 7-DoF redundant arm with Franka Hand parallel gripper.",
    mjcf=VENDOR / "franka_emika_panda" / "panda.xml",
    source="google-deepmind/mujoco_menagerie franka_emika_panda",
    license="Apache-2.0",
    arm_joints=tuple(f"joint{i}" for i in range(1, 8)),
    arm_actuators=tuple(f"actuator{i}" for i in range(1, 8)),
    home=(0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853),
    # Datasheet limits are 2.175 (j1-4) / 2.61 (j5-7) rad/s; teleop uses ~50%.
    max_joint_velocity=(1.0, 1.0, 1.0, 1.0, 1.3, 1.3, 1.3),
    ee_site="tcp",
    ik_mode="pose",
    # actuator8 drives the finger tendon; Menagerie maps ctrl [0, 255] -> [0, 0.04] m.
    gripper=GripperSpec(
        actuator="actuator8", ctrl_closed=0.0, ctrl_open=255.0, joints=("finger_joint1", "finger_joint2")
    ),
    gripper_home=1.0,
    control_modes=("direct", "joint", "cartesian"),
    # Franka Hand TCP: 0.1034 m along the hand z axis (Franka documentation).
    extra_sites=(SiteSpec(name="tcp", body="hand", pos=(0.0, 0.0, 0.1034)),),
    workspace_min=(-0.85, -0.85, 0.0),
    workspace_max=(0.85, 0.85, 1.1),
    object_region=((0.45, 0.6), (-0.15, 0.15)),
    cube_half_size=0.025,
    place_zone=((0.45, 0.30), 0.06),
    # libfranka joint position/impedance control runs on top of the robot's internal
    # gravity compensation; Menagerie's PD actuators do not include it.
    gravity_compensation=True,
)

ROBOTS: dict[str, RobotSpec] = {r.id: r for r in (SO101, FRANKA)}


def get_robot(robot_id: str) -> RobotSpec:
    try:
        return ROBOTS[robot_id]
    except KeyError as exc:
        raise KeyError(f"unknown robot '{robot_id}'; known: {sorted(ROBOTS)}") from exc
