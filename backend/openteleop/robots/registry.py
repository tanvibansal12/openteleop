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
class CameraSpec:
    """A camera injected at scene-build time (MuJoCo convention: looks along its -z, y up).

    Orientation: `lookat` (a point in the parent frame: world or `body`) with `up` (a direction in
    that frame), or an explicit `quat` in the parent frame.
    """

    name: str
    pos: tuple[float, float, float]
    body: str = "world"
    lookat: tuple[float, float, float] | None = None
    up: tuple[float, float, float] = (0.0, 0.0, 1.0)
    quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    fovy: float = 60.0  # [deg] vertical field of view


@dataclass(frozen=True)
class Mount:
    """One copy of `RobotSpec.mjcf` placed in the world (for robots composed from one arm file).

    Every name in the copy gets `prefix` (e.g. "left/joint1"), as in Menagerie's own bimanual
    models. `body` is the copy's root body; `pos` / `quat` (w, x, y, z) place it in the world.
    """

    prefix: str
    body: str
    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    # (name in the arm file, name in the scene) for cameras: camera names become dataset keys
    # (observation.images.<name>), so they stay plain identifiers instead of "left/wrist_cam".
    cameras: tuple[tuple[str, str], ...] = ()


@dataclass(frozen=True)
class ArmSpec:
    """One kinematic chain with its own end effector, IK problem and (optional) gripper."""

    id: str  # "arm" for single-arm robots; "left" / "right" for bimanual
    joints: tuple[str, ...]  # driven by IK / arm controls, kinematic order
    actuators: tuple[str, ...]  # position actuators for `joints`, same order
    home: tuple[float, ...]  # [rad or m]
    max_joint_velocity: tuple[float, ...]  # [rad/s or m/s], enforced by the safety layer
    ee_site: str
    ik_mode: IkMode
    root_body: str  # subtree root: used to attribute contacts to this arm
    gripper: GripperSpec | None = None
    gripper_home: float = 1.0  # normalised opening
    # Position-only arms: tool-frame axis (column of the EE site frame) pointing along the
    # gripper; IK holds its pitch in the null space of the position task (see IkSolver).
    approach_axis: int | None = None
    # "Top-down" preset for the approach pitch [rad]: the steepest pitch the arm can hold across
    # most of its tabletop workspace (measured for the SO-101: -80 deg held within 1 deg at 138/164
    # reachable sample points; -90 deg at only 10/163).
    top_down_pitch: float | None = None
    # Joints Cartesian IK never moves (kept at their current value; set them in joint control).
    ik_locked_joints: tuple[str, ...] = ()


@dataclass(frozen=True)
class RobotSpec:
    id: str
    display_name: str
    description: str
    mjcf: Path
    source: str
    license: str
    arms: tuple[ArmSpec, ...]
    control_modes: tuple[ControlMode, ...]
    topology: Literal["single_arm", "bimanual", "dexterous"] = "single_arm"
    backends: tuple[str, ...] = ("mujoco",)
    # Empty: `mjcf` is the whole robot. Otherwise the scene holds one prefixed copy per mount.
    mounts: tuple[Mount, ...] = ()
    sensors: tuple[str, ...] = ("joint_position", "joint_velocity")
    extra_sites: tuple[SiteSpec, ...] = ()
    extra_cameras: tuple[CameraSpec, ...] = ()
    # Cameras offered as observations (model cameras or extra_cameras), and their default size.
    cameras: tuple[str, ...] = ()
    camera_resolution: tuple[int, int] = (320, 240)  # (width, height) [px]
    # Axis-aligned workspace box in world frame [m]; Cartesian targets are clamped to it.
    workspace_min: tuple[float, float, float] = (-1.0, -1.0, 0.0)
    workspace_max: tuple[float, float, float] = (1.0, 1.0, 1.0)
    # Object spawn region for scenes (world frame, metres).
    object_region: tuple[tuple[float, float], tuple[float, float]] = ((0.2, 0.3), (-0.1, 0.1))
    cube_half_size: float = 0.02
    # Seeded task starts: cube yaw is drawn from [-object_yaw_range, +object_yaw_range] [rad].
    object_yaw_range: float = 0.4
    # Model the vendor controller's gravity compensation (MuJoCo body `gravcomp`). Only
    # true when the real robot's own low-level controller compensates gravity.
    gravity_compensation: bool = False
    # Controller-side gravity feed-forward (openteleop.control.gravity): physics keeps full
    # gravity, the position setpoints are offset by g(q_cmd) / kp. Use when the arm's servos
    # sag and the real robot's controller could apply the same offset.
    gravity_feedforward: bool = False
    # Pick-and-place target zone on the work surface: ((x, y) centre [m], half-width [m]).
    # Must be IK-reachable at cube height; None disables place tasks for this robot.
    place_zone: tuple[tuple[float, float], float] | None = None
    notes: tuple[str, ...] = field(default_factory=tuple)

    # Flat views over all arms (arm order, then joint order). The runtime keeps one joint
    # vector for the whole robot; IK, end effectors and grippers are per arm.
    @property
    def arm_joints(self) -> tuple[str, ...]:
        return tuple(j for a in self.arms for j in a.joints)

    @property
    def arm_actuators(self) -> tuple[str, ...]:
        return tuple(x for a in self.arms for x in a.actuators)

    @property
    def home(self) -> tuple[float, ...]:
        return tuple(x for a in self.arms for x in a.home)

    @property
    def max_joint_velocity(self) -> tuple[float, ...]:
        return tuple(x for a in self.arms for x in a.max_joint_velocity)

    def arm(self, arm_id: str | None) -> ArmSpec:
        """Arm by id; None selects the first arm."""
        if arm_id is None:
            return self.arms[0]
        for a in self.arms:
            if a.id == arm_id:
                return a
        raise KeyError(f"{self.id} has no arm '{arm_id}'; arms: {[a.id for a in self.arms]}")


SO101 = RobotSpec(
    id="so101",
    display_name="SO-101",
    description="The Robot Studio SO-101: low-cost 5-DoF arm + 1-DoF parallel jaw (Feetech STS3215 servos).",
    mjcf=VENDOR / "robotstudio_so101" / "so101.xml",
    source="google-deepmind/mujoco_menagerie robotstudio_so101",
    license="Apache-2.0",
    arms=(
        ArmSpec(
            id="arm",
            joints=("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"),
            actuators=("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"),
            # "Ready" pose: EE ~(0.20, 0, 0.12) m, jaws ~30 deg from vertical, >=0.26 rad from all limits.
            home=(0.0, -1.0, 0.65, 1.4, 0.0),
            # STS3215 no-load speed is ~0.222 s/60deg (~4.7 rad/s); we cap well below it.
            max_joint_velocity=(1.5, 1.5, 1.5, 2.0, 2.5),
            ee_site="gripperframe",
            # 5 DoF cannot track an arbitrary 6-DoF pose: drag controls position only.
            ik_mode="position",
            approach_axis=0,  # gripperframe x points from the wrist to the jaw tips (measured: 0.99)
            top_down_pitch=-1.3963,  # -80 deg
            # The gripper point is only 12 mm off the roll axis, so roll is a weak position joint: the
            # solver spun it 60-160 deg for a few mm near limits. Roll is the operator's (joint control).
            ik_locked_joints=("wrist_roll",),
            root_body="base",
            gripper=GripperSpec(actuator="gripper", ctrl_closed=-0.17, ctrl_open=1.4, joints=("gripper",)),
            gripper_home=0.0,
        ),
    ),
    control_modes=("direct", "joint", "cartesian"),
    workspace_min=(-0.45, -0.45, 0.0),
    workspace_max=(0.45, 0.45, 0.45),
    object_region=((0.18, 0.26), (-0.08, 0.08)),
    cube_half_size=0.0125,
    place_zone=((0.20, 0.14), 0.035),
    extra_cameras=(CameraSpec(name="front", pos=(0.62, 0.0, 0.36), lookat=(0.2, 0.0, 0.05), fovy=50.0),),
    cameras=("front", "wrist_cam"),  # wrist_cam: Menagerie camera on the SO-101 camera mount
    notes=("Orientation is not independently controllable (5-DoF arm).",),
)

FRANKA = RobotSpec(
    id="franka_panda",
    display_name="Franka Emika Panda",
    description="Franka Emika Panda: 7-DoF redundant arm with Franka Hand parallel gripper.",
    mjcf=VENDOR / "franka_emika_panda" / "panda.xml",
    source="google-deepmind/mujoco_menagerie franka_emika_panda",
    license="Apache-2.0",
    arms=(
        ArmSpec(
            id="arm",
            joints=tuple(f"joint{i}" for i in range(1, 8)),
            actuators=tuple(f"actuator{i}" for i in range(1, 8)),
            home=(0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853),
            # Datasheet limits are 2.175 (j1-4) / 2.61 (j5-7) rad/s; teleop uses ~50%.
            max_joint_velocity=(1.0, 1.0, 1.0, 1.0, 1.3, 1.3, 1.3),
            ee_site="tcp",
            ik_mode="pose",
            root_body="link0",
            # actuator8 drives the finger tendon; Menagerie maps ctrl [0, 255] -> [0, 0.04] m.
            gripper=GripperSpec(
                actuator="actuator8", ctrl_closed=0.0, ctrl_open=255.0, joints=("finger_joint1", "finger_joint2")
            ),
            gripper_home=1.0,
        ),
    ),
    control_modes=("direct", "joint", "cartesian"),
    # Franka Hand TCP: 0.1034 m along the hand z axis (Franka documentation).
    extra_sites=(SiteSpec(name="tcp", body="hand", pos=(0.0, 0.0, 0.1034)),),
    extra_cameras=(
        CameraSpec(name="front", pos=(1.35, 0.0, 0.75), lookat=(0.5, 0.0, 0.1), fovy=50.0),
        # Top-down view of the workspace; image up = world +x (away from the robot base).
        CameraSpec(name="overhead", pos=(0.5, 0.0, 1.4), lookat=(0.5, 0.0, 0.0), up=(1.0, 0.0, 0.0), fovy=55.0),
    ),
    # No wrist camera: Menagerie's Panda has none, and an invented mount would not match any
    # real setup. Fixed cameras only.
    cameras=("front", "overhead"),
    workspace_min=(-0.85, -0.85, 0.0),
    workspace_max=(0.85, 0.85, 1.1),
    object_region=((0.45, 0.6), (-0.15, 0.15)),
    cube_half_size=0.025,
    # libfranka joint position/impedance control runs on top of the robot's internal
    # gravity compensation; Menagerie's PD actuators do not include it.
    gravity_compensation=True,
    place_zone=((0.45, 0.30), 0.06),
)


def _aloha_arm(side: str) -> ArmSpec:
    names = ("waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate")
    return ArmSpec(
        id=side,
        joints=tuple(f"{side}/{n}" for n in names),
        actuators=tuple(f"{side}/{n}" for n in names),
        home=(0.0, -0.96, 1.16, 0.0, -0.3, 0.0),  # Menagerie "neutral_pose" keyframe
        # Conservative teleop caps for the ViperX 300 Dynamixel joints (not datasheet maxima).
        max_joint_velocity=(1.5, 1.5, 1.5, 2.0, 2.0, 2.5),
        ee_site=f"{side}/gripper",
        ik_mode="pose",
        root_body=f"{side}/base_link",
        # Finger slide actuator, ctrl in metres (Menagerie ctrlrange 0.002..0.037).
        gripper=GripperSpec(
            actuator=f"{side}/gripper",
            ctrl_closed=0.002,
            ctrl_open=0.037,
            joints=(f"{side}/left_finger", f"{side}/right_finger"),
        ),
        gripper_home=1.0,
    )


ALOHA = RobotSpec(
    id="aloha",
    display_name="ALOHA 2 (bimanual)",
    description="ALOHA 2: two ViperX 300 6-DoF arms facing each other across a table, parallel grippers.",
    mjcf=VENDOR / "aloha" / "aloha.xml",
    source="google-deepmind/mujoco_menagerie aloha (Trossen Robotics, ALOHA 2 team)",
    license="BSD-3-Clause",
    arms=(_aloha_arm("left"), _aloha_arm("right")),
    control_modes=("direct", "joint", "cartesian"),
    topology="bimanual",
    workspace_min=(-0.6, -0.45, 0.0),
    workspace_max=(0.6, 0.45, 0.6),
    # Top-down grasps: the left arm reaches x <= 0 but not x = +0.2 (and vice versa), so a
    # cube on the left and the zone on the right require a handover near x = 0.
    object_region=((-0.26, -0.20), (-0.05, 0.15)),
    cube_half_size=0.02,
    place_zone=((0.22, 0.05), 0.05),
    # Menagerie's ALOHA cameras (wrist cams match a RealSense D405's field of view).
    cameras=("teleoperator_pov", "wrist_cam_left", "wrist_cam_right"),
    # The sysID'd P gains alone sag ~16 mm at the neutral pose; physics stays unmodified.
    gravity_feedforward=True,
    notes=(
        "Arm bases at x = -0.469 (left) and +0.469 (right); work surface = tabletop (z = 0).",
        "Gravity feed-forward on the position setpoints (controller-side; untested on hardware).",
    ),
)

YAM_MJCF = VENDOR / "i2rt_yam" / "yam_linear_4310.xml"
YAM_SOURCE = "google-deepmind/mujoco_menagerie i2rt_yam (yam_linear_4310: YAM / YAM Pro, linear_4310 gripper)"
YAM_NOTES = (
    ("Simulation only: no YAM hardware adapter yet. Joint order and signs against the real arm are unverified."),
    (
        "Menagerie's model applies the arm's gravity compensation itself (body gravcomp), matching "
        "I2RT's controller; nothing is added on top."
    ),
    (
        "Measured: the 109 g wrist camera is the one uncompensated body, so the arm holds home "
        "2.8 mm low (0.27 deg at joint2). Whether the real controller compensates it is unknown."
    ),
)


def _yam_arm(arm_id: str, prefix: str = "") -> ArmSpec:
    joints = tuple(f"{prefix}joint{i}" for i in range(1, 7))
    return ArmSpec(
        id=arm_id,
        joints=joints,
        actuators=joints,  # Menagerie names each position actuator after its joint
        # Measured: top-down grasp frame 12 cm above (0.30, 0) m from the base, fingers along
        # the base's x axis; joint4 is the closest to a limit (0.37 rad).
        home=(0.0, 1.675, 1.425, -1.32, 0.0, 0.0),
        # Conservative teleop caps (not DM4340 / DM4310 datasheet maxima).
        max_joint_velocity=(1.5, 1.5, 1.5, 2.0, 2.0, 2.5),
        ee_site=f"{prefix}grasp_site",  # between the finger pads; z axis points out of the gripper
        ik_mode="pose",
        root_body=f"{prefix}arm",
        # Finger slide in metres: open 47.5 mm per finger; closed is 5 mm past contact, which
        # Menagerie provides so the 50 N-per-pad force limit can squeeze a grasped object.
        gripper=GripperSpec(
            actuator=f"{prefix}gripper",
            ctrl_closed=-0.005,
            ctrl_open=0.0475,
            joints=(f"{prefix}left_finger", f"{prefix}right_finger"),
        ),
        gripper_home=1.0,
    )


YAM = RobotSpec(
    id="yam",
    display_name="I2RT YAM",
    description="I2RT YAM: 6-DoF arm (Damiao motors) with the linear_4310 parallel gripper and a wrist D405.",
    mjcf=YAM_MJCF,
    source=YAM_SOURCE,
    license="MIT",
    arms=(_yam_arm("arm"),),
    control_modes=("direct", "joint", "cartesian"),
    # Measured: top-down grasps at cube height solve (floor-free) out to ~0.5 m from the base.
    workspace_min=(-0.55, -0.55, 0.0),
    workspace_max=(0.55, 0.55, 0.6),
    object_region=((0.22, 0.34), (-0.12, 0.12)),
    cube_half_size=0.02,
    place_zone=((0.30, 0.24), 0.05),
    extra_cameras=(CameraSpec(name="front", pos=(0.95, 0.0, 0.5), lookat=(0.3, 0.0, 0.05), fovy=50.0),),
    cameras=("front", "wrist_cam"),  # wrist_cam: Menagerie's D405 on I2RT's bracket
    notes=YAM_NOTES,
)

# Two YAMs side by side, both facing +x (the operator stands behind them, so "left" is +y).
# The 0.6 m spacing is our choice, not an I2RT station dimension.
YAM_PAIR_HALF_SPACING = 0.30

YAM_BIMANUAL = RobotSpec(
    id="yam_bimanual",
    display_name="I2RT YAM pair (bimanual)",
    description="Two I2RT YAM arms side by side, 0.6 m apart, linear_4310 grippers and wrist D405s.",
    mjcf=YAM_MJCF,
    source=YAM_SOURCE,
    license="MIT",
    mounts=(
        Mount("left/", "arm", (0.0, YAM_PAIR_HALF_SPACING, 0.0), cameras=(("left/wrist_cam", "wrist_cam_left"),)),
        Mount("right/", "arm", (0.0, -YAM_PAIR_HALF_SPACING, 0.0), cameras=(("right/wrist_cam", "wrist_cam_right"),)),
    ),
    arms=(_yam_arm("left", "left/"), _yam_arm("right", "right/")),
    control_modes=("direct", "joint", "cartesian"),
    topology="bimanual",
    workspace_min=(-0.5, -0.85, 0.0),
    workspace_max=(0.6, 0.85, 0.6),
    # Cube in front of the left arm, zone in front of the right, so placing needs a handover (as
    # on ALOHA). Measured top-down at cube height: left reaches 36/36 region points and 0/9 zone
    # points; right reaches 9/9 zone points and 1/36 region points (the corner nearest it).
    object_region=((0.20, 0.34), (0.17, 0.33)),
    cube_half_size=0.02,
    place_zone=((0.28, -0.22), 0.05),
    extra_cameras=(CameraSpec(name="front", pos=(1.1, 0.0, 0.65), lookat=(0.3, 0.0, 0.05), fovy=55.0),),
    cameras=("front", "wrist_cam_left", "wrist_cam_right"),
    notes=YAM_NOTES,
)

ROBOTS: dict[str, RobotSpec] = {r.id: r for r in (SO101, FRANKA, ALOHA, YAM, YAM_BIMANUAL)}


def get_robot(robot_id: str) -> RobotSpec:
    try:
        return ROBOTS[robot_id]
    except KeyError as exc:
        raise KeyError(f"unknown robot '{robot_id}'; known: {sorted(ROBOTS)}") from exc
