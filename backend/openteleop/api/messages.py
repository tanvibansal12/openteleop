"""Server -> client messages of the WebSocket protocol, as types.

These models are the single source for the server half of the protocol (the client half is
`protocol.py`): the frontend's TypeScript types are generated from both (`codegen.py`), and the
test suite validates every message the server actually sends against them (tests/conftest.py).
The server itself keeps sending plain dicts: the 30 Hz state broadcast is not re-validated at
run time. SI units; quaternions (w, x, y, z); world frame +Z up.
"""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, TypeAdapter

Vec3 = Annotated[list[float], Field(min_length=3, max_length=3)]
QuatWXYZ = Annotated[list[float], Field(min_length=4, max_length=4)]


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid")


# ---- capabilities ------------------------------------------------------------


class GripperCaps(_Model):
    joints: list[str]
    home: float = Field(description="Gripper opening at home, 0 closed .. 1 open.")


class ArmCaps(_Model):
    id: str
    joints: list[str]
    home: list[float]
    ik_mode: Literal["position", "pose"]
    ee_site: str
    ee_body: str = Field(description="Body carrying the EE site; its subtree is draggable.")
    gripper: GripperCaps | None
    yaw_pivot: Vec3 | None = Field(
        description="World point on the arm's vertical base axis; null if the first joint is not vertical."
    )
    approach_axis: int | None = Field(
        description="Position-only arms: EE-site frame column along the gripper (pitch is commandable), else null."
    )
    top_down_pitch: float | None = Field(description='"Top-down" pitch preset [rad] for approach_axis arms.')
    ik_locked_joints: list[str] = Field(
        description="Joints Cartesian IK never moves (e.g. SO-101 wrist roll); set via joint targets."
    )


class JointInfo(_Model):
    name: str
    type: Literal["revolute", "prismatic"]
    lower: float
    upper: float
    max_velocity: float


class HardwareCaps(_Model):
    untested: bool
    optional: list[str]


class Workspace(_Model):
    min: Vec3
    max: Vec3


class ControlCaps(_Model):
    gravity_feedforward: bool
    gravity_compensation_physics: bool


class Timing(_Model):
    physics_dt: float
    control_dt: float


class Capabilities(_Model):
    robot_id: str
    display_name: str
    description: str
    source: str
    license: str
    backend: str
    simulated: bool
    hardware: HardwareCaps | None
    scene: str
    topology: str
    control_modes: list[str]
    arms: list[ArmCaps] = Field(description="One per end effector; `joints` is all arms, flat, in arm order.")
    home: list[float]
    joints: list[JointInfo]
    workspace: Workspace
    sensors: list[str]
    optional: list[str]
    notes: list[str]
    cameras: list[str]
    camera_resolution: Annotated[list[int], Field(min_length=2, max_length=2)] = Field(description="[width, height] px")
    control: ControlCaps
    timing: Timing


# ---- state -------------------------------------------------------------------


class IkInfo(_Model):
    seq: int
    status: Literal["converged", "unreachable", "invalid"]
    position_error: float
    orientation_error: float
    iterations: int
    at_joint_limit: bool
    workspace_clamped: bool
    collision: str | None = Field(description="Set when the move was refused (goal unchanged).")
    target_pos: Vec3
    target_quat: QuatWXYZ | None


class GripperState(_Model):
    q: list[float]
    cmd: list[float] = Field(description="Per arm.")
    goal: list[float] = Field(description="Per arm.")


class EePose(_Model):
    arm: str
    pos: Vec3
    quat: QuatWXYZ


class RecordingStatus(_Model):
    episode_id: str
    duration: float


class PlaybackStatus(_Model):
    episode_id: str
    mode: Literal["state", "command"]
    t: float
    duration: float
    index: int
    paused: bool
    done: bool
    max_q_divergence: float | None
    max_object_divergence: float | None


class TaskState(_Model):
    task_id: str
    title: str
    description: str
    status: Literal["running", "success", "failure"]
    end_reason: str | None
    elapsed: float
    time_limit: float
    checks: dict[str, bool] = Field(description="in_zone, resting, released, lifted, (all_arms)")
    dwell: float
    dwell_required: float
    episode_id: str | None
    arms_contacted: list[str]
    seed: int | None = Field(description="Object layout seed; null = default layout.")
    max_lift: float = Field(description="Highest lift of the task object above its start [m].")


class TrajectoryStatus(_Model):
    arms: list[str]
    status: Literal["running", "done", "cancelled"]
    reason: str | None
    t: float
    duration: float
    reached: dict[str, int] = Field(description="Per arm: waypoints reached so far.")
    waypoints: dict[str, int] = Field(description="Per arm: waypoints in the run.")


class StateMsg(_Model):
    type: Literal["state"]
    seq: int
    robot_id: str
    sim_time: float
    server_time: float = Field(description="Unix time [ms].")
    rtf: float
    armed: bool
    owner: int | None
    last_cmd_seq: int
    control_overruns: int
    q: list[float]
    qd: list[float]
    q_cmd: list[float]
    q_goal: list[float]
    gripper: GripperState
    ee: list[EePose]
    ik: dict[str, IkInfo] = Field(description="Per arm, only arms that have received a Cartesian target.")
    contacts: int
    recording: RecordingStatus | None
    playback: PlaybackStatus | None
    task: TaskState | None
    trajectory: TrajectoryStatus | None
    bodies: list[float] = Field(description="nbody * 7: px py pz qw qx qy qz")


# ---- other messages ------------------------------------------------------------


class EpisodeSummary(_Model):
    id: str
    robot_id: str
    scene: str
    created: str
    duration_s: float
    n_samples: int
    outcome: Literal["success", "failure", "unlabeled"]
    task: str
    notes: str
    n_events: int
    autonomous: bool = Field(
        description="Some samples were commanded by the planner (waypoint trajectory), not a person."
    )


class Welcome(_Model):
    type: Literal["welcome"]
    protocol: str
    client_id: int
    capabilities: Capabilities


class RobotLoaded(_Model):
    type: Literal["robot_loaded"]
    capabilities: Capabilities


class ResetDone(_Model):
    type: Literal["reset_done"]
    seq: int


class ControlChanged(_Model):
    type: Literal["control_changed"]
    owner: int


class TrajectoryAccepted(_Model):
    type: Literal["trajectory_accepted"]
    seq: int
    duration: float


class Pong(_Model):
    type: Literal["pong"]
    seq: int
    client_time: float
    server_time: float


class ErrorMsg(_Model):
    type: Literal["error"]
    code: str
    message: str
    seq: int | None = None


class WarningMsg(_Model):
    type: Literal["warning"]
    code: str
    seq: int | None = None


class RecordingStarted(_Model):
    type: Literal["recording_started"]
    episode_id: str


class EpisodeSaved(_Model):
    type: Literal["episode_saved"]
    episode: EpisodeSummary


ServerMessage = Annotated[
    Welcome
    | RobotLoaded
    | ResetDone
    | ControlChanged
    | TrajectoryAccepted
    | Pong
    | ErrorMsg
    | WarningMsg
    | RecordingStarted
    | EpisodeSaved
    | StateMsg,
    Field(discriminator="type"),
]
server_message: TypeAdapter[ServerMessage] = TypeAdapter(ServerMessage)
