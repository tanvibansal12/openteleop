"""OpenTeleop wire protocol v0.1 (JSON over WebSocket). See packages/protocol/PROTOCOL.md.

Every client command carries a per-connection, strictly increasing `seq`.
Vectors are lists of floats in SI units; quaternions are (w, x, y, z).
"""

from __future__ import annotations

import math
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, field_validator

PROTOCOL_VERSION = "0.8"


class _Msg(BaseModel):
    model_config = ConfigDict(extra="forbid")
    seq: int = Field(ge=0)


def _finite(v: list[float]) -> list[float]:
    if not all(math.isfinite(x) for x in v):
        raise ValueError("must be finite")
    return v


class Hello(_Msg):
    type: Literal["hello"]
    protocol: str


class Ping(_Msg):
    type: Literal["ping"]
    client_time: float  # [ms] client clock; echoed back verbatim


class SelectRobot(_Msg):
    type: Literal["select_robot"]
    robot_id: str
    scene: str = "cubes"
    backend: Literal["mujoco", "hardware"] = "mujoco"  # hardware: gated, see GET /api/backends


class SetArmed(_Msg):
    type: Literal["set_armed"]
    armed: bool


Source = Annotated[str, Field(max_length=32, pattern=r"^[a-z0-9_]+$")]


class JointTargets(_Msg):
    type: Literal["joint_targets"]
    source: Source | None = None  # input device tag recorded with the action
    targets: dict[str, float]

    @field_validator("targets")
    @classmethod
    def _check(cls, v: dict[str, float]) -> dict[str, float]:
        _finite(list(v.values()))
        return v


class CartesianTarget(_Msg):
    type: Literal["cartesian_target"]
    source: Source | None = None
    arm: Source | None = None  # arm id (capabilities.arms[].id); None = first arm
    frame: Literal["world"] = "world"
    position: Annotated[list[float], Field(min_length=3, max_length=3)]
    quaternion: Annotated[list[float], Field(min_length=4, max_length=4)] | None = None
    # Position-only arms: gripper pitch [rad] held by the IK (-pi/2 = straight down); None = hold current.
    approach_pitch: float | None = Field(default=None, ge=-1.5708, le=1.5708, allow_inf_nan=False)

    @field_validator("position", "quaternion")
    @classmethod
    def _check(cls, v: list[float] | None) -> list[float] | None:
        return None if v is None else _finite(v)


class Gripper(_Msg):
    type: Literal["gripper"]
    source: Source | None = None
    arm: Source | None = None
    opening: float = Field(ge=0.0, le=1.0)  # 0 closed, 1 open


class Reset(_Msg):
    type: Literal["reset"]


class Stop(_Msg):
    type: Literal["stop"]


class TakeControl(_Msg):
    """Become the controlling client. The robot is stopped (disarmed, holding) on handover so
    the new owner never inherits motion it did not command."""

    type: Literal["take_control"]


class RecordStart(_Msg):
    type: Literal["record_start"]
    task: str = Field(default="", max_length=500)
    notes: str = Field(default="", max_length=2000)
    control_mode: Source | None = None


class RecordStop(_Msg):
    type: Literal["record_stop"]
    outcome: Literal["success", "failure", "unlabeled"] = "unlabeled"


class PlaybackStart(_Msg):
    type: Literal["playback_start"]
    episode_id: str = Field(max_length=64)
    mode: Literal["state", "command"]


class PlaybackControl(_Msg):
    type: Literal["playback_control"]
    action: Literal["pause", "resume", "stop", "seek"]
    t: float | None = Field(default=None, ge=0.0, allow_inf_nan=False)  # seek time [s]


class TaskStart(_Msg):
    type: Literal["task_start"]
    task_id: str = Field(max_length=64)
    seed: int | None = Field(default=None, ge=0, le=2**31 - 1)  # None = default layout


class TrajectoryWaypointMsg(BaseModel):
    model_config = ConfigDict(extra="forbid")
    position: Annotated[list[float], Field(min_length=3, max_length=3)]
    quaternion: Annotated[list[float], Field(min_length=4, max_length=4)] | None = None
    approach_pitch: float | None = Field(default=None, ge=-1.5708, le=1.5708, allow_inf_nan=False)
    gripper: float | None = Field(default=None, ge=0.0, le=1.0, allow_inf_nan=False)  # opening on arrival
    dwell_s: float | None = Field(default=None, ge=0.0, le=10.0, allow_inf_nan=False)

    @field_validator("position", "quaternion")
    @classmethod
    def _finite(cls, v: list[float] | None) -> list[float] | None:
        if v is not None and not all(math.isfinite(x) for x in v):
            raise ValueError("non-finite value")
        return v


class TrajectoryPathMsg(BaseModel):
    """One arm's waypoints."""

    model_config = ConfigDict(extra="forbid")
    arm: str | None = Field(default=None, max_length=32)
    waypoints: Annotated[list[TrajectoryWaypointMsg], Field(min_length=1, max_length=50)]


class TrajectoryRunMsg(_Msg):
    """Validate the whole path of every listed arm (together), then follow it (see control/trajectory.py)."""

    type: Literal["trajectory_run"]
    paths: Annotated[list[TrajectoryPathMsg], Field(min_length=1, max_length=4)]
    speed: float = Field(gt=0.0, le=0.3, allow_inf_nan=False)  # [m/s] end-effector speed


class TrajectoryCancel(_Msg):
    type: Literal["trajectory_cancel"]


class TaskAbort(_Msg):
    type: Literal["task_abort"]  # aborts a running task (failure) or dismisses a finished one


ClientMessage = Annotated[
    Hello
    | Ping
    | SelectRobot
    | SetArmed
    | JointTargets
    | CartesianTarget
    | Gripper
    | Reset
    | Stop
    | TakeControl
    | RecordStart
    | RecordStop
    | PlaybackStart
    | PlaybackControl
    | TaskStart
    | TaskAbort
    | TrajectoryRunMsg
    | TrajectoryCancel,
    Field(discriminator="type"),
]
client_message = TypeAdapter(ClientMessage)
