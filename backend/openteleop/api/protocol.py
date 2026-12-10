"""OpenTeleop wire protocol v0.1 (JSON over WebSocket). See packages/protocol/PROTOCOL.md.

Every client command carries a per-connection, strictly increasing `seq`.
Vectors are lists of floats in SI units; quaternions are (w, x, y, z).
"""

from __future__ import annotations

import math
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, field_validator

PROTOCOL_VERSION = "0.1"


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


class SetArmed(_Msg):
    type: Literal["set_armed"]
    armed: bool


class JointTargets(_Msg):
    type: Literal["joint_targets"]
    targets: dict[str, float]

    @field_validator("targets")
    @classmethod
    def _check(cls, v: dict[str, float]) -> dict[str, float]:
        _finite(list(v.values()))
        return v


class CartesianTarget(_Msg):
    type: Literal["cartesian_target"]
    frame: Literal["world"] = "world"
    position: Annotated[list[float], Field(min_length=3, max_length=3)]
    quaternion: Annotated[list[float], Field(min_length=4, max_length=4)] | None = None

    @field_validator("position", "quaternion")
    @classmethod
    def _check(cls, v: list[float] | None) -> list[float] | None:
        return None if v is None else _finite(v)


class Gripper(_Msg):
    type: Literal["gripper"]
    opening: float = Field(ge=0.0, le=1.0)  # 0 closed, 1 open


class Reset(_Msg):
    type: Literal["reset"]


class Stop(_Msg):
    type: Literal["stop"]


ClientMessage = Annotated[
    Hello | Ping | SelectRobot | SetArmed | JointTargets | CartesianTarget | Gripper | Reset | Stop,
    Field(discriminator="type"),
]
client_message = TypeAdapter(ClientMessage)
