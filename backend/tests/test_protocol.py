import json

import pytest
from pydantic import ValidationError

from openteleop.api.protocol import CartesianTarget, client_message


def test_valid_cartesian() -> None:
    m = client_message.validate_json(json.dumps({"type": "cartesian_target", "seq": 1, "position": [0.2, 0, 0.1]}))
    assert isinstance(m, CartesianTarget) and m.quaternion is None


@pytest.mark.parametrize(
    "payload",
    [
        {"type": "cartesian_target", "seq": 1, "position": [0.2, 0]},  # wrong length
        {"type": "cartesian_target", "seq": 1, "position": [0.2, 0, "x"]},
        {"type": "gripper", "seq": 1, "opening": 1.5},  # out of [0, 1]
        {"type": "gripper", "seq": -1, "opening": 0.5},  # negative seq
        {"type": "teleport", "seq": 1},  # unknown type
        {"type": "reset", "seq": 1, "extra": True},  # unknown field
        {"type": "joint_targets", "seq": 1},  # missing field
    ],
)
def test_invalid_messages_rejected(payload: dict) -> None:
    with pytest.raises(ValidationError):
        client_message.validate_json(json.dumps(payload))


def test_nan_rejected() -> None:
    # JSON has no NaN literal but Python's json emits one; the server must still reject it.
    raw = '{"type": "joint_targets", "seq": 1, "targets": {"j": NaN}}'
    with pytest.raises(ValidationError):
        client_message.validate_json(raw)


@pytest.mark.parametrize(
    "payload",
    [
        {"type": "gripper", "seq": 1, "opening": 0.5, "source": "Bad Source!"},
        {"type": "playback_start", "seq": 1, "episode_id": "x", "mode": "fast"},
        {"type": "playback_control", "seq": 1, "action": "seek", "t": -1.0},
        {"type": "record_stop", "seq": 1, "outcome": "great"},
    ],
)
def test_recording_messages_validated(payload: dict) -> None:
    with pytest.raises(ValidationError):
        client_message.validate_json(json.dumps(payload))


def test_seek_nan_rejected() -> None:
    with pytest.raises(ValidationError):
        client_message.validate_json('{"type": "playback_control", "seq": 1, "action": "seek", "t": NaN}')
