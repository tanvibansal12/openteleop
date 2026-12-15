"""Every message the server sends during the test suite must match the protocol types
(openteleop/api/messages.py), which the frontend's TypeScript types are generated from."""

from __future__ import annotations

from collections.abc import Iterator
from typing import Any

import pytest
from pydantic import ValidationError

from openteleop.api import server
from openteleop.api.messages import server_message


@pytest.fixture(autouse=True)
def _validate_server_messages(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    bad: list[str] = []
    send, push = server.Client.send, server.Client.push_state

    def check(msg: dict[str, Any]) -> None:
        try:
            server_message.validate_python(msg)
        except ValidationError as e:
            bad.append(f"{msg.get('type')}: {e}")

    def checked_send(self: server.Client, msg: dict[str, Any]) -> None:
        check(msg)
        send(self, msg)

    def checked_push(self: server.Client, msg: dict[str, Any]) -> None:
        check(msg)
        push(self, msg)

    monkeypatch.setattr(server.Client, "send", checked_send)
    monkeypatch.setattr(server.Client, "push_state", checked_push)
    yield
    assert not bad, "server sent messages that do not match the protocol types:\n" + "\n".join(bad[:5])
