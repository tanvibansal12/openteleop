import numpy as np
from fastapi.testclient import TestClient

from openteleop.api.server import app


def _recv_until(ws, t: str, n: int = 200) -> dict:  # type: ignore[no-untyped-def]
    for _ in range(n):
        m = ws.receive_json()
        if m["type"] == t:
            return m
    raise AssertionError(f"no {t} message")


def test_model_endpoints() -> None:
    with TestClient(app) as c:
        robots = c.get("/api/robots").json()
        assert {r["id"] for r in robots} >= {"so101", "franka_panda"}
        d = c.get("/api/robots/so101/scenes/cubes/model").json()
        blob = c.get("/api/robots/so101/scenes/cubes/meshes.bin").content
        assert len(blob) == 4 * (d["blob"]["vert_floats"] + d["blob"]["face_ints"])
        assert c.get("/api/robots/nope/scenes/cubes/model").status_code == 404


def test_ws_control_roundtrip_and_stale_rejection() -> None:
    with TestClient(app) as c, c.websocket_connect("/ws") as ws:
        welcome = _recv_until(ws, "welcome")
        assert welcome["protocol"] == "0.1"
        ws.send_json({"type": "hello", "seq": 0, "protocol": "0.1"})
        ws.send_json({"type": "set_armed", "seq": 1, "armed": True})
        ws.send_json({"type": "joint_targets", "seq": 2, "targets": {"shoulder_pan": 0.3}})
        st = _recv_until(ws, "state")
        for _ in range(100):
            if st["last_cmd_seq"] >= 2:
                break
            st = _recv_until(ws, "state")
        assert st["armed"] and st["last_cmd_seq"] == 2
        assert np.isclose(st["q_goal"][0], 0.3)
        # Replayed (stale) command must be rejected, not executed.
        ws.send_json({"type": "joint_targets", "seq": 2, "targets": {"shoulder_pan": -0.3}})
        err = _recv_until(ws, "error")
        assert err["code"] == "stale_command"
        ws.send_json({"type": "joint_targets", "seq": 3, "targets": {"shoulder_pan": float("nan")}})
        err = _recv_until(ws, "error")
        assert err["code"] == "invalid_message"


def test_disconnect_disarms() -> None:
    with TestClient(app) as c:
        with c.websocket_connect("/ws") as ws:
            ws.send_json({"type": "set_armed", "seq": 1, "armed": True})
            assert _recv_until(ws, "state")
        with c.websocket_connect("/ws") as ws2:
            st = _recv_until(ws2, "state")
            assert st["armed"] is False


def test_new_owner_does_not_inherit_command_acks() -> None:
    with TestClient(app) as c:
        with c.websocket_connect("/ws") as ws:
            ws.send_json({"type": "set_armed", "seq": 1, "armed": True})
            ws.send_json({"type": "gripper", "seq": 50, "opening": 0.5})
            st = _recv_until(ws, "state")
            while st["last_cmd_seq"] < 50:
                st = _recv_until(ws, "state")
        with c.websocket_connect("/ws") as ws2:
            ws2.send_json({"type": "set_armed", "seq": 0, "armed": True})
            for _ in range(5):
                st = _recv_until(ws2, "state")
            assert st["last_cmd_seq"] < 0  # nothing acknowledged for the new session yet
