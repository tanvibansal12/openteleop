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
        assert welcome["protocol"] == "0.8"
        ws.send_json({"type": "hello", "seq": 0, "protocol": "0.8"})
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


def test_record_playback_export_over_api(tmp_path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    import io
    import json

    from openteleop.api import server

    monkeypatch.setattr(server, "DATA_DIR", tmp_path)
    with TestClient(app) as c, c.websocket_connect("/ws") as ws:
        ws.send_json({"type": "set_armed", "seq": 1, "armed": True})
        ws.send_json({"type": "record_start", "seq": 2, "task": "test", "control_mode": "joint"})
        assert _recv_until(ws, "recording_started")["episode_id"]
        ws.send_json({"type": "joint_targets", "seq": 3, "targets": {"shoulder_pan": 0.2}, "source": "joint_slider"})
        for _ in range(10):
            _recv_until(ws, "state")
        ws.send_json({"type": "record_stop", "seq": 4, "outcome": "success"})
        saved = _recv_until(ws, "episode_saved")["episode"]
        eid = saved["id"]
        assert saved["outcome"] == "success" and saved["n_samples"] > 10

        assert [e["id"] for e in c.get("/api/episodes").json()] == [eid]
        traj = c.get(f"/api/episodes/{eid}/trajectory").json()
        assert len(traj["t"]) == len(traj["ee_pos"]) and traj["joints"][0] == "shoulder_pan"

        def _strict(x: str) -> None:
            raise ValueError(f"non-standard JSON constant {x}")

        # Strict parse: browsers reject NaN/Infinity, so the export must never contain them.
        full = json.loads(c.get(f"/api/episodes/{eid}/export.json").content, parse_constant=_strict)
        assert full["arrays"]["ik_position_error"][0] == [None]  # per arm; no IK solve yet -> null, not NaN
        assert full["meta"]["input_sources"] == ["none", "joint_slider"]
        z = np.load(io.BytesIO(c.get(f"/api/episodes/{eid}/export.npz").content))
        assert z["qpos"].shape[0] == saved["n_samples"] and "metadata_json" in z.files

        ws.send_json({"type": "playback_start", "seq": 5, "episode_id": eid, "mode": "command"})
        st = _recv_until(ws, "state")
        while st["playback"] is None or not st["playback"]["done"]:
            st = _recv_until(ws, "state")
        assert st["playback"]["max_q_divergence"] == 0.0
        ws.send_json({"type": "joint_targets", "seq": 6, "targets": {"shoulder_pan": 0.0}})
        assert _recv_until(ws, "error")["code"] == "playback_active"
        ws.send_json({"type": "playback_control", "seq": 7, "action": "stop"})
        st = _recv_until(ws, "state")
        while st["playback"] is not None:
            st = _recv_until(ws, "state")

        assert c.patch(f"/api/episodes/{eid}", json={"outcome": "failure"}).json()["outcome"] == "failure"
        assert c.delete(f"/api/episodes/{eid}").status_code == 200
        assert c.get(f"/api/episodes/{eid}").status_code == 404
        assert c.get("/api/episodes/..%2F..%2Fetc").status_code == 404


def test_task_flow_over_api(tmp_path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    from openteleop.api import server

    monkeypatch.setattr(server, "DATA_DIR", tmp_path)
    with TestClient(app) as c, c.websocket_connect("/ws") as ws:
        tasks = c.get("/api/tasks").json()
        assert tasks[0]["id"] == "pick_place_red" and set(tasks[0]["robots"]) == {"so101", "franka_panda", "yam"}
        ws.send_json({"type": "task_start", "seq": 1, "task_id": "pick_place_red"})
        loaded = _recv_until(ws, "robot_loaded")
        assert loaded["capabilities"]["scene"] == "pick_place"
        st = _recv_until(ws, "state")
        while st["task"] is None:
            st = _recv_until(ws, "state")
        assert st["task"]["status"] == "running" and st["recording"]["episode_id"] == st["task"]["episode_id"]
        model = c.get("/api/robots/so101/scenes/pick_place/model").json()
        assert any(g["name"] == "place_zone" and not g["collides"] for g in model["geoms"])
        ws.send_json({"type": "task_abort", "seq": 2})
        saved = _recv_until(ws, "episode_saved")["episode"]
        assert saved["outcome"] == "failure" and saved["task"].startswith("Place the red cube")
        ws.send_json({"type": "task_start", "seq": 3, "task_id": "nope"})
        assert _recv_until(ws, "error")["code"] == "unknown_task"


def test_camera_endpoints(tmp_path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    import struct

    from openteleop.api import server

    monkeypatch.setattr(server, "DATA_DIR", tmp_path)
    with TestClient(app) as c, c.websocket_connect("/ws") as ws:
        caps = _recv_until(ws, "welcome")["capabilities"]
        assert caps["cameras"] == ["front", "wrist_cam"] and caps["camera_resolution"] == [320, 240]
        r = c.get("/api/cameras/front.png")
        assert r.status_code == 200 and r.headers["content-type"] == "image/png"
        assert struct.unpack(">II", r.content[16:24]) == (320, 240)
        assert struct.unpack(">II", c.get("/api/cameras/wrist_cam.png?w=64&h=48").content[16:24]) == (64, 48)
        assert c.get("/api/cameras/nope.png").status_code == 404
        assert c.get("/api/cameras/front.png?w=5000").status_code == 422
        # Episode frames render from recorded qpos.
        ws.send_json({"type": "record_start", "seq": 1, "task": "cam"})
        _recv_until(ws, "recording_started")
        for _ in range(5):
            _recv_until(ws, "state")
        ws.send_json({"type": "record_stop", "seq": 2, "outcome": "unlabeled"})
        eid = _recv_until(ws, "episode_saved")["episode"]["id"]
        meta = c.get(f"/api/episodes/{eid}").json()
        assert meta["cameras"] == ["front", "wrist_cam"] and "rendered on demand" in meta["images"]
        f = c.get(f"/api/episodes/{eid}/frames/front.png?i=0&w=80&h=60")
        assert f.status_code == 200 and struct.unpack(">II", f.content[16:24]) == (80, 60)
        assert c.get(f"/api/episodes/{eid}/frames/front.png?i=999999").status_code == 404
        assert c.get(f"/api/episodes/{eid}/frames/nope.png").status_code == 404


def test_seeded_task_start_over_api(tmp_path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    from openteleop.api import server

    monkeypatch.setattr(server, "DATA_DIR", tmp_path)
    with TestClient(app) as c, c.websocket_connect("/ws") as ws:
        assert {t["id"] for t in c.get("/api/tasks").json()} >= {"place_in_box", "stack_blue_on_red"}
        ws.send_json({"type": "task_start", "seq": 1, "task_id": "place_in_box", "seed": 4242})
        st = _recv_until(ws, "state")
        while st["task"] is None or st["task"]["seed"] != 4242:
            st = _recv_until(ws, "state")
        assert st["task"]["task_id"] == "place_in_box" and "in_container" in st["task"]["checks"]
        ws.send_json({"type": "task_start", "seq": 2, "task_id": "place_in_box", "seed": -1})
        assert _recv_until(ws, "error")["code"] == "invalid_message"
        ws.send_json({"type": "task_abort", "seq": 3})
        saved = _recv_until(ws, "episode_saved")["episode"]
        assert c.get(f"/api/episodes/{saved['id']}").json()["scene_seed"] == 4242


def test_hardware_backend_is_gated(monkeypatch) -> None:  # type: ignore[no-untyped-def]
    from openteleop.adapters.so101_lerobot import ENABLE_ENV

    monkeypatch.delenv(ENABLE_ENV, raising=False)
    monkeypatch.delenv("OPENTELEOP_FAKE_HARDWARE", raising=False)
    with TestClient(app) as c, c.websocket_connect("/ws") as ws:
        hw = c.get("/api/backends").json()["hardware"]
        assert hw["available"] is False and ENABLE_ENV in hw["reason"] and hw["untested"] is True
        ws.send_json({"type": "select_robot", "seq": 1, "robot_id": "so101", "scene": "cubes", "backend": "hardware"})
        assert _recv_until(ws, "error")["code"] == "hardware_disabled"
        monkeypatch.setenv(ENABLE_ENV, "so101")
        monkeypatch.setenv("OPENTELEOP_FAKE_HARDWARE", "1")
        assert c.get("/api/backends").json()["hardware"]["available"] is True
        ws.send_json(
            {"type": "select_robot", "seq": 2, "robot_id": "franka_panda", "scene": "cubes", "backend": "hardware"}
        )
        assert _recv_until(ws, "error")["code"] == "hardware_unsupported"
        ws.send_json({"type": "select_robot", "seq": 3, "robot_id": "so101", "scene": "cubes", "backend": "hardware"})
        caps = _recv_until(ws, "robot_loaded")["capabilities"]
        assert caps["simulated"] is False and caps["backend"] == "hardware:so101_lerobot"
        assert c.get("/api/cameras/front.png").status_code == 409
        ws.send_json({"type": "reset", "seq": 4})
        assert _recv_until(ws, "error")["code"] == "not_on_hardware"
        ws.send_json({"type": "select_robot", "seq": 5, "robot_id": "so101", "scene": "cubes"})
        assert _recv_until(ws, "robot_loaded")["capabilities"]["simulated"] is True


def test_second_window_is_rejected_until_it_takes_control() -> None:
    """Two windows: the second is told it is not the owner; take_control hands over, stops the
    robot (the new owner does not inherit the old owner's motion) and locks the first out."""
    with TestClient(app) as c, c.websocket_connect("/ws") as a, c.websocket_connect("/ws") as b:
        b_id = _recv_until(b, "welcome")["client_id"]
        a.send_json({"type": "set_armed", "seq": 1, "armed": True})
        st = _recv_until(a, "state")
        while not st["armed"]:
            st = _recv_until(a, "state")
        b.send_json({"type": "set_armed", "seq": 1, "armed": True})
        err = _recv_until(b, "error")
        assert err["code"] == "not_owner" and "take control" in err["message"]

        b.send_json({"type": "take_control", "seq": 2})
        assert _recv_until(a, "control_changed")["owner"] == b_id
        st = _recv_until(b, "state")
        while st["owner"] != b_id:
            st = _recv_until(b, "state")
        assert st["armed"] is False  # handover disarms

        b.send_json({"type": "set_armed", "seq": 3, "armed": True})
        st = _recv_until(b, "state")
        while not st["armed"]:
            st = _recv_until(b, "state")
        a.send_json({"type": "set_armed", "seq": 2, "armed": True})  # the old owner is now locked out
        assert _recv_until(a, "error")["code"] == "not_owner"
        a.send_json({"type": "stop", "seq": 3})  # ... but STOP works from any window
        assert _recv_until(b, "error")["code"] == "stopped_by_observer"
        st = _recv_until(b, "state")
        while st["armed"]:
            st = _recv_until(b, "state")
        assert st["owner"] == b_id  # and does not take control


def test_replies_and_ik_state_match_protocol_types() -> None:
    """Drives the messages the rest of the suite does not (pong, reset_done, warning, a state
    carrying an IK report); conftest validates each one against openteleop/api/messages.py."""
    with TestClient(app) as c, c.websocket_connect("/ws") as ws:
        ws.send_json({"type": "ping", "seq": 0, "client_time": 12.5})
        assert _recv_until(ws, "pong")["client_time"] == 12.5
        ws.send_json({"type": "set_armed", "seq": 1, "armed": True})
        ws.send_json({"type": "joint_targets", "seq": 2, "targets": {"shoulder_pan": 99.0}})
        assert _recv_until(ws, "warning")["code"] == "joint_limit_clamped"
        ws.send_json({"type": "cartesian_target", "seq": 3, "position": [0.2, 0.0, 0.15]})
        for _ in range(200):
            st = _recv_until(ws, "state")
            if "arm" in st["ik"]:
                break
        assert st["ik"]["arm"]["seq"] == 3
        ws.send_json({"type": "reset", "seq": 4})
        assert _recv_until(ws, "reset_done")["seq"] == 4
