"""Rendered camera observations: registry cameras, exactness of rendering recorded state, PNG."""

import struct
import zlib

import mujoco
import numpy as np
import pytest

from openteleop.robots.registry import ROBOTS
from openteleop.runtime.runtime import Runtime
from openteleop.simulation.cameras import MAX_SIZE, CameraRenderer, camera_names, encode_png
from openteleop.simulation.scene import build_scene, lookat_quat


@pytest.mark.parametrize("robot_id", list(ROBOTS))
def test_registry_cameras_exist_and_render_lit_images(robot_id: str) -> None:
    r = ROBOTS[robot_id]
    m = build_scene(r, "cubes").model
    assert set(r.cameras) <= set(camera_names(m)) and r.cameras
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    with CameraRenderer(m) as cr:
        for cam in r.cameras:
            img = cr.render(d.qpos, cam, *r.camera_resolution)[0]
            assert img.shape == (r.camera_resolution[1], r.camera_resolution[0], 3) and img.dtype == np.uint8
            # Scene lights are added by the scene builder; without them renders were ~10/255.
            assert img.mean() > 40, f"{robot_id}/{cam} too dark ({img.mean():.1f})"
            assert img.std() > 10, f"{robot_id}/{cam} looks blank"


def test_render_of_recorded_state_equals_live_render() -> None:
    """The claim episodes rely on: images need not be stored because rendering a recorded qpos
    reproduces the live view at that tick exactly (once the live camera pose is refreshed:
    after mj_step, MuJoCo's camera/light poses still describe the pre-integration state)."""
    rt = Runtime("so101", "cubes")
    rt.set_armed(True)
    for k in range(60):
        rt.joint_targets(k + 1, {"shoulder_pan": 0.01 * k, "elbow_flex": 0.5 + 0.004 * k})
        rt.tick()
    m, d = rt.adapter.model, rt.adapter.data
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    mujoco.mj_camlight(m, d)
    live = mujoco.Renderer(m, 120, 160)
    try:
        live.update_scene(d, "wrist_cam")
        live_img = live.render().copy()
    finally:
        live.close()
    with CameraRenderer(m) as cr:
        offline = cr.render(d.qpos.copy(), "wrist_cam", 160, 120)[0]
        again = cr.render(d.qpos.copy(), "wrist_cam", 160, 120)[0]
    assert np.array_equal(live_img, offline)
    assert np.array_equal(offline, again)  # deterministic


def test_batch_render_and_validation() -> None:
    m = build_scene(ROBOTS["so101"], "cubes").model
    q = np.tile(m.qpos0, (3, 1))
    q[1, 0] = 0.6  # pan the arm in the second frame
    with CameraRenderer(m) as cr:
        frames = cr.render(q, "front", 64, 48)
        assert frames.shape == (3, 48, 64, 3)
        assert np.array_equal(frames[0], frames[2]) and not np.array_equal(frames[0], frames[1])
        with pytest.raises(KeyError):
            cr.render(m.qpos0, "nope", 64, 48)
        with pytest.raises(ValueError):
            cr.render(m.qpos0, "front", MAX_SIZE + 1, 48)
        with pytest.raises(ValueError):
            cr.render(np.zeros(m.nq + 1), "front", 64, 48)
        bad = m.qpos0.copy()
        bad[0] = np.nan
        with pytest.raises(ValueError):
            cr.render(bad, "front", 64, 48)
    with pytest.raises(RuntimeError):
        cr.render(m.qpos0, "front", 64, 48)  # closed


def test_png_encoder_round_trip() -> None:
    img = np.random.default_rng(0).integers(0, 256, (7, 5, 3), dtype=np.uint8)
    png = encode_png(img)
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    w, h = struct.unpack(">II", png[16:24])
    assert (w, h) == (5, 7)
    i = png.index(b"IDAT")
    (length,) = struct.unpack(">I", png[i - 4 : i])
    raw = zlib.decompress(png[i + 4 : i + 4 + length])
    rows = np.frombuffer(raw, np.uint8).reshape(7, 1 + 5 * 3)
    assert np.all(rows[:, 0] == 0)  # filter type 0
    assert np.array_equal(rows[:, 1:].reshape(7, 5, 3), img)


def test_lookat_quat_points_camera_at_target() -> None:
    pos, target = (1.0, -0.5, 0.8), (0.2, 0.1, 0.0)
    q = np.array(lookat_quat(pos, target))
    mat = np.empty(9)
    mujoco.mju_quat2Mat(mat, q)
    R = mat.reshape(3, 3)
    forward = -R[:, 2]  # MuJoCo cameras look along -z
    f = np.subtract(target, pos) / np.linalg.norm(np.subtract(target, pos))
    assert np.allclose(forward, f, atol=1e-9)
    assert R[:, 1] @ np.array([0, 0, 1.0]) > 0  # image up has a +Z component
    with pytest.raises(ValueError):
        lookat_quat((0, 0, 1), (0, 0, 0))  # forward parallel to up
