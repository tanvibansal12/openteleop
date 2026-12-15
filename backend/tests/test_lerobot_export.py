import json
import os
from pathlib import Path

import numpy as np
import pytest
from test_recording import _record_pick  # pytest's rootdir import mode puts tests/ on sys.path

from openteleop.control.trajectory import Waypoint
from openteleop.recording.episode import Episode, EpisodeStore
from openteleop.recording.lerobot_export import (
    episode_frames,
    export_lerobot,
    image_features,
    select_episodes,
    task_text,
)
from openteleop.robots.registry import get_robot
from openteleop.runtime.runtime import Runtime
from openteleop.simulation.cameras import CameraRenderer
from openteleop.simulation.scene import build_scene


@pytest.fixture(scope="module")
def so101_episode() -> Episode:
    _, ep = _record_pick("so101")
    assert isinstance(ep, Episode)
    return ep


def test_frames_map_episode_channels(so101_episode: Episode) -> None:
    ep = so101_episode
    a, n = ep.arrays, ep.meta["n_samples"]
    fr = episode_frames(ep, fps=100)
    assert len(fr) == n
    st, act, env = fr.columns["observation.state"], fr.columns["action"], fr.columns["observation.environment_state"]
    assert st.dtype == act.dtype == env.dtype == np.float32
    nj = len(ep.meta["arm_joints"])
    assert st.shape == (n, nj + len(ep.meta["gripper_joints"])) and act.shape == (n, nj + len(ep.meta["arms"]))
    assert np.allclose(st[:, :nj], a["obs_q"], atol=1e-6) and np.allclose(st[:, nj:], a["obs_gripper_q"], atol=1e-6)
    assert np.allclose(act[:, :nj], a["action_q"], atol=1e-6)
    assert np.allclose(act[:, nj:], a["action_gripper"], atol=1e-6)
    n_obj = len(ep.meta["objects"])
    assert env.shape == (n, 7 * n_obj)
    assert np.allclose(env[:, : 3 * n_obj].reshape(n, n_obj, 3), a["object_pos"], atol=1e-6)
    names = fr.features["action"]["names"]
    assert names[0] == "shoulder_pan.pos" and names[-1] == "arm.gripper_opening"
    for k, f in fr.features.items():
        assert f["shape"] == (fr.columns[k].shape[1],) and len(f["names"]) == f["shape"][0]
    assert fr.task == "pick cube_1"


def test_downsampling_and_fps_validation(so101_episode: Episode) -> None:
    ep = so101_episode
    full = episode_frames(ep, fps=100)
    half = episode_frames(ep, fps=25, environment_state=False)
    assert "observation.environment_state" not in half.columns
    assert np.array_equal(half.columns["action"], full.columns["action"][::4])
    for bad in (30, 0, 200):
        with pytest.raises(ValueError, match="fps"):
            episode_frames(ep, fps=bad)


def test_non_uniform_or_non_finite_episodes_are_refused(so101_episode: Episode) -> None:
    ep = so101_episode
    arrays = dict(ep.arrays)
    arrays["t"] = arrays["t"].copy()
    arrays["t"][10:] += 0.003  # a dropped / delayed tick
    with pytest.raises(ValueError, match="uniform"):
        episode_frames(Episode(ep.meta, arrays, ep.initial_state), fps=100)
    arrays = dict(ep.arrays)
    arrays["obs_q"] = arrays["obs_q"].copy()
    arrays["obs_q"][5, 0] = np.nan
    with pytest.raises(ValueError, match="non-finite"):
        episode_frames(Episode(ep.meta, arrays, ep.initial_state), fps=100)


def test_task_text_fallbacks() -> None:
    assert task_text({"task_description": " Place the cube ", "task": "x"}) == "Place the cube"
    assert task_text({"task": "pick"}) == "pick"
    assert task_text({"task": "", "robot_id": "so101", "scene": "cubes"}) == "teleoperate so101 in scene cubes"


def test_selection_filters_robot_and_outcome(tmp_path: Path, so101_episode: Episode) -> None:
    store = EpisodeStore(tmp_path / "eps")
    store.save(so101_episode)
    eid = so101_episode.id
    assert select_episodes(store, "so101", "success", None) == [eid]
    assert select_episodes(store, "so101", "failure", None) == []
    assert select_episodes(store, "franka_panda", "any", None) == []
    with pytest.raises(ValueError, match="not matching"):
        select_episodes(store, "so101", "failure", [eid])
    with pytest.raises(KeyError):
        select_episodes(store, "so101", "any", ["20000101T000000_abcdef"])


def _record_mixed() -> Episode:
    """Operator moves, then a waypoint trajectory drives, then the operator moves again."""
    rt = Runtime("so101", "cubes")
    rt.set_armed(True)
    for _ in range(30):
        rt.tick()
    rt.start_recording(task="mixed", control_mode="direct")
    a = rt.robot.arms[0]
    p0 = rt.adapter.get_state().ee_pos[0].copy()
    rt.cartesian_target(1, (p0 + [0.0, 0.02, 0.0]).tolist(), None, "gamepad", approach_pitch=a.top_down_pitch)
    for _ in range(40):
        rt.tick()
    wp = Waypoint(p0 + [0.0, -0.04, 0.0], None, a.top_down_pitch)
    rt.run_trajectory(2, rt.plan_trajectory(None, [wp], 0.1))
    while rt.trajectory is not None and rt.trajectory.status == "running":
        rt.tick()
    for _ in range(20):  # hold after the run: still the planner's setpoint
        rt.tick()
    rt.cartesian_target(3, p0.tolist(), None, "keyboard", approach_pitch=a.top_down_pitch)
    for _ in range(40):
        rt.tick()
    ep = rt.stop_recording("success")
    assert isinstance(ep, Episode)
    return ep


@pytest.fixture(scope="module")
def mixed_episode() -> Episode:
    return _record_mixed()


def test_planner_driven_frames_are_marked(so101_episode: Episode, mixed_episode: Episode) -> None:
    ep = mixed_episode
    names = ep.meta["input_sources"]
    src = np.asarray(ep.arrays["input_source"])
    assert {"gamepad", "trajectory", "keyboard"} <= set(names)
    traj = src == names.index("trajectory")
    # contiguous: operator, then planner (run + hold), then operator again
    first, last = np.flatnonzero(traj)[[0, -1]]
    assert traj[first : last + 1].all() and not traj[:first].any() and not traj[last + 1 :].any()
    assert first > 0 and last < len(src) - 1
    assert np.array_equal(ep.autonomous_mask(), traj)
    assert ep.summary()["autonomous"] is True and so101_episode.summary()["autonomous"] is False
    fr = episode_frames(ep, fps=50)
    col = fr.columns["openteleop.autonomous"]
    assert col.dtype == np.int64 and col.shape == (len(fr), 1)
    assert np.array_equal(col[:, 0], traj[::2].astype(np.int64))
    assert fr.features["openteleop.autonomous"]["shape"] == (1,)
    assert not episode_frames(so101_episode, fps=50).columns["openteleop.autonomous"].any()


def test_autonomous_episodes_are_excluded_unless_asked(
    tmp_path: Path, so101_episode: Episode, mixed_episode: Episode
) -> None:
    store = EpisodeStore(tmp_path)
    store.save(so101_episode)
    store.save(mixed_episode)
    human, mixed = so101_episode.id, mixed_episode.id
    assert {r["id"]: r["autonomous"] for r in store.list()} == {human: False, mixed: True}
    assert select_episodes(store, "so101", "any", None) == [human]  # default: human demonstrations
    assert select_episodes(store, "so101", "any", None, "only") == [mixed]
    assert select_episodes(store, "so101", "any", None, "include") == sorted([human, mixed])
    with pytest.raises(ValueError, match="autonomous=exclude"):
        select_episodes(store, "so101", "any", [mixed])  # named explicitly, still not silently mixed in


def test_camera_image_does_not_depend_on_previously_rendered_camera(so101_episode: Episode) -> None:
    """Regression: on Linux EGL a shared GL context made wrist_cam at this exact frame differ by
    2 px after rendering `front` (measured on the CI runner). An image must be a function of the
    configuration only, or exported frames are not reproducible renders of the recorded state."""
    robot = get_robot("so101")
    w, h = robot.camera_resolution
    qs = so101_episode.arrays["qpos"][::2]
    q = qs[len(qs) // 2]
    model = build_scene(robot, so101_episode.meta["scene"]).model
    with CameraRenderer(model) as fresh:
        alone = {cam: fresh.render(q, cam, w, h)[0] for cam in reversed(robot.cameras)}
    with CameraRenderer(model) as r:
        for _ in range(2):  # interleave cameras on one renderer, as the export and UI do
            for cam in robot.cameras:
                assert np.array_equal(r.render(q, cam, w, h)[0], alone[cam]), cam


def test_written_dataset_loads_in_lerobot(tmp_path: Path, so101_episode: Episode) -> None:
    """Round trip through LeRobot itself (skipped unless the optional `lerobot` extra is installed;
    CI's lerobot job sets OPENTELEOP_REQUIRE_LEROBOT=1 so a missing install fails instead)."""
    if not os.environ.get("OPENTELEOP_REQUIRE_LEROBOT"):
        pytest.importorskip("lerobot")
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    store = EpisodeStore(tmp_path / "eps")
    store.save(so101_episode)
    out = tmp_path / "ds"
    s = export_lerobot(store, out, "so101", fps=50)
    fr = episode_frames(so101_episode, fps=50)
    assert s["total_frames"] == len(fr)
    ds = LeRobotDataset("local/openteleop_so101", root=out)
    assert ds.num_episodes == 1 and ds.num_frames == len(fr) and ds.fps == 50
    k = len(fr) // 2
    item = ds[k]
    assert np.allclose(item["action"].numpy(), fr.columns["action"][k])
    assert np.allclose(item["observation.state"].numpy(), fr.columns["observation.state"][k])
    assert abs(float(item["timestamp"]) - k / 50) < 1e-6
    assert item["task"] == "pick cube_1"
    # Images: default = the robot's cameras; each must equal an independent render of that
    # frame's recorded qpos (PNG frames are lossless, LeRobot returns CHW float in [0, 1]).
    robot = get_robot("so101")
    assert s["cameras"] == list(robot.cameras)
    w, h = robot.camera_resolution
    qpos = so101_episode.arrays["qpos"][::2][k]  # fps 50 = every 2nd control tick
    with CameraRenderer(build_scene(robot, so101_episode.meta["scene"]).model) as r:
        for cam in robot.cameras:
            img = item[f"observation.images.{cam}"]
            assert tuple(img.shape) == (3, h, w)
            expected = r.render(qpos, cam, w, h)[0]
            got = np.round(img.numpy().transpose(1, 2, 0) * 255).astype(np.uint8)
            assert np.array_equal(got, expected), cam
    assert int(item["openteleop.autonomous"].reshape(-1)[0]) == 0
    meta = json.loads((out / "meta" / "openteleop.json").read_text())
    assert meta["episodes"][0]["openteleop_id"] == so101_episode.id and meta["simulated"] is True
    assert meta["autonomous_filter"] == "exclude" and meta["episodes"][0]["autonomous_frames"] == 0
    assert "trajectory" not in meta["episodes"][0]["input_sources"]
    with pytest.raises(FileExistsError):
        export_lerobot(store, out, "so101")


def test_image_feature_spec() -> None:
    f = image_features(["front", "wrist_cam"], (320, 240), video=False)
    assert f["observation.images.front"] == {
        "dtype": "image",
        "shape": (240, 320, 3),
        "names": ["height", "width", "channels"],
    }
    assert image_features(["front"], (64, 48), video=True)["observation.images.front"]["dtype"] == "video"
    assert image_features([], (64, 48), video=False) == {}
