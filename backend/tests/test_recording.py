from pathlib import Path

import mujoco
import numpy as np
import pytest
from test_pick import _hold, _move  # pytest's rootdir import mode puts tests/ on sys.path

from openteleop.recording.episode import EpisodeStore
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected


def _record_pick(robot_id: str) -> tuple[Runtime, object]:
    """Record a real pick-and-lift episode through the teleop API."""
    rt = Runtime(robot_id, "cubes")
    rt.set_armed(True)
    _hold(rt, 0.3)
    rt.start_recording(task="pick cube_1", control_mode="direct")
    m, d = rt.adapter.model, rt.adapter.data
    c0 = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cube_1")].copy()
    ee = rt.adapter.get_state()
    quat = ee.ee_quat[0].tolist() if rt.robot.arms[0].ik_mode == "pose" else None
    seq = [0]
    rt.gripper(1, 1.0, "keyboard")
    _move(rt, seq, ee.ee_pos[0], c0 + [0, 0, 0.08], quat, 1.5)
    _move(rt, seq, c0 + [0, 0, 0.08], c0, quat, 1.0)
    seq[0] += 1
    rt.gripper(seq[0], 0.0, "keyboard")
    _hold(rt, 0.8)
    _move(rt, seq, c0, c0 + [0, 0, 0.1], quat, 1.5)
    rt.stop()  # operator intervention, recorded as an event
    _hold(rt, 0.2)
    return rt, rt.stop_recording("success")


@pytest.fixture(scope="module", params=["so101", "franka_panda"])
def recorded(request: pytest.FixtureRequest) -> tuple[Runtime, object]:
    return _record_pick(request.param)


def test_episode_is_consistent(recorded) -> None:  # type: ignore[no-untyped-def]
    rt, ep = recorded
    a, meta = ep.arrays, ep.meta
    n = meta["n_samples"]
    assert n > 400 and meta["outcome"] == "success" and meta["robot_id"] == rt.robot.id
    for k, v in a.items():
        assert v.shape[0] == n, k
    assert a["qpos"].shape[1] == rt.adapter.model.nq and a["ctrl"].shape[1] == rt.adapter.model.nu
    assert a["obs_q"].shape[1] == len(rt.robot.arm_joints)
    assert a["object_pos"].shape[1:] == (3, 3)
    assert np.allclose(np.diff(a["t"]), rt.control_dt)  # one sample per control tick
    assert set(meta["input_sources"]) >= {"cartesian", "keyboard"}
    kinds = [e["kind"] for e in ep.events]
    assert kinds[0] == "record_start" and "stop" in kinds and kinds[-1] == "record_stop"
    # The cube was actually lifted, and it bore contact force while grasped.
    assert a["object_pos"][-1, 1, 2] - a["object_pos"][0, 1, 2] > 0.07
    assert a["object_contact_force"][:, 1].max() > 0.0
    assert np.all(np.isfinite(a["ee_pos"]))


def test_command_replay_reproduces_trajectory(recorded) -> None:  # type: ignore[no-untyped-def]
    rt, ep = recorded
    rt.start_playback(ep, "command")
    while not rt.playback.done:
        rt.tick()
    st = rt.playback.status()
    # Same model, same MuJoCo build, same machine -> deterministic re-execution.
    assert st["max_q_divergence"] == 0.0 and st["max_object_divergence"] == 0.0
    assert np.array_equal(rt.adapter.data.qpos, ep.arrays["qpos"][-1])
    rt.stop_playback()


def test_state_replay_and_restore(recorded) -> None:  # type: ignore[no-untyped-def]
    rt, ep = recorded
    d = rt.adapter.data
    before = d.qpos.copy(), d.qvel.copy(), d.time
    rt.start_playback(ep, "state")
    with pytest.raises(CommandRejected) as e:
        rt.joint_targets(10_000, {rt.robot.arm_joints[0]: 0.0})
    assert e.value.code == "playback_active"
    with pytest.raises(CommandRejected):
        rt.set_armed(True)
    rt.playback.seek(ep.arrays["t"][-1] / 2)
    i = rt.playback.i
    assert np.array_equal(d.qpos, ep.arrays["qpos"][i])
    while not rt.playback.done:
        rt.tick()
    assert np.array_equal(d.qpos, ep.arrays["qpos"][-1])
    rt.stop_playback()
    assert np.array_equal(d.qpos, before[0]) and np.array_equal(d.qvel, before[1]) and d.time == before[2]
    assert not rt.armed


def test_command_replay_cannot_seek(recorded) -> None:  # type: ignore[no-untyped-def]
    rt, ep = recorded
    rt.start_playback(ep, "command")
    with pytest.raises(ValueError):
        rt.playback.seek(1.0)
    rt.stop_playback()


def test_reset_and_switch_end_recording() -> None:
    rt = Runtime("so101")
    rt.start_recording()
    for _ in range(5):
        rt.tick()
    rt.reset()
    assert rt.recorder is None and rt.finished[-1].meta["end_reason"] == "reset"
    assert rt.finished[-1].meta["n_samples"] == 5
    rt.start_recording()
    rt.load("franka_panda", "cubes")
    assert rt.finished[-1].meta["end_reason"] == "robot_switch"
    with pytest.raises(CommandRejected):
        rt.stop_recording()


def test_store_roundtrip(tmp_path: Path, recorded) -> None:  # type: ignore[no-untyped-def]
    _, ep = recorded
    store = EpisodeStore(tmp_path)
    store.save(ep)
    back = store.load(ep.id)
    assert back.meta["n_samples"] == ep.meta["n_samples"]
    for k in ep.arrays:
        assert np.array_equal(back.arrays[k], ep.arrays[k]), k
    assert np.array_equal(back.initial_state, ep.initial_state)
    assert [s["id"] for s in store.list()] == [ep.id]
    assert store.update(ep.id, "failure", "dropped it").summary()["outcome"] == "failure"
    store.delete(ep.id)
    assert store.list() == []
    for bad in ("../etc", "x", ep.id + "/.."):
        with pytest.raises(KeyError):
            store.load(bad)
