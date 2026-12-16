"""FastAPI server: REST for static robot/model data, WebSocket for control + telemetry.

Rates (independent, see ARCHITECTURE.md §Timing):
    physics   : model timestep (SO-101 5 ms, Panda 2 ms)
    control   : 100 Hz (Runtime.control_dt)
    telemetry : 30 Hz
    rendering : browser rAF, interpolation-free (shows latest received state)
"""

from __future__ import annotations

import asyncio
import contextlib
import itertools
import json
import logging
import os
import time
from collections import deque
from functools import lru_cache
from pathlib import Path
from typing import Any

import numpy as np
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import Response
from pydantic import BaseModel, ValidationError

from openteleop.api.protocol import (
    PROTOCOL_VERSION,
    CartesianTarget,
    Gripper,
    Hello,
    JointTargets,
    Ping,
    PlaybackControl,
    PlaybackStart,
    RecordStart,
    RecordStop,
    Reset,
    SelectRobot,
    SetArmed,
    Stop,
    TakeControl,
    TaskAbort,
    TaskStart,
    TrajectoryCancel,
    TrajectoryRunMsg,
    client_message,
)
from openteleop.control.trajectory import Plan, Waypoint
from openteleop.recording.episode import Episode, EpisodeStore, Outcome
from openteleop.robots.registry import REPO_ROOT, ROBOTS, get_robot
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected, RateLimiter, SequenceGuard
from openteleop.simulation.cameras import MAX_SIZE, CameraRenderer, encode_png
from openteleop.simulation.geometry import mesh_blob, model_descriptor
from openteleop.simulation.scene import SCENES, build_scene
from openteleop.tasks.tasks import TASKS

log = logging.getLogger("openteleop")

TELEMETRY_HZ = 30.0
WATCHDOG_S = 1.0  # owner silence (no msg incl. ping) that disarms the robot
CMD_RATE_HZ = 200.0
CMD_BURST = 50
DATA_DIR = Path(os.environ.get("OPENTELEOP_DATA_DIR", REPO_ROOT / "data" / "episodes"))


class Client:
    _ids = itertools.count(1)

    def __init__(self, ws: WebSocket):
        self.id = next(self._ids)
        self.ws = ws
        self.guard = SequenceGuard()
        self.limiter = RateLimiter(CMD_RATE_HZ, CMD_BURST)
        self.last_rx = time.monotonic()
        # Latest-wins slot for state (backpressure); replies/errors are never dropped.
        self.state_slot: dict[str, Any] | None = None
        self.replies: deque[dict[str, Any]] = deque()
        self.wake = asyncio.Event()
        self.dropped_states = 0

    def push_state(self, msg: dict[str, Any]) -> None:
        if self.state_slot is not None:
            self.dropped_states += 1  # slow client: overwrite, it only ever gets the newest state
        self.state_slot = msg
        self.wake.set()

    def send(self, msg: dict[str, Any]) -> None:
        self.replies.append(msg)
        self.wake.set()


class Hub:
    def __init__(self) -> None:
        self.rt = Runtime("so101", "cubes")
        self.clients: dict[int, Client] = {}
        self.owner: int | None = None
        self.lock = asyncio.Lock()
        self.rtf = 0.0  # measured real-time factor over the last second
        self.control_overruns = 0
        self.tasks: list[asyncio.Task[None]] = []
        self.store = EpisodeStore(DATA_DIR)
        self._saves: set[asyncio.Task[None]] = set()
        # Camera rendering runs on renderer-owned worker threads, never in the control loop.
        self._live_renderer: CameraRenderer | None = None
        self._episode_renderers: dict[tuple[str, str], CameraRenderer] = {}

    async def live_renderer(self) -> CameraRenderer:
        """Renderer for the currently loaded model (recreated after a robot/scene switch)."""
        model = self.rt.adapter.model
        r = self._live_renderer
        if r is None or r.model is not model:
            if r is not None:
                await asyncio.to_thread(r.close)
            r = self._live_renderer = CameraRenderer(model)
        return r

    async def episode_renderer(self, robot_id: str, scene: str) -> CameraRenderer:
        key = (robot_id, scene)
        r = self._episode_renderers.get(key)
        if r is None:
            while len(self._episode_renderers) >= 2:  # bound GL contexts
                old_key = next(iter(self._episode_renderers))
                await asyncio.to_thread(self._episode_renderers.pop(old_key).close)
            r = self._episode_renderers[key] = CameraRenderer(_model(robot_id, scene))
        return r

    def close_renderers(self) -> None:
        for r in [self._live_renderer, *self._episode_renderers.values()]:
            if r is not None:
                r.close()

    def save_episode(self, ep: Episode) -> None:
        """Persist off the control loop (npz compression would cause overruns)."""

        async def _save() -> None:
            try:
                await asyncio.to_thread(self.store.save, ep)
                self.broadcast({"type": "episode_saved", "episode": ep.summary()})
            except Exception as e:  # report any storage failure to operators
                log.exception("episode save failed")
                self.broadcast({"type": "error", "code": "save_failed", "message": f"{ep.id}: {e}"})

        t = asyncio.create_task(_save())
        self._saves.add(t)
        t.add_done_callback(self._saves.discard)

    def _drain_finished(self) -> None:
        while self.rt.finished:
            self.save_episode(self.rt.finished.pop(0))

    # ---- loops --------------------------------------------------------------
    async def control_loop(self) -> None:
        dt = self.rt.control_dt
        next_t = time.perf_counter()
        win_wall, win_sim = time.perf_counter(), self.rt.adapter.data.time
        while True:
            async with self.lock:
                self._watchdog()
                self.rt.tick()
                self._drain_finished()
                sim_t = self.rt.adapter.data.time
            next_t += dt
            now = time.perf_counter()
            if now - win_wall >= 1.0:
                self.rtf = (sim_t - win_sim) / (now - win_wall) if sim_t >= win_sim else 0.0
                win_wall, win_sim = now, sim_t
            delay = next_t - now
            if delay < -0.1:  # fell >100 ms behind: drop the backlog rather than fast-forwarding
                self.control_overruns += 1
                next_t = now
                delay = 0.0
            await asyncio.sleep(max(0.0, delay))

    async def telemetry_loop(self) -> None:
        seq = 0
        while True:
            async with self.lock:
                snap = self.rt.snapshot()
            snap["seq"] = seq
            snap["server_time"] = time.time() * 1000.0
            snap["rtf"] = self.rtf
            snap["owner"] = self.owner
            snap["control_overruns"] = self.control_overruns
            seq += 1
            for c in list(self.clients.values()):
                c.push_state(snap)
            await asyncio.sleep(1.0 / TELEMETRY_HZ)

    def _watchdog(self) -> None:
        if self.rt.armed and self.owner is not None:
            c = self.clients.get(self.owner)
            if c is None or time.monotonic() - c.last_rx > WATCHDOG_S:
                if self.rt.recorder is not None:
                    self.rt.recorder.event("watchdog", sim_time=self.rt.adapter.data.time)
                self.rt.stop()
                self.broadcast({"type": "error", "code": "watchdog", "message": "controller silent; robot disarmed"})

    def broadcast(self, msg: dict[str, Any]) -> None:
        for c in self.clients.values():
            c.send(msg)

    # ---- message handling ---------------------------------------------------
    async def handle(self, c: Client, raw: str) -> None:
        c.last_rx = time.monotonic()
        try:
            msg = client_message.validate_json(raw)
        except ValidationError as e:
            c.send({"type": "error", "code": "invalid_message", "message": e.errors(include_url=False)[0]["msg"]})
            return
        if isinstance(msg, Ping):
            c.send({"type": "pong", "seq": msg.seq, "client_time": msg.client_time, "server_time": time.time() * 1000})
            return
        if isinstance(msg, Hello):
            if msg.protocol != PROTOCOL_VERSION:
                c.send({"type": "error", "code": "protocol_mismatch", "message": f"server speaks {PROTOCOL_VERSION}"})
            return
        try:
            c.guard.accept(msg.seq)
            if not isinstance(msg, SelectRobot) and not c.limiter.allow(time.monotonic()):
                raise CommandRejected("rate_limited", "command rate limit exceeded")
            if isinstance(msg, TakeControl):
                if self.owner != c.id:
                    async with self.lock:
                        if self.rt.armed or self.rt.playback is not None:
                            self.rt.stop()
                    self.owner = c.id
                    self.rt.last_cmd_seq = -1
                    self.broadcast({"type": "control_changed", "owner": c.id})
                return
            if isinstance(msg, Stop) and self.owner not in (None, c.id):
                # STOP is honoured from any connected window and does not transfer control.
                async with self.lock:
                    self.rt.stop()
                self.broadcast(
                    {"type": "error", "code": "stopped_by_observer", "message": f"client {c.id} pressed STOP"}
                )
                return
            if self.owner is None:
                self.owner = c.id
                # seq is per-connection: acknowledgements must not carry over from a previous owner.
                self.rt.last_cmd_seq = -1
            if self.owner != c.id:
                raise CommandRejected(
                    "not_owner", f"another window (client {self.owner}) has control; take control to drive"
                )
            plan: Plan | None = None
            if isinstance(msg, TrajectoryRunMsg):
                paths = [
                    (
                        path.arm,
                        [
                            Waypoint(
                                np.asarray(w.position, float),
                                None if w.quaternion is None else np.asarray(w.quaternion, float),
                                w.approach_pitch,
                                w.gripper,
                                w.dwell_s,
                            )
                            for w in path.waypoints
                        ],
                    )
                    for path in msg.paths
                ]
                async with self.lock:
                    planner = self.rt.trajectory_planner(paths, msg.speed)
                # Validation (IK + collision along the whole path) off the control loop.
                plan = await asyncio.to_thread(planner)
            episode: Episode | None = None
            if isinstance(msg, PlaybackStart):
                try:
                    episode = await asyncio.to_thread(self.store.load, msg.episode_id)
                except KeyError as e:
                    raise CommandRejected("unknown_episode", str(e)) from e
            async with self.lock:
                robot_before = (self.rt.robot.id, self.rt.scene)
                if isinstance(msg, SelectRobot):
                    if msg.scene not in SCENES:
                        raise CommandRejected("unknown_scene", msg.scene)
                    try:
                        get_robot(msg.robot_id)
                    except KeyError as e:
                        raise CommandRejected("unknown_robot", str(e)) from e
                    hardware = make_hardware(msg.robot_id) if msg.backend == "hardware" else None
                    try:
                        self.rt.load(msg.robot_id, msg.scene, hardware=hardware)
                    except CommandRejected:
                        raise
                    except Exception as e:  # connection / calibration failures are reported, sim reloaded
                        log.exception("hardware connect failed")
                        self.rt.load(msg.robot_id, msg.scene)
                        raise CommandRejected("hardware_error", f"{type(e).__name__}: {e}") from e
                    for cl in self.clients.values():
                        cl.state_slot = None  # drop pre-switch states
                    self.broadcast({"type": "robot_loaded", "capabilities": self.rt.capabilities_dict()})
                elif isinstance(msg, SetArmed):
                    self.rt.set_armed(msg.armed)
                elif isinstance(msg, Stop):
                    self.rt.stop()
                elif isinstance(msg, Reset):
                    self.rt.reset()
                    self.broadcast({"type": "reset_done", "seq": msg.seq})
                elif isinstance(msg, JointTargets):
                    if self.rt.joint_targets(msg.seq, msg.targets, msg.source):
                        c.send({"type": "warning", "code": "joint_limit_clamped", "seq": msg.seq})
                elif isinstance(msg, CartesianTarget):
                    self.rt.cartesian_target(
                        msg.seq, msg.position, msg.quaternion, msg.source, msg.arm, msg.approach_pitch
                    )
                elif isinstance(msg, Gripper):
                    self.rt.gripper(msg.seq, msg.opening, msg.source, msg.arm)
                elif isinstance(msg, RecordStart):
                    eid = self.rt.start_recording(msg.task, msg.notes, msg.control_mode)
                    self.broadcast({"type": "recording_started", "episode_id": eid})
                elif isinstance(msg, RecordStop):
                    self.save_episode(self.rt.stop_recording(msg.outcome))
                elif isinstance(msg, PlaybackStart):
                    assert episode is not None
                    self.rt.start_playback(episode, msg.mode)
                elif isinstance(msg, TaskStart):
                    eid = self.rt.start_task(msg.task_id, msg.seed)
                    self.broadcast({"type": "recording_started", "episode_id": eid})
                elif isinstance(msg, TaskAbort):
                    self.rt.abort_task()
                elif isinstance(msg, TrajectoryRunMsg):
                    assert plan is not None
                    self.rt.run_trajectory(msg.seq, plan)
                    c.send({"type": "trajectory_accepted", "seq": msg.seq, "duration": plan.duration})
                elif isinstance(msg, TrajectoryCancel):
                    self.rt.cancel_trajectory()
                elif isinstance(msg, PlaybackControl):
                    pb = self.rt.playback
                    if pb is None:
                        raise CommandRejected("not_playing", "no playback in progress")
                    if msg.action == "stop":
                        self.rt.stop_playback()
                    elif msg.action in ("pause", "resume"):
                        pb.paused = msg.action == "pause"
                    elif msg.t is None:
                        raise CommandRejected("invalid_message", "seek requires t")
                    else:
                        try:
                            pb.seek(msg.t)
                        except ValueError as e:
                            raise CommandRejected("seek_unsupported", str(e)) from e
                if (self.rt.robot.id, self.rt.scene) != robot_before and not isinstance(msg, SelectRobot):
                    self.broadcast({"type": "robot_loaded", "capabilities": self.rt.capabilities_dict()})
                self._drain_finished()
        except CommandRejected as e:
            c.send({"type": "error", "code": e.code, "message": str(e), "seq": msg.seq})


hub: Hub | None = None


@contextlib.asynccontextmanager
async def lifespan(app: FastAPI):  # type: ignore[no-untyped-def]
    global hub
    hub = Hub()
    hub.tasks = [asyncio.create_task(hub.control_loop()), asyncio.create_task(hub.telemetry_loop())]
    yield
    for t in hub.tasks:
        t.cancel()
    await asyncio.to_thread(hub.close_renderers)
    hub.rt.close_hardware()


app = FastAPI(title="OpenTeleop", version=PROTOCOL_VERSION, lifespan=lifespan)


@app.get("/api/robots")
def list_robots() -> list[dict[str, Any]]:
    return [
        {
            "id": r.id,
            "display_name": r.display_name,
            "description": r.description,
            "topology": r.topology,
            "control_modes": list(r.control_modes),
            "backends": list(r.backends),
            "license": r.license,
            "source": r.source,
        }
        for r in ROBOTS.values()
    ]


@app.get("/api/scenes")
def list_scenes() -> dict[str, str]:
    return SCENES


@app.get("/api/tasks")
def list_tasks() -> list[dict[str, Any]]:
    return [
        {
            "id": t.id,
            "title": t.title,
            "description": t.description,
            "scene": t.scene,
            "time_limit_s": t.time_limit_s,
            "robots": [r.id for r in ROBOTS.values() if t.available_for(r)],
        }
        for t in TASKS.values()
    ]


@lru_cache(maxsize=8)
def _model(robot_id: str, scene: str):  # type: ignore[no-untyped-def]
    return build_scene(get_robot(robot_id), scene).model


def _checked_model(robot_id: str, scene: str):  # type: ignore[no-untyped-def]
    if robot_id not in ROBOTS or scene not in SCENES:
        raise HTTPException(404, "unknown robot or scene")
    return _model(robot_id, scene)


@app.get("/api/robots/{robot_id}/scenes/{scene}/model")
def get_model(robot_id: str, scene: str) -> dict[str, Any]:
    return model_descriptor(_checked_model(robot_id, scene))


@app.get("/api/robots/{robot_id}/scenes/{scene}/meshes.bin")
def get_meshes(robot_id: str, scene: str) -> Response:
    return Response(
        mesh_blob(_checked_model(robot_id, scene)),
        media_type="application/octet-stream",
        headers={"Cache-Control": "max-age=3600"},
    )


def _hub() -> Hub:
    if hub is None:
        raise HTTPException(503, "server starting")
    return hub


def _load_episode(episode_id: str) -> Episode:
    try:
        return _hub().store.load(episode_id)
    except KeyError as e:
        raise HTTPException(404, str(e)) from e


@app.get("/api/episodes")
def list_episodes() -> list[dict[str, Any]]:
    return _hub().store.list()


@app.get("/api/episodes/{episode_id}")
def get_episode(episode_id: str) -> dict[str, Any]:
    ep = _load_episode(episode_id)
    return ep.meta | {"events": ep.events}


def _png(img: Any) -> Response:
    return Response(encode_png(img), media_type="image/png", headers={"Cache-Control": "no-store"})


def _size(w: int | None, h: int | None, default: tuple[int, int]) -> tuple[int, int]:
    width, height = w or default[0], h or default[1]
    if not (1 <= width <= MAX_SIZE and 1 <= height <= MAX_SIZE):
        raise HTTPException(422, f"image size must be within 1..{MAX_SIZE} px")
    return width, height


HW_PORT_ENV = "OPENTELEOP_SO101_PORT"
HW_FAKE_ENV = "OPENTELEOP_FAKE_HARDWARE"


def hardware_status() -> dict[str, Any]:
    """Whether the (UNTESTED) SO-101 hardware backend can be selected, and why not."""
    from openteleop.adapters.so101_lerobot import ENABLE_ENV, ENABLE_VALUE

    fake = os.environ.get(HW_FAKE_ENV) == "1"
    port = os.environ.get(HW_PORT_ENV)
    if os.environ.get(ENABLE_ENV) != ENABLE_VALUE:
        reason = f"disabled: set {ENABLE_ENV}={ENABLE_VALUE} (untested; physical e-stop required)"
    elif not (fake or port):
        reason = f"no arm configured: set {HW_PORT_ENV}=<serial port> (or {HW_FAKE_ENV}=1 for the fake bus)"
    else:
        reason = None
    return {
        "robot_id": "so101",
        "available": reason is None,
        "reason": reason,
        "bus": "fake (no arm)" if fake else (port or None),
        "untested": True,
    }


def make_hardware(robot_id: str) -> Any:
    """Construct the gated SO-101 adapter (real LeRobot bus, or the explicit fake bus)."""
    status = hardware_status()
    if robot_id != status["robot_id"]:
        raise CommandRejected("hardware_unsupported", f"no hardware backend for {robot_id}")
    if not status["available"]:
        raise CommandRejected("hardware_disabled", status["reason"])
    from openteleop.adapters.so101_lerobot import So101LerobotAdapter

    if os.environ.get(HW_FAKE_ENV) == "1":
        from openteleop.adapters.fake_follower import FakeSO101Follower

        return So101LerobotAdapter("fake", activate=True, follower_factory=lambda p, n, m: FakeSO101Follower(p, n, m))
    return So101LerobotAdapter(os.environ[HW_PORT_ENV], activate=True)


@app.get("/api/backends")
def list_backends() -> dict[str, Any]:
    return {"mujoco": {"available": True}, "hardware": hardware_status()}


@app.get("/api/cameras/{camera}.png")
async def live_camera(camera: str, w: int | None = None, h: int | None = None) -> Response:
    """Render a camera at the current simulation state (live, or the replayed state during playback)."""
    hb = _hub()
    if not hb.rt.simulated:
        raise HTTPException(409, "camera renders are only available in simulation")
    async with hb.lock:  # consistent snapshot of the configuration; rendering happens after release
        qpos = hb.rt.adapter.data.qpos.copy()
        renderer = await hb.live_renderer()
        size = _size(w, h, hb.rt.robot.camera_resolution)
    if camera not in renderer.cameras:
        raise HTTPException(404, f"unknown camera '{camera}'")
    frames = await asyncio.wrap_future(renderer.submit(qpos, camera, *size))
    return _png(frames[0])


@app.get("/api/episodes/{episode_id}/frames/{camera}.png")
async def episode_frame(
    camera: str, episode_id: str, i: int = 0, w: int | None = None, h: int | None = None
) -> Response:
    """Render a camera at recorded tick `i` from the episode's stored qpos."""
    ep = await asyncio.to_thread(_load_episode, episode_id)
    robot_id, scene = ep.meta["robot_id"], ep.meta["scene"]
    if robot_id not in ROBOTS or scene not in SCENES:
        raise HTTPException(404, "episode robot/scene is not available")
    n = len(ep.arrays["qpos"])
    if not 0 <= i < n:
        raise HTTPException(404, f"tick {i} out of range 0..{n - 1}")
    renderer = await _hub().episode_renderer(robot_id, scene)
    if camera not in renderer.cameras:
        raise HTTPException(404, f"unknown camera '{camera}'")
    if ep.arrays["qpos"].shape[1] != renderer.model.nq:
        raise HTTPException(409, "episode does not match the current model (nq differs)")
    size = _size(w, h, ROBOTS[robot_id].camera_resolution)
    frames = await asyncio.wrap_future(renderer.submit(ep.arrays["qpos"][i], camera, *size))
    return _png(frames[0])


@app.get("/api/episodes/{episode_id}/trajectory")
def get_trajectory(episode_id: str, max_points: int = 2000) -> dict[str, Any]:
    """Downsampled time series for visualisation (not for training; use the exports)."""
    ep = _load_episode(episode_id)
    a = ep.arrays
    n = len(a["t"])
    idx = sorted(set(range(0, n, max(1, n // max(1, max_points)))) | ({n - 1} if n else set()))
    pick = {
        k: a[k][idx].tolist()
        for k in ("t", "ee_pos", "obs_q", "action_q", "obs_gripper_q", "action_gripper", "ik_status")
    }
    arms = ep.meta.get("arms", ["arm"])
    return pick | {"joints": ep.meta["arm_joints"], "arms": arms, "robot_id": ep.meta["robot_id"], "n_samples": n}


@app.get("/api/episodes/{episode_id}/export.json")
def export_json(episode_id: str) -> Response:

    body = json.dumps(_load_episode(episode_id).to_json(), allow_nan=False)
    return Response(
        body,
        media_type="application/json",
        headers={"Content-Disposition": f'attachment; filename="{episode_id}.json"'},
    )


@app.get("/api/episodes/{episode_id}/export.npz")
def export_npz(episode_id: str) -> Response:
    return Response(
        _load_episode(episode_id).to_npz_bytes(),
        media_type="application/octet-stream",
        headers={"Content-Disposition": f'attachment; filename="{episode_id}.npz"'},
    )


class EpisodePatch(BaseModel):
    outcome: Outcome | None = None
    notes: str | None = None


@app.patch("/api/episodes/{episode_id}")
def patch_episode(episode_id: str, body: EpisodePatch) -> dict[str, Any]:
    try:
        return _hub().store.update(episode_id, body.outcome, body.notes).summary()
    except KeyError as e:
        raise HTTPException(404, str(e)) from e


@app.delete("/api/episodes/{episode_id}")
def delete_episode(episode_id: str) -> dict[str, str]:
    h = _hub()
    if h.rt.playback is not None and h.rt.playback.ep.id == episode_id:
        raise HTTPException(409, "episode is being played back")
    try:
        h.store.delete(episode_id)
    except KeyError as e:
        raise HTTPException(404, str(e)) from e
    return {"deleted": episode_id}


async def _sender(c: Client) -> None:
    while True:
        await c.wake.wait()
        c.wake.clear()
        while c.replies:
            await c.ws.send_json(c.replies.popleft())
        if c.state_slot is not None:
            msg, c.state_slot = c.state_slot, None
            await c.ws.send_json(msg)


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket) -> None:
    assert hub is not None
    await ws.accept()
    c = Client(ws)
    hub.clients[c.id] = c
    c.send(
        {"type": "welcome", "protocol": PROTOCOL_VERSION, "client_id": c.id, "capabilities": hub.rt.capabilities_dict()}
    )
    sender = asyncio.create_task(_sender(c))
    try:
        while True:
            await hub.handle(c, await ws.receive_text())
    except WebSocketDisconnect:
        pass
    finally:
        sender.cancel()
        hub.clients.pop(c.id, None)
        if hub.owner == c.id:
            hub.owner = None
            async with hub.lock:
                # Never keep executing an orphaned operator's goal.
                hub.rt.stop()
