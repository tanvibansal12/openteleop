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
import logging
import time
from collections import deque
from functools import lru_cache
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import Response
from pydantic import ValidationError

from openteleop.api.protocol import (
    PROTOCOL_VERSION,
    CartesianTarget,
    Gripper,
    Hello,
    JointTargets,
    Ping,
    Reset,
    SelectRobot,
    SetArmed,
    Stop,
    client_message,
)
from openteleop.robots.registry import ROBOTS, get_robot
from openteleop.runtime.runtime import Runtime
from openteleop.safety.limits import CommandRejected, RateLimiter, SequenceGuard
from openteleop.simulation.geometry import mesh_blob, model_descriptor
from openteleop.simulation.scene import SCENES, build_scene

log = logging.getLogger("openteleop")

TELEMETRY_HZ = 30.0
WATCHDOG_S = 1.0  # owner silence (no msg incl. ping) that disarms the robot
CMD_RATE_HZ = 200.0
CMD_BURST = 50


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

    # ---- loops --------------------------------------------------------------
    async def control_loop(self) -> None:
        dt = self.rt.control_dt
        next_t = time.perf_counter()
        win_wall, win_sim = time.perf_counter(), self.rt.adapter.data.time
        while True:
            async with self.lock:
                self._watchdog()
                self.rt.tick()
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
            if self.owner is None:
                self.owner = c.id
                # seq is per-connection: acknowledgements must not carry over from a previous owner.
                self.rt.last_cmd_seq = -1
            if self.owner != c.id:
                raise CommandRejected("not_owner", f"client {self.owner} has control")
            async with self.lock:
                if isinstance(msg, SelectRobot):
                    if msg.scene not in SCENES:
                        raise CommandRejected("unknown_scene", msg.scene)
                    try:
                        get_robot(msg.robot_id)
                    except KeyError as e:
                        raise CommandRejected("unknown_robot", str(e)) from e
                    self.rt.load(msg.robot_id, msg.scene)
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
                    if self.rt.joint_targets(msg.seq, msg.targets):
                        c.send({"type": "warning", "code": "joint_limit_clamped", "seq": msg.seq})
                elif isinstance(msg, CartesianTarget):
                    self.rt.cartesian_target(msg.seq, msg.position, msg.quaternion)
                elif isinstance(msg, Gripper):
                    self.rt.gripper(msg.seq, msg.opening)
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
