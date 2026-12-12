"""Synchronous observation-action recorder, sampled once per control tick."""

from __future__ import annotations

import datetime as dt
import time
from typing import TYPE_CHECKING, Any

import mujoco
import numpy as np

from openteleop.recording.episode import FIELDS, SCHEMA_VERSION, Episode, new_episode_id

if TYPE_CHECKING:
    from openteleop.runtime.runtime import Runtime

_IK_CODE = {"converged": 1, "unreachable": 2}
MAX_SECONDS = 600.0  # hard cap on episode length (memory bound)


class Recorder:
    def __init__(self, rt: Runtime, task: str, notes: str, control_mode: str | None):
        a = rt.adapter
        m, d = a.model, a.data
        self.spec = mujoco.mjtState.mjSTATE_INTEGRATION
        self.initial_state = np.empty(mujoco.mj_stateSize(m, self.spec))
        mujoco.mj_getState(m, d, self.initial_state, self.spec)
        self.t0 = float(d.time)
        now = dt.datetime.now(dt.UTC)
        self.meta: dict[str, Any] = {
            "id": new_episode_id(now),
            "schema": SCHEMA_VERSION,
            "created": now.isoformat(timespec="seconds"),
            "robot_id": rt.robot.id,
            "scene": rt.scene,
            "scene_seed": rt.scene_seed,  # None = the scene's default object layout
            "task": task,
            "notes": notes,
            "outcome": "unlabeled",
            "backend": "mujoco" if rt.simulated else "hardware",
            "simulated": rt.simulated,
            "mujoco_version": mujoco.__version__,
            "robot_source": rt.robot.source,
            "control_dt": rt.control_dt,
            "physics_dt": float(m.opt.timestep),
            "initial_control_mode": control_mode,
            "arms": [a.id for a in rt.robot.arms],
            "arm_joints": list(rt.robot.arm_joints),
            "gripper_joints": [j for a in rt.robot.arms if a.gripper for j in a.gripper.joints],
            "ee_sites": [a.ee_site for a in rt.robot.arms],
            "cameras": list(rt.robot.cameras) if rt.simulated else [],  # twin renders != real scene
            "camera_resolution": list(rt.robot.camera_resolution),
            "images": "not stored; rendered on demand from recorded qpos (pixel-identical to a live "
            "render at that tick: a MuJoCo render is a function of the configuration)",
            "objects": list(a.object_bodies),
            "frames": "world: MuJoCo world, +Z up, robot base at origin; quaternions (w,x,y,z)",
            "fields": FIELDS,
            "disclaimer": "Simulated teleoperation data. Not validated for real-world policy training.",
        }
        self.rows: dict[str, list[Any]] = {k: [] for k in FIELDS}
        self.sources: list[str] = ["none"]
        self.events: list[dict[str, Any]] = []
        self.event("record_start", {"task": task}, sim_time=self.t0)

    @property
    def id(self) -> str:
        return str(self.meta["id"])

    def elapsed(self, rt: Runtime) -> float:
        return float(rt.adapter.data.time) - self.t0

    def full(self, rt: Runtime) -> bool:
        return self.elapsed(rt) >= MAX_SECONDS

    def event(self, kind: str, detail: dict[str, Any] | None = None, sim_time: float | None = None) -> None:
        self.events.append(
            {"t": None if sim_time is None else sim_time - self.t0, "kind": kind, "detail": detail or {}}
        )

    def sample(self, rt: Runtime) -> None:
        a = rt.adapter
        d = a.data
        s = a.get_state()
        arm_ids = [a.id for a in rt.robot.arms]
        r = self.rows
        r["t"].append(float(d.time) - self.t0)
        r["wall_time"].append(time.time() * 1000.0)
        r["qpos"].append(d.qpos.copy())
        r["qvel"].append(d.qvel.copy())
        r["ctrl"].append(d.ctrl.copy())
        r["action_q"].append(rt.cmd_q.copy())
        r["action_q_goal"].append(rt.goal_q.copy())
        r["action_gripper"].append(rt.gripper_cmd.copy())
        r["obs_q"].append(s.q)
        r["obs_qd"].append(s.qd)
        r["obs_gripper_q"].append(s.gripper_q)
        r["ee_pos"].append(s.ee_pos)
        r["ee_quat"].append(s.ee_quat)
        r["object_pos"].append(d.xpos[a.object_ids].copy())
        r["object_quat"].append(d.xquat[a.object_ids].copy())
        r["object_contact_force"].append(a.object_contact_forces())
        r["n_contacts"].append(int(d.ncon))
        iks = [rt.last_ik.get(a) for a in arm_ids]
        r["ik_status"].append([0 if ik is None else _IK_CODE.get(ik.result.status, 0) for ik in iks])
        r["ik_position_error"].append([np.nan if ik is None else ik.result.position_error for ik in iks])
        r["armed"].append(int(rt.armed))
        src = rt.last_source or "none"
        if src not in self.sources:
            self.sources.append(src)
        r["input_source"].append(self.sources.index(src))

    def finish(self, outcome: str, end_reason: str) -> Episode:
        n = len(self.rows["t"])
        arrays = {}
        for k, v in self.rows.items():
            dtype = np.int32 if k in ("n_contacts", "ik_status", "armed", "input_source") else np.float64
            arrays[k] = np.asarray(v, dtype=dtype) if n else np.zeros((0,), dtype)
        self.meta |= {
            "outcome": outcome,
            "end_reason": end_reason,
            "n_samples": n,
            "input_sources": self.sources,
            "duration_s": float(arrays["t"][-1]) if n else 0.0,
        }
        self.event("record_stop", {"reason": end_reason}, sim_time=self.t0 + self.meta["duration_s"])
        return Episode(self.meta, arrays, self.initial_state, self.events)
