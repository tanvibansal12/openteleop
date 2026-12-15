"""Episode data model and on-disk store.

On disk: <data_dir>/<episode_id>/episode.json (metadata) + data.npz (arrays).
All arrays share the leading time axis T (one sample per control tick, taken *after*
the physics step of that tick). Units SI, world frame +Z up, quaternions (w,x,y,z).
"""

from __future__ import annotations

import io
import json
import re
import shutil
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray

# Input sources that are not a person: motion the planner generated (waypoint trajectories). The
# recorder tags each sample with the last command's source, so the hold after a finished run also
# counts, until an operator commands again. Datasets of human demonstrations exclude these.
AUTONOMOUS_SOURCES = frozenset({"trajectory"})

SCHEMA_VERSION = "openteleop.episode/0.2"  # 0.2: per-arm EE / gripper / IK channels
Outcome = Literal["success", "failure", "unlabeled"]
_ID_RE = re.compile(r"^[0-9]{8}T[0-9]{6}_[0-9a-f]{6}$")

# Documented in every episode.json so a dataset is self-describing.
FIELDS: dict[str, str] = {
    "t": "s, sim time since episode start",
    "wall_time": "ms, server wall clock (unix epoch)",
    "qpos": "full MuJoCo qpos (robot + free-joint objects), model joint order",
    "qvel": "full MuJoCo qvel",
    "ctrl": "full actuator ctrl vector applied during this tick (exact action for command replay)",
    "action_q": "rad|m, all arms flat (meta.arm_joints order): joint position setpoint after velocity limiting (what the actuators tracked)",
    "action_q_goal": "rad|m, operator goal after IK and limit clamping, before velocity limiting",
    "action_gripper": "(T, n_arms) normalised gripper opening command in [0,1], 0 = closed",
    "obs_q": "rad|m, measured arm joint positions",
    "obs_qd": "rad/s|m/s, measured arm joint velocities",
    "obs_gripper_q": "raw gripper joint positions",
    "ee_pos": "m, (T, n_arms, 3) end-effector site positions, world (meta.arms order)",
    "ee_quat": "(w,x,y,z), (T, n_arms, 4) end-effector site orientations, world",
    "object_pos": "m, (T, n_objects, 3) object body positions, world",
    "object_quat": "(w,x,y,z), (T, n_objects, 4)",
    "object_contact_force": "N, (T, n_objects) sum of contact normal force magnitudes on each object",
    "n_contacts": "number of active MuJoCo contacts",
    "ik_status": "(T, n_arms) 0 = no IK target yet, 1 = converged, 2 = unreachable (best effort applied)",
    "ik_position_error": "m, (T, n_arms) residual of the latest IK solve per arm",
    "armed": "1 if motion commands were enabled",
    "input_source": "index into meta.input_sources of the last command's source (0 = none yet)",
}


def _savez(file: Any, arrays: dict[str, NDArray[Any]]) -> None:
    # numpy's stubs type **kwds as colliding with `allow_pickle: bool`; arrays are plain ndarrays.
    np.savez_compressed(file, **arrays)  # type: ignore[arg-type]


def new_episode_id(now: Any) -> str:
    return f"{now:%Y%m%dT%H%M%S}_{np.random.default_rng().integers(0, 2**24):06x}"


def valid_id(episode_id: str) -> bool:
    return bool(_ID_RE.match(episode_id))


def _json_array(a: NDArray[Any]) -> Any:
    """ndarray -> nested lists; non-finite floats become null (JSON has no NaN/Inf)."""
    if np.issubdtype(a.dtype, np.floating) and not np.all(np.isfinite(a)):
        obj = a.astype(object)
        obj[~np.isfinite(a)] = None
        return obj.tolist()
    return a.tolist()


@dataclass
class Episode:
    meta: dict[str, Any]
    arrays: dict[str, NDArray[Any]]
    initial_state: NDArray[np.float64]  # mj_getState(mjSTATE_INTEGRATION) at t = 0
    events: list[dict[str, Any]] = field(default_factory=list)

    @property
    def id(self) -> str:
        return str(self.meta["id"])

    def summary(self) -> dict[str, Any]:
        keys = ("id", "robot_id", "scene", "created", "duration_s", "n_samples", "outcome", "task", "notes")
        return {k: self.meta.get(k) for k in keys} | {"n_events": len(self.events), "autonomous": self.autonomous}

    @property
    def autonomous(self) -> bool:
        """True if any sample was commanded by the planner rather than an operator input."""
        return bool(AUTONOMOUS_SOURCES & set(self.meta.get("input_sources", [])))

    def autonomous_mask(self) -> NDArray[np.bool_]:
        """Per sample: commanded by the planner (see AUTONOMOUS_SOURCES)."""
        names = list(self.meta.get("input_sources", []))
        auto = np.array([n in AUTONOMOUS_SOURCES for n in names] or [False])
        return auto[np.asarray(self.arrays["input_source"], dtype=np.int64)]

    def to_json(self) -> dict[str, Any]:
        """Full episode as JSON-serialisable data (export format)."""
        return {
            "meta": self.meta | {"events": self.events},
            "initial_state": self.initial_state.tolist(),
            "arrays": {k: _json_array(v) for k, v in self.arrays.items()},
        }

    def to_npz_bytes(self) -> bytes:
        buf = io.BytesIO()
        meta = json.dumps(self.meta | {"events": self.events})
        _savez(buf, {"initial_state": self.initial_state, "metadata_json": np.array(meta), **self.arrays})
        return buf.getvalue()


class EpisodeStore:
    def __init__(self, root: Path):
        self.root = root
        root.mkdir(parents=True, exist_ok=True)

    def _dir(self, episode_id: str) -> Path:
        if not valid_id(episode_id):
            raise KeyError(f"invalid episode id '{episode_id}'")
        return self.root / episode_id

    def save(self, ep: Episode) -> None:
        d = self._dir(ep.id)
        d.mkdir(parents=True, exist_ok=False)
        _savez(d / "data.npz", {"initial_state": ep.initial_state, **ep.arrays})
        self._write_meta(d, ep)

    def _write_meta(self, d: Path, ep: Episode) -> None:
        tmp = d / "episode.json.tmp"
        tmp.write_text(json.dumps(ep.meta | {"events": ep.events}, indent=1))
        tmp.replace(d / "episode.json")  # atomic metadata update

    @staticmethod
    def _upgrade(meta: dict[str, Any], arrays: dict[str, NDArray[Any]]) -> None:
        """Schema 0.1 (single arm) -> 0.2 shapes, in memory."""
        if meta.get("schema") == "openteleop.episode/0.1":
            for k in ("ee_pos", "ee_quat"):
                arrays[k] = arrays[k][:, None, :]
            for k in ("action_gripper", "ik_status", "ik_position_error"):
                arrays[k] = arrays[k][:, None]
            meta.setdefault("arms", ["arm"])

    def load(self, episode_id: str) -> Episode:
        d = self._dir(episode_id)
        if not (d / "episode.json").exists():
            raise KeyError(f"episode '{episode_id}' not found")
        meta = json.loads((d / "episode.json").read_text())
        events = meta.pop("events", [])
        with np.load(d / "data.npz") as z:
            arrays = {k: z[k] for k in z.files if k != "initial_state"}
            initial = z["initial_state"]
        self._upgrade(meta, arrays)
        return Episode(meta, arrays, initial, events)

    def list(self) -> list[dict[str, Any]]:
        out = []
        for d in sorted(self.root.iterdir(), reverse=True):
            f = d / "episode.json"
            if d.is_dir() and valid_id(d.name) and f.exists():
                meta = json.loads(f.read_text())
                ep = Episode(meta, {}, np.zeros(0), meta.get("events", []))
                out.append(ep.summary())
        return out

    def update(self, episode_id: str, outcome: Outcome | None, notes: str | None) -> Episode:
        ep = self.load(episode_id)
        if outcome is not None:
            ep.meta["outcome"] = outcome
        if notes is not None:
            ep.meta["notes"] = notes
        self._write_meta(self._dir(episode_id), ep)
        return ep

    def delete(self, episode_id: str) -> None:
        d = self._dir(episode_id)
        if not d.exists():
            raise KeyError(f"episode '{episode_id}' not found")
        shutil.rmtree(d)
