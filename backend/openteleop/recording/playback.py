"""Episode playback in two explicitly distinguished modes.

* "state":   kinematic replay. Recorded qpos/qvel are written into the simulator and
             mj_forward is called; no dynamics are integrated. Shows exactly what was recorded.
* "command": re-execution. The simulator is restored to the episode's initial integration
             state (mj_setState) and the recorded actuator ctrl is applied tick by tick
             through the physics. Divergence from the recorded trajectory is measured and
             reported; it is ~0 only when model, MuJoCo build and platform match.
"""

from __future__ import annotations

from typing import Any, Literal

import mujoco
import numpy as np

from openteleop.recording.episode import Episode

PlaybackMode = Literal["state", "command"]


class Playback:
    def __init__(self, ep: Episode, mode: PlaybackMode, model: mujoco.MjModel, data: mujoco.MjData, substeps: int):
        self.ep = ep
        self.mode = mode
        self.m, self.d = model, data
        self.substeps = substeps
        self.n = int(ep.meta["n_samples"])
        self.i = 0
        self.paused = False
        self.done = self.n == 0
        self.max_q_divergence = 0.0  # rad|m, max |q_replay - q_recorded| over arm joints
        self.max_object_divergence = 0.0  # m
        spec = mujoco.mjtState.mjSTATE_INTEGRATION
        if ep.initial_state.shape[0] != mujoco.mj_stateSize(model, spec):
            raise ValueError("episode state size does not match the loaded model")
        if ep.arrays["qpos"].shape[1:] != (model.nq,) or ep.arrays["ctrl"].shape[1:] != (model.nu,):
            raise ValueError("episode arrays do not match the loaded model")
        mujoco.mj_setState(model, data, ep.initial_state, spec)
        mujoco.mj_forward(model, data)
        self.arm_qadr: np.ndarray | None = None
        self.obj_ids: np.ndarray | None = None

    def bind(self, arm_qadr: np.ndarray, object_ids: list[int]) -> None:
        self.arm_qadr = arm_qadr
        self.obj_ids = np.array(object_ids, dtype=int)

    def seek(self, t: float) -> None:
        if self.mode != "state":
            raise ValueError("seek is only supported in state playback (command replay must run from t=0)")
        self.i = int(np.clip(np.searchsorted(self.ep.arrays["t"], t), 0, max(self.n - 1, 0)))
        self._apply_state(self.i)
        self.done = False

    def _apply_state(self, i: int) -> None:
        self.d.qpos[:] = self.ep.arrays["qpos"][i]
        self.d.qvel[:] = self.ep.arrays["qvel"][i]
        self.d.ctrl[:] = self.ep.arrays["ctrl"][i]
        self.d.time = self.ep.arrays["t"][i]
        mujoco.mj_forward(self.m, self.d)

    def step(self) -> None:
        if self.done or self.paused:
            return
        a = self.ep.arrays
        if self.mode == "state":
            self._apply_state(self.i)
        else:
            self.d.ctrl[:] = a["ctrl"][self.i]
            mujoco.mj_step(self.m, self.d, nstep=self.substeps)
            if self.arm_qadr is not None:
                dq = np.abs(self.d.qpos[self.arm_qadr] - a["obs_q"][self.i])
                self.max_q_divergence = max(self.max_q_divergence, float(np.max(dq)))
            if self.obj_ids is not None and len(self.obj_ids):
                dp = np.linalg.norm(self.d.xpos[self.obj_ids] - a["object_pos"][self.i], axis=1)
                self.max_object_divergence = max(self.max_object_divergence, float(np.max(dp)))
        self.i += 1
        if self.i >= self.n:
            self.done = True
            self.i = self.n - 1

    def status(self) -> dict[str, Any]:
        t = self.ep.arrays["t"]
        return {
            "episode_id": self.ep.id,
            "mode": self.mode,
            "t": float(t[self.i]) if self.n else 0.0,
            "duration": float(t[-1]) if self.n else 0.0,
            "index": self.i,
            "paused": self.paused,
            "done": self.done,
            "max_q_divergence": self.max_q_divergence if self.mode == "command" else None,
            "max_object_divergence": self.max_object_divergence if self.mode == "command" else None,
        }
