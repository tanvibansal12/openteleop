"""FAKE stand-in for LeRobot's SO-101 follower API, for exercising the hardware code path
without an arm (tests, and an opt-in dev mode). It is NOT a model of the real arm.

It mimics the parts of `lerobot.robots.so_follower.SO101Follower` that `So101LerobotAdapter`
uses, with `use_degrees=True` semantics: joint positions in degrees, gripper in 0..100 %.
  * `send_action` applies LeRobot's `max_relative_target` clamp (goal limited to +/- that many
    degrees from the present position) and returns the action actually sent.
  * Present positions move toward the goal at a fixed servo speed (deg/s), driven by a clock
    (wall clock by default; tests inject a fake clock for determinism).
"""

from __future__ import annotations

import time
from collections.abc import Callable
from typing import Any

MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")


class FakeSO101Follower:
    def __init__(
        self,
        port: str = "fake",
        robot_name: str = "fake_so101",
        max_relative_target_deg: float = 5.0,
        *,
        start_deg: dict[str, float] | None = None,
        speed_deg_s: float = 180.0,
        clock: Callable[[], float] = time.monotonic,
        calibrated: bool = True,
    ):
        self.port, self.robot_name = port, robot_name
        self.max_rel = max_relative_target_deg
        self.speed = speed_deg_s
        self.clock = clock
        self.is_calibrated = calibrated
        self.connected = False
        self.present = {m: 0.0 for m in MOTORS} | (start_deg or {})
        self.goal = dict(self.present)
        self._t = clock()
        self.actions: list[dict[str, float]] = []

    def connect(self, calibrate: bool = True) -> None:
        if calibrate:
            raise RuntimeError("fake follower: interactive calibration is not supported")
        self.connected = True
        self._t = self.clock()

    def disconnect(self) -> None:
        self.connected = False

    def _advance(self) -> None:
        now = self.clock()
        step = self.speed * max(0.0, now - self._t)
        self._t = now
        for m in MOTORS:
            err = self.goal[m] - self.present[m]
            self.present[m] += max(-step, min(step, err))

    def get_observation(self) -> dict[str, Any]:
        if not self.connected:
            raise RuntimeError("fake follower: not connected")
        self._advance()
        return {f"{m}.pos": v for m, v in self.present.items()}

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self.connected:
            raise RuntimeError("fake follower: not connected")
        self._advance()
        sent: dict[str, float] = {}
        for key, value in action.items():
            m = key.removesuffix(".pos")
            if m not in self.present:
                raise KeyError(f"fake follower: unknown motor '{m}'")
            lo, hi = self.present[m] - self.max_rel, self.present[m] + self.max_rel
            self.goal[m] = min(hi, max(lo, float(value)))  # LeRobot's max_relative_target clamp
            sent[key] = self.goal[m]
        self.actions.append(sent)
        return sent
