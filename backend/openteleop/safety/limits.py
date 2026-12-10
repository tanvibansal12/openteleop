"""Command validation and limiting. Pure functions: easy to test, no simulator state."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray


class CommandRejected(ValueError):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


@dataclass(frozen=True)
class Clamped:
    value: NDArray[np.float64]
    clamped: bool


def require_finite(name: str, x: NDArray[np.float64]) -> None:
    if not np.all(np.isfinite(x)):
        raise CommandRejected("non_finite", f"{name} contains NaN or Inf")


def clamp_to_limits(q: NDArray[np.float64], lower: NDArray[np.float64], upper: NDArray[np.float64]) -> Clamped:
    require_finite("joint target", q)
    out = np.clip(q, lower, upper)
    return Clamped(out, bool(np.any(out != q)))


def clamp_to_workspace(p: NDArray[np.float64], lo: NDArray[np.float64], hi: NDArray[np.float64]) -> Clamped:
    require_finite("cartesian target", p)
    out = np.clip(p, lo, hi)
    return Clamped(out, bool(np.any(out != p)))


def rate_limit(
    current: NDArray[np.float64], goal: NDArray[np.float64], vmax: NDArray[np.float64], dt: float
) -> NDArray[np.float64]:
    """Move `current` toward `goal` by at most vmax*dt per element (per-joint velocity limit)."""
    step = np.clip(goal - current, -vmax * dt, vmax * dt)
    return current + step


class SequenceGuard:
    """Rejects stale or reordered commands: seq must strictly increase per session."""

    def __init__(self) -> None:
        self.last_seq = -1

    def accept(self, seq: int) -> None:
        if seq <= self.last_seq:
            raise CommandRejected("stale_command", f"seq {seq} <= last accepted {self.last_seq}")
        self.last_seq = seq


class RateLimiter:
    """Token bucket on command messages (protects the control loop from floods)."""

    def __init__(self, rate_hz: float, burst: int) -> None:
        self.rate = rate_hz
        self.capacity = float(burst)
        self.tokens = float(burst)
        self.t_last: float | None = None

    def allow(self, now: float) -> bool:
        if self.t_last is not None:
            self.tokens = min(self.capacity, self.tokens + (now - self.t_last) * self.rate)
        self.t_last = now
        if self.tokens >= 1.0:
            self.tokens -= 1.0
            return True
        return False
