"""Operator-defined waypoint trajectories: validated before motion, then executed exactly.

Planning (no robot motion, safe to run off the control loop on private solver copies):
  * The end-effector path is the straight line between consecutive waypoints (starting at the
    arm's commanded pose), sampled every CART_STEP metres and ROT_STEP radians (pose arms:
    quaternion slerp; position-only arms with an approach axis: linear pitch interpolation).
  * Every sample is solved with the runtime's IK seeded from the previous sample, so the joint
    path is continuous. A sample that does not converge, or a joint-space step between samples that
    collides (same checker and rule as live commands), rejects the *whole* trajectory, naming the
    segment and the reason. Nothing moves on rejection.
  * Timing: each step lasts max(|dp| / speed, max_i |dq_i| / (VEL_MARGIN * vmax_i)) so the
    commanded Cartesian speed is never exceeded and the joint setpoint never asks for more than
    VEL_MARGIN of a joint's velocity limit (the safety rate limiter then tracks it without lag).
  * A waypoint may command the gripper on arrival; the run then waits `dwell_s` (default: the time
    the gripper needs to travel fully at its rate limit).

Several arms (bimanual robots) are planned one by one as above, each checked against the others
held still, then merged onto one timeline (all arms start together; an arm that finishes early holds
its last setpoint). The merged path is collision-checked again between every pair of consecutive
merged samples: the per-arm checks never saw the arms moving *together*, and arm-vs-arm contact is
only decided there. Each arm is piecewise-linear in its own sample times, so the merged path is
piecewise-linear on the union of those times, and checking consecutive merged samples (subdivided in
joint space) checks exactly what executes. Per-arm checks are conservative (they may refuse a path
that only works because the other arm moves away first); they never accept an unsafe one.

Execution: `TrajectoryRun.advance()` is called by Runtime.tick() and sets the joint goal by linear
interpolation of the validated path at the run's time, and the gripper goals at event times.
It is cancelled by STOP, disarming, any manual motion command, a reset or robot switch, and a
control handover; the reason is reported.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Literal

import numpy as np
from numpy.typing import NDArray

from openteleop.kinematics.collision import CollisionChecker
from openteleop.kinematics.ik import IkSolver
from openteleop.safety.limits import CommandRejected

CART_STEP = 0.005  # [m] max end-effector translation between validated samples
ROT_STEP = np.radians(3.0)  # [rad] max orientation change between samples
VEL_MARGIN = 0.8  # fraction of each joint's velocity limit the timed path may use
MAX_WAYPOINTS = 50
MAX_SAMPLES = 20000
MAX_SPEED = 0.3  # [m/s]

TrajStatus = Literal["running", "done", "cancelled"]


@dataclass(frozen=True)
class Waypoint:
    position: NDArray[np.float64]  # world [m]
    quaternion: NDArray[np.float64] | None = None  # pose arms (w, x, y, z)
    approach_pitch: float | None = None  # position-only arms with an approach axis [rad]
    gripper: float | None = None  # opening to command on arrival, 0..1
    dwell_s: float | None = None  # wait after arrival; default: gripper travel time if gripper set


@dataclass
class ArmPlan:
    """One arm's validated path (the other arms held at their goal)."""

    arm: str
    arm_index: int
    arm_slice: slice
    t: NDArray[np.float64]  # sample times [s], t[0] = 0
    q: NDArray[np.float64]  # (n, n_robot_joints) goal at each sample
    ee: NDArray[np.float64]  # (n, 3) end-effector positions
    events: list[tuple[float, float]]  # (time, gripper opening) for this arm
    arrivals: list[float]  # arrival time at each waypoint

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    def q_at(self, t: NDArray[np.float64]) -> NDArray[np.float64]:
        """This arm's joints at times t (linear between samples, held after the end)."""
        qa = self.q[:, self.arm_slice]
        return np.stack([np.interp(t, self.t, qa[:, j]) for j in range(qa.shape[1])], axis=1)


@dataclass
class Plan:
    """All arms on one timeline: what TrajectoryRun executes."""

    arms: list[str]
    t: NDArray[np.float64]  # sample times [s], t[0] = 0
    q: NDArray[np.float64]  # (n, n_robot_joints) goal at each sample
    ee: NDArray[np.float64]  # (n, n_arms, 3) end-effector positions (for display / tests)
    events: list[tuple[float, int, float]]  # (time, arm index, gripper opening), time-ordered
    arrivals: dict[str, list[float]]  # per arm: arrival time at each waypoint

    @property
    def duration(self) -> float:
        return float(self.t[-1])


@dataclass
class TrajectoryRun:
    plan: Plan
    t: float = 0.0
    status: TrajStatus = "running"
    reason: str | None = None
    _next_event: int = field(default=0, repr=False)

    def advance(self, dt: float, goal_q: NDArray[np.float64], gripper_goal: NDArray[np.float64]) -> None:
        """Move the run forward by dt and write the goals it commands (in place)."""
        if self.status != "running":
            return
        self.t = min(self.t + dt, self.plan.duration)
        p = self.plan
        k = int(np.searchsorted(p.t, self.t, side="right")) - 1
        if k >= len(p.t) - 1:
            goal_q[:] = p.q[-1]
        else:
            s = (self.t - p.t[k]) / max(p.t[k + 1] - p.t[k], 1e-12)
            goal_q[:] = p.q[k] + (p.q[k + 1] - p.q[k]) * s
        while self._next_event < len(p.events) and p.events[self._next_event][0] <= self.t + 1e-9:
            _, arm_index, opening = p.events[self._next_event]
            gripper_goal[arm_index] = opening
            self._next_event += 1
        if self.t >= p.duration - 1e-9:
            self.status = "done"

    def cancel(self, reason: str) -> None:
        if self.status == "running":
            self.status = "cancelled"
            self.reason = reason

    def reached(self) -> dict[str, int]:
        """Per arm: number of waypoints reached so far."""
        return {a: int(sum(1 for x in arr if x <= self.t + 1e-9)) for a, arr in self.plan.arrivals.items()}

    def status_dict(self) -> dict[str, object]:
        return {
            "arms": list(self.plan.arms),
            "status": self.status,
            "reason": self.reason,
            "t": self.t,
            "duration": self.plan.duration,
            "reached": self.reached(),
            "waypoints": {a: len(arr) for a, arr in self.plan.arrivals.items()},
        }


def _slerp(q0: NDArray[np.float64], q1: NDArray[np.float64], s: float) -> NDArray[np.float64]:
    d = float(np.dot(q0, q1))
    if d < 0.0:  # shortest arc
        q1, d = -q1, -d
    if d > 0.9995:
        out = q0 + (q1 - q0) * s
        return out / np.linalg.norm(out)
    th = float(np.arccos(d))
    out = (np.sin((1 - s) * th) * q0 + np.sin(s * th) * q1) / np.sin(th)
    return np.asarray(out, dtype=np.float64)


def _angle(q0: NDArray[np.float64], q1: NDArray[np.float64]) -> float:
    return float(2.0 * np.arccos(min(1.0, abs(float(np.dot(q0, q1))))))


def plan_trajectory(
    *,
    arm: str,
    arm_index: int,
    ik: IkSolver,
    collision: CollisionChecker,
    qpos_full: NDArray[np.float64],
    arm_qadr: NDArray[np.int_],
    arm_slice: slice,
    goal_q: NDArray[np.float64],
    lower: NDArray[np.float64],
    upper: NDArray[np.float64],
    vmax: NDArray[np.float64],
    ws_lo: NDArray[np.float64],
    ws_hi: NDArray[np.float64],
    pose_ik: bool,
    pitch_axis: int | None,
    waypoints: list[Waypoint],
    speed: float,
    gripper_rate: float,
    collision_step: float,
) -> ArmPlan:
    """Validate and time one arm's waypoint trajectory. Raises CommandRejected (nothing moves) if any
    part is invalid, unreachable or colliding. `ik` and `collision` must be private copies."""
    if not 1 <= len(waypoints) <= MAX_WAYPOINTS:
        raise CommandRejected("trajectory_invalid", f"1..{MAX_WAYPOINTS} waypoints required")
    if not (np.isfinite(speed) and 0.0 < speed <= MAX_SPEED):
        raise CommandRejected("trajectory_invalid", f"speed must be in (0, {MAX_SPEED}] m/s")
    for n, w in enumerate(waypoints, 1):
        if np.any(w.position < ws_lo - 1e-9) or np.any(w.position > ws_hi + 1e-9):
            raise CommandRejected("trajectory_invalid", f"waypoint {n} is outside the robot's workspace box")

    q = goal_q.copy()
    ik.set_context(qpos_full)
    p_prev, quat_prev = ik.fk(q[arm_slice])
    pitch_prev = None
    if pitch_axis is not None:
        pitch_prev = float(np.arcsin(np.clip(ik.data.site_xmat[ik.site_id].reshape(3, 3)[2, pitch_axis], -1, 1)))

    full = qpos_full.copy()
    full[arm_qadr] = q
    allowed = collision.excess(full) + 1e-4  # as for live commands: never worse than now
    ts, qs, ees = [0.0], [q.copy()], [p_prev.copy()]
    events: list[tuple[float, float]] = []
    arrivals: list[float] = []
    t = 0.0
    for n, w in enumerate(waypoints, 1):
        quat_goal = None
        if pose_ik:
            quat_goal = quat_prev if w.quaternion is None else w.quaternion / np.linalg.norm(w.quaternion)
        pitch_goal = pitch_prev if w.approach_pitch is None else float(w.approach_pitch)
        dist = float(np.linalg.norm(w.position - p_prev))
        rot = _angle(quat_prev, quat_goal) if quat_goal is not None else 0.0
        dpitch = abs(pitch_goal - pitch_prev) if pitch_goal is not None and pitch_prev is not None else 0.0
        steps = max(1, int(np.ceil(max(dist / CART_STEP, rot / ROT_STEP, dpitch / ROT_STEP))))
        if len(ts) + steps > MAX_SAMPLES:
            raise CommandRejected("trajectory_invalid", "trajectory too long")
        for k in range(1, steps + 1):
            s = k / steps
            p = p_prev + (w.position - p_prev) * s
            qt = _slerp(quat_prev, quat_goal, s) if quat_goal is not None else None
            hold = None
            if pitch_goal is not None and pitch_prev is not None:
                hold = float(np.sin(pitch_prev + (pitch_goal - pitch_prev) * s))
            res = ik.solve(q[arm_slice], p, qt, hold_value=hold)
            if res.status != "converged":
                raise CommandRejected(
                    "trajectory_unreachable",
                    f"segment to waypoint {n} is not reachable at {np.round(p * 1000).astype(int).tolist()} mm "
                    f"(IK residual {res.position_error * 1000:.1f} mm)",
                )
            q_new = q.copy()
            q_new[arm_slice] = np.clip(res.q, lower[arm_slice], upper[arm_slice])
            m_steps = max(1, int(np.ceil(float(np.max(np.abs(q_new - q))) / collision_step)))
            for j in range(1, m_steps + 1):
                full[arm_qadr] = q + (q_new - q) * (j / m_steps)
                if collision.excess(full) > allowed:
                    hits = collision.check(full)
                    what = hits[0].describe() if hits else "collision"
                    raise CommandRejected("trajectory_collision", f"segment to waypoint {n} collides: {what}")
            dp = float(np.linalg.norm(p - ees[-1]))
            dt = max(dp / speed, float(np.max(np.abs(q_new - q) / (VEL_MARGIN * vmax))), 1e-3)
            t += dt
            q = q_new
            ts.append(t)
            qs.append(q.copy())
            ees.append(p.copy())
        arrivals.append(t)
        dwell = w.dwell_s
        if w.gripper is not None:
            events.append((t, float(np.clip(w.gripper, 0.0, 1.0))))
            if dwell is None:
                dwell = 1.0 / gripper_rate  # full travel at the gripper's rate limit
        if dwell:
            t += float(dwell)
            ts.append(t)
            qs.append(q.copy())
            ees.append(ees[-1].copy())
        p_prev = w.position.copy()
        if quat_goal is not None:
            quat_prev = quat_goal
        if pitch_goal is not None:
            pitch_prev = pitch_goal
    return ArmPlan(arm, arm_index, arm_slice, np.array(ts), np.array(qs), np.array(ees), events, arrivals)


def merge_plans(
    plans: list[ArmPlan],
    *,
    collision: CollisionChecker,
    qpos_full: NDArray[np.float64],
    arm_qadr: NDArray[np.int_],
    collision_step: float,
) -> Plan:
    """Put per-arm plans on one timeline and check the arms moving together (see module doc)."""
    if not plans:
        raise CommandRejected("trajectory_invalid", "no arm has waypoints")
    t = np.unique(np.concatenate([p.t for p in plans]))
    q = np.repeat(plans[0].q[:1], len(t), axis=0)  # all plans start from the same goal
    for p in plans:
        q[:, p.arm_slice] = p.q_at(t)
    if len(plans) > 1:
        full = qpos_full.copy()
        full[arm_qadr] = q[0]
        allowed = collision.excess(full) + 1e-4  # as for live commands: never worse than now
        for k in range(1, len(t)):
            m_steps = max(1, int(np.ceil(float(np.max(np.abs(q[k] - q[k - 1]))) / collision_step)))
            for j in range(1, m_steps + 1):
                full[arm_qadr] = q[k - 1] + (q[k] - q[k - 1]) * (j / m_steps)
                if collision.excess(full) > allowed:
                    hits = collision.check(full)
                    what = hits[0].describe() if hits else "collision"
                    raise CommandRejected(
                        "trajectory_collision", f"the arms' paths collide when run together at {t[k]:.2f} s: {what}"
                    )
    ee = np.stack([np.stack([np.interp(t, p.t, p.ee[:, c]) for c in range(3)], axis=1) for p in plans], axis=1)
    events = sorted(((et, p.arm_index, op) for p in plans for et, op in p.events), key=lambda e: e[0])
    return Plan([p.arm for p in plans], t, q, ee, events, {p.arm: list(p.arrivals) for p in plans})


def plan_paths(planners: Sequence[Callable[[], ArmPlan]], merge: Callable[[list[ArmPlan]], Plan]) -> Plan:
    """Plan every arm (each on its private solver copies), then merge and check them together."""
    return merge([plan() for plan in planners])
