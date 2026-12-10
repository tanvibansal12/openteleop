"""Local task engine: a task = initial scene + goal + deterministic success check.

Success is evaluated every control tick from simulator state only (no operator input),
so the same episode always gets the same verdict.

pick_place_red (single-arm robots): move the red cube (cube_0) into the place zone, let go.
handover_red (multi-arm robots): same goal, and every arm must have touched the cube during
  the attempt. On ALOHA the geometry forces a handover anyway (cube only reachable by the left
  arm, zone only by the right); the explicit check keeps the verdict independent of that.

  Success when ALL hold continuously for `dwell_s`:
    in_zone   cube centre (x, y) inside the zone square
    resting   cube centre height within `rest_tolerance` of its half-size (on the surface)
              and linear speed < `rest_speed`
    released  no contact between the cube and any robot geom
    all_arms  (handover only) each arm has contacted the cube at some point since task start
  Failure on timeout (sim time) or when the operator aborts / resets / switches robot.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import TYPE_CHECKING, Any, Literal

import mujoco
import numpy as np

from openteleop.robots.registry import RobotSpec

if TYPE_CHECKING:
    from openteleop.runtime.runtime import Runtime

TaskStatus = Literal["running", "success", "failure"]


@dataclass(frozen=True)
class TaskSpec:
    id: str
    title: str
    description: str
    scene: str
    object: str
    time_limit_s: float = 120.0
    dwell_s: float = 0.5
    rest_tolerance: float = 0.003  # [m]
    rest_speed: float = 0.02  # [m/s]
    require_all_arms: bool = False
    min_arms: int = 1
    max_arms: int = 1

    def available_for(self, robot: RobotSpec) -> bool:
        return robot.place_zone is not None and self.min_arms <= len(robot.arms) <= self.max_arms

    def criteria(self, robot: RobotSpec) -> dict[str, Any]:
        assert robot.place_zone is not None
        (zx, zy), zh = robot.place_zone
        return asdict(self) | {"zone_center": [zx, zy], "zone_half_width": zh, "cube_half_size": robot.cube_half_size}


TASKS: dict[str, TaskSpec] = {
    t.id: t
    for t in (
        TaskSpec(
            id="pick_place_red",
            title="Place the red cube in the green zone",
            description="Pick up the red cube and set it down inside the green square. Release it there.",
            scene="pick_place",
            object="cube_0",
        ),
        TaskSpec(
            id="handover_red",
            title="Hand the red cube across and place it",
            description="Pick up the red cube with one arm, hand it to the other arm, and set it down in the green square.",
            scene="pick_place",
            object="cube_0",
            time_limit_s=180.0,
            require_all_arms=True,
            min_arms=2,
            max_arms=8,
        ),
    )
}


class TaskMonitor:
    def __init__(self, spec: TaskSpec, rt: Runtime):
        robot = rt.robot
        if not spec.available_for(robot) or robot.place_zone is None:
            raise ValueError(f"task {spec.id} not available for {robot.id}")
        m = rt.adapter.model
        self.spec = spec
        self.robot = robot
        (zx, zy), self.zone_h = robot.place_zone
        self.zone_c = np.array([zx, zy])
        self.body = int(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, spec.object))
        if self.body < 0:
            raise ValueError(f"object {spec.object} not in scene")
        jnt = int(m.body_jntadr[self.body])
        self.dof = int(m.jnt_dofadr[jnt])  # free joint: 3 linear then 3 angular velocities (world)
        self.obj_geoms = {g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == self.body}
        objects = set(rt.adapter.object_ids)
        self.robot_geoms = {
            g for g in range(m.ngeom) if int(m.geom_bodyid[g]) not in objects and int(m.geom_bodyid[g]) != 0
        }
        self.t0 = float(rt.adapter.data.time)
        self.status: TaskStatus = "running"
        self.end_reason: str | None = None
        self.dwell = 0.0
        self.arm_geoms = {
            arm: {g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in bodies}
            for arm, bodies in rt.adapter.arm_bodies.items()
        }
        self.arms_contacted: set[str] = set()
        self.checks = {"in_zone": False, "resting": False, "released": False}
        if spec.require_all_arms:
            self.checks["all_arms"] = False
        self.episode_id: str | None = None
        self.last_elapsed = 0.0

    def elapsed(self, rt: Runtime) -> float:
        """Sim time since task start [s]."""
        return float(rt.adapter.data.time) - self.t0

    def finish(self, status: TaskStatus, reason: str) -> None:
        if self.status == "running":
            self.status = status
            self.end_reason = reason

    def update(self, rt: Runtime) -> None:
        """Evaluate once per control tick (after the physics step)."""
        if self.status != "running":
            return
        self.last_elapsed = self.elapsed(rt)
        d = rt.adapter.data
        p = d.xpos[self.body]
        speed = float(np.linalg.norm(d.qvel[self.dof : self.dof + 3]))
        touching = False
        for k in range(d.ncon):
            c = d.contact[k]
            g1, g2 = int(c.geom1), int(c.geom2)
            other = g2 if g1 in self.obj_geoms else g1 if g2 in self.obj_geoms else None
            if other is None or other not in self.robot_geoms:
                continue
            touching = True
            for arm, geoms in self.arm_geoms.items():
                if other in geoms:
                    self.arms_contacted.add(arm)
        self.checks = {
            "in_zone": bool(np.all(np.abs(p[:2] - self.zone_c) <= self.zone_h)),
            "resting": abs(float(p[2]) - self.robot.cube_half_size) < self.spec.rest_tolerance
            and speed < self.spec.rest_speed,
            "released": not touching,
        }
        if self.spec.require_all_arms:
            self.checks["all_arms"] = self.arms_contacted >= set(self.arm_geoms)
        self.dwell = self.dwell + rt.control_dt if all(self.checks.values()) else 0.0
        if self.dwell >= self.spec.dwell_s - 1e-9:
            self.finish("success", "task_success")
        elif self.last_elapsed >= self.spec.time_limit_s:
            self.finish("failure", "task_timeout")

    def status_dict(self) -> dict[str, Any]:
        return {
            "task_id": self.spec.id,
            "title": self.spec.title,
            "description": self.spec.description,
            "status": self.status,
            "end_reason": self.end_reason,
            "elapsed": self.last_elapsed,
            "time_limit": self.spec.time_limit_s,
            "checks": self.checks,
            "dwell": self.dwell,
            "dwell_required": self.spec.dwell_s,
            "episode_id": self.episode_id,
            "arms_contacted": sorted(self.arms_contacted),
        }
