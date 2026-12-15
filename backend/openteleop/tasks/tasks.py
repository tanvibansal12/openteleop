"""Local task engine: a task = initial scene + goal + deterministic success check.

Success is evaluated every control tick from simulator state only (no operator input),
so the same episode always gets the same verdict. Starts can be seeded (random object layout,
recorded as the episode's scene_seed).

Goals (all checks must hold continuously for `dwell_s`; failure on timeout, abort, reset or
robot switch):

  zone       pick_place_red (single arm), handover_red (multi-arm)
    in_zone     red cube centre (x, y) inside the zone square
    resting     red cube centre height within `rest_tolerance` of its half-size, speed < rest_speed
    released    no contact between the red cube and any robot geom
    lifted      at some point since the start, the cube's bottom was at least `lift_cube_widths`
                cube widths off the table (so pushing it in does not count as picking it up)
    all_arms    (handover) every arm has contacted the cube since the task started

  container  place_in_box (single arm): red cube inside the open box at the zone
    in_container  cube centre inside the box's inner square and below the rim
    resting / released / lifted  as above

  stack      stack_blue_on_red (single arm): blue cube resting on top of the red cube
    aligned     |xy(blue) - xy(red)| <= stack_xy_tolerance
    on_top      z(blue) - z(red) within rest_tolerance of one cube width
    resting     red on the surface, both cubes slower than rest_speed
    released    no robot contact with either cube
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import TYPE_CHECKING, Any, Literal

import mujoco
import numpy as np

from openteleop.robots.registry import RobotSpec
from openteleop.simulation.scene import container_height

if TYPE_CHECKING:
    from openteleop.runtime.runtime import Runtime

TaskStatus = Literal["running", "success", "failure"]
Goal = Literal["zone", "container", "stack"]


@dataclass(frozen=True)
class TaskSpec:
    id: str
    title: str
    description: str
    scene: str
    goal: Goal
    object: str  # the cube being placed (stack: the top cube)
    base_object: str | None = None  # stack: the bottom cube
    time_limit_s: float = 120.0
    dwell_s: float = 0.5
    rest_tolerance: float = 0.003  # [m]
    rest_speed: float = 0.02  # [m/s]
    stack_xy_tolerance_cubes: float = 0.5  # aligned if within this many half-sizes in x-y
    require_all_arms: bool = False
    lift_cube_widths: float = 1.0  # zone/container: the cube must have been lifted this high at least once
    min_arms: int = 1
    max_arms: int = 1

    def available_for(self, robot: RobotSpec) -> bool:
        if not self.min_arms <= len(robot.arms) <= self.max_arms:
            return False
        return self.goal == "stack" or robot.place_zone is not None

    def criteria(self, robot: RobotSpec) -> dict[str, Any]:
        out = asdict(self) | {"cube_half_size": robot.cube_half_size}
        if robot.place_zone is not None and self.goal in ("zone", "container"):
            (zx, zy), zh = robot.place_zone
            out |= {"zone_center": [zx, zy], "zone_half_width": zh}
        if self.goal == "container":
            out["container_height"] = container_height(robot)
        if self.goal == "stack":
            out["stack_xy_tolerance"] = self.stack_xy_tolerance_cubes * robot.cube_half_size
        return out


TASKS: dict[str, TaskSpec] = {
    t.id: t
    for t in (
        TaskSpec(
            id="pick_place_red",
            title="Place the red cube in the green zone",
            description="Pick up the red cube and set it down inside the green square. Release it there.",
            scene="pick_place",
            goal="zone",
            object="cube_0",
        ),
        TaskSpec(
            id="place_in_box",
            title="Put the red cube in the box",
            description="Pick up the red cube and drop or place it inside the open box. Release it there.",
            scene="container",
            goal="container",
            object="cube_0",
        ),
        TaskSpec(
            id="stack_blue_on_red",
            title="Stack the blue cube on the red cube",
            description="Pick up the blue cube and set it down on top of the red cube. Release it there.",
            scene="cubes",
            goal="stack",
            object="cube_1",
            base_object="cube_0",
            time_limit_s=150.0,
        ),
        TaskSpec(
            id="handover_red",
            title="Hand the red cube across and place it",
            description="Pick up the red cube with one arm, hand it to the other arm, and set it down in the green square.",
            scene="pick_place",
            goal="zone",
            object="cube_0",
            time_limit_s=180.0,
            require_all_arms=True,
            min_arms=2,
            max_arms=8,
        ),
    )
}


class _Body:
    """A free-floating object: position, linear speed and its geoms."""

    def __init__(self, m: mujoco.MjModel, name: str):
        self.id = int(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name))
        if self.id < 0:
            raise ValueError(f"object {name} not in scene")
        self.dof = int(m.jnt_dofadr[int(m.body_jntadr[self.id])])  # free joint: linear velocity first
        self.geoms = {g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == self.id}

    def pos(self, d: mujoco.MjData) -> np.ndarray:
        return np.asarray(d.xpos[self.id])

    def speed(self, d: mujoco.MjData) -> float:
        return float(np.linalg.norm(d.qvel[self.dof : self.dof + 3]))


class TaskMonitor:
    def __init__(self, spec: TaskSpec, rt: Runtime):
        robot = rt.robot
        if not spec.available_for(robot):
            raise ValueError(f"task {spec.id} not available for {robot.id}")
        m = rt.adapter.model
        self.spec = spec
        self.robot = robot
        self.h = robot.cube_half_size
        if spec.goal in ("zone", "container"):
            assert robot.place_zone is not None
            (zx, zy), self.zone_h = robot.place_zone
            self.zone_c = np.array([zx, zy])
        self.box_height = container_height(robot) if spec.goal == "container" else 0.0
        self.obj = _Body(m, spec.object)
        self.base = _Body(m, spec.base_object) if spec.base_object else None
        objects = set(rt.adapter.object_ids)
        self.robot_geoms = {
            g for g in range(m.ngeom) if int(m.geom_bodyid[g]) not in objects and int(m.geom_bodyid[g]) != 0
        }
        self.arm_geoms = {
            arm: {g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in bodies}
            for arm, bodies in rt.adapter.arm_bodies.items()
        }
        self.arms_contacted: set[str] = set()
        self.t0 = float(rt.adapter.data.time)
        self.status: TaskStatus = "running"
        self.end_reason: str | None = None
        self.dwell = 0.0
        self.checks: dict[str, bool] = {k: False for k in self._check_names()}
        self.episode_id: str | None = None
        self.seed: int | None = rt.scene_seed  # None = the scene's default layout
        self.last_elapsed = 0.0
        self.max_lift = 0.0  # [m] highest the cube's bottom has been above its resting height

    def _check_names(self) -> list[str]:
        g = self.spec.goal
        names = {"zone": ["in_zone"], "container": ["in_container"], "stack": ["aligned", "on_top"]}[g]
        names += ["resting", "released"]
        if g in ("zone", "container"):
            names.append("lifted")
        if self.spec.require_all_arms:
            names.append("all_arms")
        return names

    def elapsed(self, rt: Runtime) -> float:
        """Sim time since task start [s]."""
        return float(rt.adapter.data.time) - self.t0

    def finish(self, status: TaskStatus, reason: str) -> None:
        if self.status == "running":
            self.status = status
            self.end_reason = reason

    def _robot_contacts(self, d: mujoco.MjData, geoms: set[int]) -> bool:
        """True if any robot geom touches `geoms`; also records which arms touched the main object."""
        touching = False
        for k in range(d.ncon):
            c = d.contact[k]
            g1, g2 = int(c.geom1), int(c.geom2)
            other = g2 if g1 in geoms else g1 if g2 in geoms else None
            if other is None or other not in self.robot_geoms:
                continue
            touching = True
            if (g1 in self.obj.geoms) or (g2 in self.obj.geoms):
                for arm, ag in self.arm_geoms.items():
                    if other in ag:
                        self.arms_contacted.add(arm)
        return touching

    def update(self, rt: Runtime) -> None:
        """Evaluate once per control tick (after the physics step)."""
        if self.status != "running":
            return
        self.last_elapsed = self.elapsed(rt)
        d = rt.adapter.data
        s = self.spec
        p = self.obj.pos(d)
        watched = self.obj.geoms | (self.base.geoms if self.base else set())
        released = not self._robot_contacts(d, watched)
        checks: dict[str, bool] = {}
        if s.goal == "zone":
            checks["in_zone"] = bool(np.all(np.abs(p[:2] - self.zone_c) <= self.zone_h))
            checks["resting"] = abs(float(p[2]) - self.h) < s.rest_tolerance and self.obj.speed(d) < s.rest_speed
        elif s.goal == "container":
            checks["in_container"] = (
                bool(np.all(np.abs(p[:2] - self.zone_c) <= self.zone_h)) and float(p[2]) < self.box_height
            )
            checks["resting"] = abs(float(p[2]) - self.h) < s.rest_tolerance and self.obj.speed(d) < s.rest_speed
        else:
            assert self.base is not None
            b = self.base.pos(d)
            checks["aligned"] = float(np.linalg.norm(p[:2] - b[:2])) <= s.stack_xy_tolerance_cubes * self.h
            checks["on_top"] = abs(float(p[2] - b[2]) - 2.0 * self.h) < s.rest_tolerance
            checks["resting"] = (
                abs(float(b[2]) - self.h) < s.rest_tolerance
                and self.obj.speed(d) < s.rest_speed
                and self.base.speed(d) < s.rest_speed
            )
        checks["released"] = released
        if s.goal in ("zone", "container"):
            self.max_lift = max(self.max_lift, float(p[2]) - self.h)
            checks["lifted"] = self.max_lift >= s.lift_cube_widths * 2.0 * self.h
        if s.require_all_arms:
            checks["all_arms"] = self.arms_contacted >= set(self.arm_geoms)
        self.checks = checks
        self.dwell = self.dwell + rt.control_dt if all(checks.values()) else 0.0
        if self.dwell >= s.dwell_s - 1e-9:
            self.finish("success", "task_success")
        elif self.last_elapsed >= s.time_limit_s:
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
            "seed": self.seed,
            "max_lift": self.max_lift,
        }
