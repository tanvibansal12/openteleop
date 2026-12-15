"""Collision checking for commanded configurations (robot links vs world and vs each other).

Uses MuJoCo's own collision pipeline (`mj_fwdPosition`) on a private MjData, so the geometry is
exactly the simulator's collision geometry. Ignored by design:
  * contacts with free objects (grasping is the point of the robot);
  * contacts inside one end effector (fingers / jaws touching or overlapping by design);
  * body pairs already in contact at the home configuration (structural, e.g. a base on a mount).
MuJoCo already excludes parent-child body pairs.

A configuration "collides" when a remaining contact penetrates deeper than its tolerance:
  * robot vs environment (world body: floor, box walls): `env_tolerance` (default 5 mm). Grasping
    an object lying on a surface grazes that surface: scripted SO-101 tabletop grasps reach 2.1 mm
    (measured over 7260 IK goals), so a 1 mm rule would forbid them. Driving a link *through* the
    surface is what this blocks.
  * robot vs robot (self or arm-vs-arm): `self_tolerance` (default 1 mm).
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np
from numpy.typing import NDArray


@dataclass(frozen=True)
class Collision:
    body_a: str
    body_b: str
    depth: float  # [m] penetration (positive)
    kind: str  # "environment" | "self"

    def describe(self) -> str:
        return f"{self.body_a} <-> {self.body_b} ({self.depth * 1000:.1f} mm, {self.kind})"


class CollisionChecker:
    def __init__(
        self,
        model: mujoco.MjModel,
        robot_bodies: set[int],
        ee_subtrees: list[set[int]],
        object_bodies: set[int],
        home_qpos: NDArray[np.float64],
        env_tolerance: float = 0.005,
        self_tolerance: float = 0.001,
    ):
        self.m = model
        self.d = mujoco.MjData(model)
        self.robot = robot_bodies
        self.objects = object_bodies
        self.ee_subtrees = ee_subtrees
        self.env_tolerance = env_tolerance
        self.self_tolerance = self_tolerance
        # Body pairs (other than objects / gripper internals) already touching at home are structural.
        self.structural: set[tuple[int, int]] = set()
        self.structural = {(a, b) for a, b, _ in self._contacts(home_qpos) if self._relevant(a, b)}

    def _name(self, b: int) -> str:
        return mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY, b) or ("world" if b == 0 else f"body{b}")

    def _relevant(self, a: int, b: int) -> bool:
        if a in self.objects or b in self.objects:
            return False
        if a not in self.robot and b not in self.robot:
            return False  # world-world (e.g. box walls on the floor)
        if any(a in s and b in s for s in self.ee_subtrees):
            return False  # inside one gripper
        return (min(a, b), max(a, b)) not in self.structural

    def _contacts(self, qpos: NDArray[np.float64]) -> list[tuple[int, int, float]]:
        """All contacts at `qpos` as (body_lo, body_hi, signed distance [m])."""
        d = self.d
        d.qpos[:] = qpos
        mujoco.mj_fwdPosition(self.m, d)
        out = []
        for c in d.contact[: d.ncon]:
            a, b = int(self.m.geom_bodyid[c.geom1]), int(self.m.geom_bodyid[c.geom2])
            out.append((min(a, b), max(a, b), float(c.dist)))
        return out

    def _relevant_contacts(self, qpos: NDArray[np.float64]) -> list[tuple[int, int, float]]:
        return [x for x in self._contacts(qpos) if self._relevant(x[0], x[1])]

    def _excess(self, a: int, b: int, dist: float) -> float:
        """Penetration beyond the tolerance for this pair kind [m] (<= 0: acceptable)."""
        env = a not in self.robot or b not in self.robot
        return -dist - (self.env_tolerance if env else self.self_tolerance)

    def check(self, qpos: NDArray[np.float64]) -> list[Collision]:
        """Contacts penetrating beyond their tolerance at this full configuration, deepest first."""
        hits = []
        for a, b, dist in self._relevant_contacts(qpos):
            if self._excess(a, b, dist) > 0:
                kind = "environment" if (a not in self.robot or b not in self.robot) else "self"
                hits.append(Collision(self._name(a), self._name(b), -dist, kind))
        return sorted(hits, key=lambda c: -c.depth)

    def excess(self, qpos: NDArray[np.float64]) -> float:
        """Largest penetration beyond tolerance [m] (0 if none): the quantity motion may not increase."""
        return max((max(0.0, self._excess(a, b, d)) for a, b, d in self._relevant_contacts(qpos)), default=0.0)
