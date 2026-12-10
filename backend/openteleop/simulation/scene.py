"""Compose a simulation scene from a vendored robot MJCF without modifying it.

Uses `mujoco.MjSpec` to add: a ground plane (the work surface, z = 0),
the robot's extra sites (e.g. a TCP), and free-floating graspable cubes. Initial
state is deterministic for a given (robot, scene, seed).
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from openteleop.robots.registry import RobotSpec

SCENES = {
    "empty": "Robot only, on a ground plane.",
    "cubes": "Three graspable cubes in front of the robot.",
    "pick_place": "Three graspable cubes and a marked target zone.",
}

CUBE_COLORS = ((0.85, 0.25, 0.2, 1.0), (0.2, 0.55, 0.85, 1.0), (0.95, 0.75, 0.2, 1.0))


@dataclass(frozen=True)
class BuiltScene:
    model: mujoco.MjModel
    object_bodies: tuple[str, ...]


def build_scene(robot: RobotSpec, scene: str = "cubes", seed: int = 0) -> BuiltScene:
    if scene not in SCENES:
        raise KeyError(f"unknown scene '{scene}'; known: {sorted(SCENES)}")
    if not robot.mjcf.exists():
        raise FileNotFoundError(f"{robot.mjcf} missing - run scripts/fetch_assets.sh")

    spec = mujoco.MjSpec.from_file(str(robot.mjcf))
    world = spec.worldbody

    for s in robot.extra_sites:
        body = spec.body(s.body)
        if body is None:
            raise ValueError(f"{robot.id}: body '{s.body}' for site '{s.name}' not found")
        body.add_site(name=s.name, pos=list(s.pos), quat=list(s.quat), group=3)

    if robot.gravity_compensation:
        for body in spec.bodies:
            if body.name != "world":
                body.gravcomp = 1.0  # set before objects are added: robot bodies only

    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0.0, 0.0, 0.05], rgba=[0.5, 0.5, 0.5, 1.0])

    objects: list[str] = []
    if scene == "pick_place":
        if robot.place_zone is None:
            raise ValueError(f"{robot.id} defines no place_zone")
        (zx, zy), zh = robot.place_zone
        # Visual-only marker (no collision): 1 mm thick, just above the floor.
        world.add_geom(
            name="place_zone",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[zx, zy, 0.0005],
            size=[zh, zh, 0.0005],
            rgba=[0.34, 0.67, 0.35, 0.45],
            contype=0,
            conaffinity=0,
            group=1,
        )

    if scene in ("cubes", "pick_place"):
        rng = np.random.default_rng(seed)
        (x0, x1), (y0, y1) = robot.object_region
        h = robot.cube_half_size
        ys = np.linspace(y0, y1, len(CUBE_COLORS))
        for i, rgba in enumerate(CUBE_COLORS):
            name = f"cube_{i}"
            x = float(rng.uniform(x0, x1))
            body = world.add_body(name=name, pos=[x, float(ys[i]), h])
            body.add_freejoint(name=f"{name}_free")
            body.add_geom(
                name=name,
                type=mujoco.mjtGeom.mjGEOM_BOX,
                size=[h, h, h],
                rgba=list(rgba),
                # ~ dense plastic (1000 kg/m^3 would be water); keeps cubes liftable by SO-101.
                density=500.0,
                friction=[1.0, 0.005, 0.0001],
                condim=4,
                solref=[0.01, 1.0],
            )
            objects.append(name)

    model = spec.compile()
    return BuiltScene(model=model, object_bodies=tuple(objects))
