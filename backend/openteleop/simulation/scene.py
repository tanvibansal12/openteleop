"""Compose a simulation scene from a vendored robot MJCF without modifying it.

Uses `mujoco.MjSpec` to add: a ground plane (the work surface, z = 0),
the robot's extra sites (e.g. a TCP) and cameras, and free-floating graspable cubes. Initial
state is deterministic for a given (robot, scene, seed).
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from openteleop.robots.registry import CameraSpec, RobotSpec

SCENES = {
    "empty": "Robot only, on a ground plane.",
    "cubes": "Three graspable cubes in front of the robot.",
    "pick_place": "Three graspable cubes and a marked target zone.",
    "container": "Three graspable cubes and an open-topped box at the target zone.",
}

CONTAINER_WALL = 0.004  # [m] wall thickness
CONTAINER_HEIGHT_CUBES = 1.2  # wall height in cube widths


def container_height(robot: RobotSpec) -> float:
    return CONTAINER_HEIGHT_CUBES * 2.0 * robot.cube_half_size


CUBE_COLORS = ((0.85, 0.25, 0.2, 1.0), (0.2, 0.55, 0.85, 1.0), (0.95, 0.75, 0.2, 1.0))


def lookat_quat(
    pos: tuple[float, float, float],
    target: tuple[float, float, float],
    up: tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> list[float]:
    """Camera orientation (w,x,y,z) looking from pos at target, `up` as the image's up direction.

    MuJoCo cameras look along their local -z with +y up: x = forward x up, y = x x forward.
    All vectors are in the camera's parent frame.
    """
    f = np.subtract(target, pos).astype(float)
    f /= np.linalg.norm(f)
    x = np.cross(f, np.asarray(up, dtype=float))
    if np.linalg.norm(x) < 1e-9:
        raise ValueError("camera forward direction is parallel to `up`: choose another up")
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    mat = np.column_stack([x, y, -f]).ravel()
    q = np.empty(4)
    mujoco.mju_mat2Quat(q, mat)
    return q.tolist()


def _add_camera(spec: mujoco.MjSpec, robot: RobotSpec, c: CameraSpec) -> None:
    body = spec.worldbody if c.body == "world" else spec.body(c.body)
    if body is None:
        raise ValueError(f"{robot.id}: body '{c.body}' for camera '{c.name}' not found")
    if c.lookat is not None:
        quat = lookat_quat(c.pos, c.lookat, c.up)
    else:
        quat = list(c.quat)
    body.add_camera(name=c.name, pos=list(c.pos), quat=quat, fovy=c.fovy)


def load_robot_spec(robot: RobotSpec) -> mujoco.MjSpec:
    """The robot's vendored MJCF, or one prefixed copy of it per mount."""
    if not robot.mounts:
        return mujoco.MjSpec.from_file(str(robot.mjcf))
    spec = mujoco.MjSpec()
    first = mujoco.MjSpec.from_file(str(robot.mjcf))
    # attach() keeps the parent's physics options, so take the arm file's own (e.g. its
    # implicitfast integrator, which its stiff PD actuators are tuned for) and angle units.
    spec.option.integrator = first.option.integrator
    spec.option.timestep = first.option.timestep
    spec.option.cone = first.option.cone
    spec.option.impratio = first.option.impratio
    spec.compiler.degree = first.compiler.degree
    for m in robot.mounts:
        child = mujoco.MjSpec.from_file(str(robot.mjcf))
        root = child.body(m.body)
        if root is None:
            raise ValueError(f"{robot.id}: mount body '{m.body}' not in {robot.mjcf.name}")
        frame = spec.worldbody.add_frame(pos=list(m.pos), quat=list(m.quat))
        frame.attach_body(root, m.prefix, "")
        for old, new in m.cameras:
            cam = spec.camera(old)
            if cam is None:
                raise ValueError(f"{robot.id}: camera '{old}' not in mount '{m.prefix}'")
            cam.name = new
    return spec


@dataclass(frozen=True)
class BuiltScene:
    model: mujoco.MjModel
    object_bodies: tuple[str, ...]


def build_scene(robot: RobotSpec, scene: str = "cubes", seed: int = 0) -> BuiltScene:
    if scene not in SCENES:
        raise KeyError(f"unknown scene '{scene}'; known: {sorted(SCENES)}")
    if not robot.mjcf.exists():
        raise FileNotFoundError(f"{robot.mjcf} missing - run scripts/fetch_assets.sh")

    spec = load_robot_spec(robot)
    world = spec.worldbody

    for s in robot.extra_sites:
        body = spec.body(s.body)
        if body is None:
            raise ValueError(f"{robot.id}: body '{s.body}' for site '{s.name}' not found")
        body.add_site(name=s.name, pos=list(s.pos), quat=list(s.quat), group=3)

    for c in robot.extra_cameras:
        _add_camera(spec, robot, c)

    # Lighting for rendered observations. Vendored robot files carry no lights (Menagerie keeps
    # them in scene.xml, which we do not load), leaving only the dim headlight. Directional key
    # light from above-front plus a weaker fill from the side; shadows from the key only.
    world.add_light(
        name="key",
        pos=[0.3, -0.6, 2.0],
        dir=[-0.15, 0.3, -1.0],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
        diffuse=[0.75, 0.75, 0.75],
        specular=[0.2, 0.2, 0.2],
        castshadow=True,
    )
    world.add_light(
        name="fill",
        pos=[-1.0, 0.8, 1.5],
        dir=[0.6, -0.5, -0.6],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
        diffuse=[0.35, 0.35, 0.35],
        specular=[0.0, 0.0, 0.0],
        castshadow=False,
    )
    spec.visual.headlight.ambient = [0.25, 0.25, 0.25]
    spec.visual.headlight.diffuse = [0.3, 0.3, 0.3]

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

    if scene == "container":
        if robot.place_zone is None:
            raise ValueError(f"{robot.id} defines no place_zone")
        (zx, zy), zh = robot.place_zone
        t, hh = CONTAINER_WALL, container_height(robot) / 2.0
        # Four static walls around the zone; the work surface is the box floor. Inner half-width = zh.
        walls = (
            ((zx + zh + t, zy, hh), (t, zh + 2 * t, hh)),
            ((zx - zh - t, zy, hh), (t, zh + 2 * t, hh)),
            ((zx, zy + zh + t, hh), (zh, t, hh)),
            ((zx, zy - zh - t, hh), (zh, t, hh)),
        )
        for i, (pos, size) in enumerate(walls):
            world.add_geom(
                name=f"container_wall_{i}",
                type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=list(pos),
                size=list(size),
                rgba=[0.45, 0.47, 0.5, 1.0],
                friction=[0.8, 0.005, 0.0001],
            )

    if scene in ("cubes", "pick_place", "container"):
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
