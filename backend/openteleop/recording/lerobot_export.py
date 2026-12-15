"""Convert recorded episodes to a LeRobot dataset (format v3.0, written by LeRobot itself).

Mapping (one LeRobot frame per `stride` control ticks):

  observation.state              [obs_q (arm joints, all arms), obs_gripper_q (raw gripper joints)]
  action                         [action_q (joint setpoints after velocity limiting), action_gripper]
  observation.environment_state  [object_pos (n_obj, 3), object_quat (n_obj, 4)] flattened (sim only)
  openteleop.autonomous          (1,) int64: 1 where the planner (waypoint trajectory), not a person,
                                 was commanding; episodes with any such frame are excluded unless
                                 `autonomous="include"` / `"only"` (default: human demonstrations only)
  observation.images.<camera>    (H, W, 3) uint8 RGB, rendered from the recorded qpos of that frame
                                 (pixel-identical to a live render at that tick; see
                                 openteleop.simulation.cameras). Default: the robot's cameras.

Units are the simulator's: rad / m for joints, raw MuJoCo gripper joint positions in the state,
normalised gripper opening in [0, 1] (0 = closed) in the action. They are NOT LeRobot's
real-robot conventions (SO-101: calibrated degrees, gripper 0..100); converting them needs a
validated calibration and is deliberately not attempted here. `meta/openteleop.json` records
the units, the source episodes and this caveat next to the dataset.

`episode_frames` is pure numpy (always tested). Writing needs the optional `lerobot` package
(`pip install -e "backend[lerobot]"`), imported only when writing.

CLI:  python -m openteleop.recording.lerobot_export --robot so101 --out ./lerobot_so101
"""

from __future__ import annotations

import argparse
import json
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray

from openteleop.recording.episode import AUTONOMOUS_SOURCES, Episode, EpisodeStore
from openteleop.robots.registry import get_robot
from openteleop.simulation.cameras import CameraRenderer
from openteleop.simulation.scene import build_scene

OutcomeFilter = Literal["success", "failure", "unlabeled", "any"]
AutonomousFilter = Literal["exclude", "include", "only"]

DISCLAIMER = (
    "Simulated OpenTeleop demonstrations in simulator units (rad, m, normalised gripper), with "
    "synthetic MuJoCo-rendered images. Not LeRobot real-robot units and not validated for "
    "training policies that run on hardware."
)
IMAGE_CHUNK = 128  # frames rendered per batch: bounds memory for long episodes


@dataclass
class Frames:
    features: dict[str, dict[str, Any]]  # LeRobot feature spec (no default features)
    columns: dict[str, NDArray[Any]]  # feature -> (n_frames, dim): float32, or int64 flags
    task: str
    fps: int

    def __len__(self) -> int:
        return len(next(iter(self.columns.values())))


def _fps_stride(control_dt: float, fps: int) -> int:
    rate = 1.0 / control_dt
    stride = rate / fps if fps > 0 else 0.0
    if abs(stride - round(stride)) > 1e-9 or round(stride) < 1:
        raise ValueError(f"fps must divide the control rate ({rate:g} Hz): got {fps}")
    return round(stride)


def task_text(meta: dict[str, Any]) -> str:
    """Natural-language task for LeRobot: the task description, else the operator's label."""
    for k in ("task_description", "task"):
        v = meta.get(k)
        if isinstance(v, str) and v.strip():
            return v.strip()
    return f"teleoperate {meta.get('robot_id', 'robot')} in scene {meta.get('scene', '?')}"


def episode_frames(ep: Episode, fps: int, environment_state: bool = True) -> Frames:
    """Episode -> LeRobot feature spec and per-frame columns (float32), downsampled to `fps`."""
    m, a = ep.meta, ep.arrays
    control_dt = float(m["control_dt"])
    stride = _fps_stride(control_dt, fps)
    t = a["t"]
    if len(t) < 2 or not np.allclose(np.diff(t), control_dt, rtol=0, atol=1e-9):
        raise ValueError(f"episode {ep.id}: samples are not uniform at control_dt = {control_dt}")
    idx = np.arange(0, len(t), stride)
    arms: list[str] = list(m["arms"])
    joints: list[str] = list(m["arm_joints"])
    grip_joints: list[str] = list(m["gripper_joints"])
    objects: list[str] = list(m["objects"])

    state = np.hstack([a["obs_q"], a["obs_gripper_q"]])[idx]
    action = np.hstack([a["action_q"], a["action_gripper"]])[idx]
    state_names = [f"{j}.pos" for j in joints] + [f"{j}.pos" for j in grip_joints]
    action_names = [f"{j}.pos" for j in joints] + [f"{arm}.gripper_opening" for arm in arms]
    features: dict[str, dict[str, Any]] = {
        "observation.state": {"dtype": "float32", "shape": (len(state_names),), "names": state_names},
        "action": {"dtype": "float32", "shape": (len(action_names),), "names": action_names},
    }
    columns: dict[str, NDArray[Any]] = {
        "observation.state": state.astype(np.float32),
        "action": action.astype(np.float32),
    }
    if environment_state and objects:
        n = len(objects)
        env = np.hstack([a["object_pos"].reshape(-1, 3 * n), a["object_quat"].reshape(-1, 4 * n)])[idx]
        env_names = [f"{o}.{c}" for o in objects for c in ("x", "y", "z")]
        env_names += [f"{o}.q{c}" for o in objects for c in ("w", "x", "y", "z")]
        features["observation.environment_state"] = {"dtype": "float32", "shape": (len(env_names),), "names": env_names}
        columns["observation.environment_state"] = env.astype(np.float32)
    for k, v in columns.items():
        if not np.all(np.isfinite(v)):
            raise ValueError(f"episode {ep.id}: non-finite values in {k}")
    features["openteleop.autonomous"] = {"dtype": "int64", "shape": (1,), "names": ["autonomous"]}
    columns["openteleop.autonomous"] = ep.autonomous_mask()[idx].astype(np.int64).reshape(-1, 1)
    return Frames(features, columns, task_text(m), fps)


def image_features(cameras: list[str], size: tuple[int, int], video: bool) -> dict[str, dict[str, Any]]:
    w, h = size
    return {
        f"observation.images.{c}": {
            "dtype": "video" if video else "image",
            "shape": (h, w, 3),
            "names": ["height", "width", "channels"],
        }
        for c in cameras
    }


def select_episodes(
    store: EpisodeStore,
    robot_id: str,
    outcome: OutcomeFilter,
    ids: list[str] | None,
    autonomous: AutonomousFilter = "exclude",
) -> list[str]:
    """Episode ids for one robot (a LeRobot dataset has one feature layout), oldest first.
    autonomous: "exclude" = only episodes no planner ever commanded (human demonstrations),
    "include" = any, "only" = episodes with planner-commanded frames."""
    rows = store.list()
    if ids:
        known = {r["id"]: r for r in rows}
        missing = [i for i in ids if i not in known]
        if missing:
            raise KeyError(f"unknown episodes: {missing}")
        rows = [known[i] for i in ids]

    def auto_ok(r: dict[str, Any]) -> bool:
        return autonomous == "include" or bool(r["autonomous"]) == (autonomous == "only")

    out = [
        r for r in rows if r["robot_id"] == robot_id and (outcome == "any" or r["outcome"] == outcome) and auto_ok(r)
    ]
    if ids and len(out) != len(ids):
        bad = sorted(set(ids) - {r["id"] for r in out})
        raise ValueError(f"episodes not matching robot={robot_id} outcome={outcome} autonomous={autonomous}: {bad}")
    return sorted(r["id"] for r in out)


def export_lerobot(
    store: EpisodeStore,
    out: Path,
    robot_id: str,
    *,
    repo_id: str | None = None,
    fps: int = 100,
    outcome: OutcomeFilter = "success",
    autonomous: AutonomousFilter = "exclude",
    episode_ids: list[str] | None = None,
    environment_state: bool = True,
    cameras: list[str] | None = None,
    image_size: tuple[int, int] | None = None,
    video: bool = False,
) -> dict[str, Any]:
    """Write a LeRobot dataset to `out` (must not exist). Returns a summary.

    cameras: None = the robot's registry cameras, [] = no images. image_size: (width, height).
    video: store images as video (needs LeRobot's video encoder) instead of PNG frames.
    """
    try:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError as e:  # pragma: no cover - depends on the optional extra
        raise RuntimeError('LeRobot export needs the optional dependency: pip install -e "backend[lerobot]"') from e
    if out.exists():
        raise FileExistsError(f"{out} already exists")
    ids = select_episodes(store, robot_id, outcome, episode_ids, autonomous)
    if not ids:
        raise ValueError(f"no episodes for robot={robot_id} outcome={outcome} autonomous={autonomous}")
    episodes = [store.load(i) for i in ids]
    frames = [episode_frames(ep, fps, environment_state) for ep in episodes]
    features = frames[0].features
    for ep, fr in zip(episodes, frames):
        if fr.features != features:
            raise ValueError(f"episode {ep.id} has a different layout (joints/objects) from {episodes[0].id}")
    robot = get_robot(robot_id)
    cams = list(robot.cameras) if cameras is None else list(cameras)
    size = image_size or robot.camera_resolution
    features = features | image_features(cams, size, video)
    renderers: dict[str, CameraRenderer] = {}
    if cams:
        for scene in sorted({ep.meta["scene"] for ep in episodes}):
            r = renderers[scene] = CameraRenderer(build_scene(robot, scene).model)
            missing = [c for c in cams if c not in r.cameras]
            if missing:
                for rr in renderers.values():
                    rr.close()
                raise ValueError(f"unknown camera(s) {missing} for {robot_id}/{scene}; available: {r.cameras}")
    stride = _fps_stride(float(episodes[0].meta["control_dt"]), fps)
    ds = LeRobotDataset.create(
        repo_id=repo_id or f"local/openteleop_{robot_id}",
        fps=fps,
        features={k: dict(v) for k, v in features.items()},
        root=out,
        robot_type=f"openteleop_sim_{robot_id}",
        use_videos=video,
    )
    try:
        for ep, fr in zip(episodes, frames):
            qpos = ep.arrays["qpos"][np.arange(0, len(ep.arrays["t"]), stride)]
            if cams and qpos.shape[1] != renderers[ep.meta["scene"]].model.nq:
                raise ValueError(f"episode {ep.id} does not match the current model (nq differs)")
            for start in range(0, len(fr), IMAGE_CHUNK):
                stop = min(start + IMAGE_CHUNK, len(fr))
                images = {c: renderers[ep.meta["scene"]].render(qpos[start:stop], c, size[0], size[1]) for c in cams}
                for i in range(start, stop):
                    frame: dict[str, Any] = {k: v[i] for k, v in fr.columns.items()}
                    frame |= {f"observation.images.{c}": images[c][i - start] for c in cams}
                    ds.add_frame(frame | {"task": fr.task})
            ds.save_episode()
        ds.finalize()
    finally:
        for r in renderers.values():
            r.close()
    summary: dict[str, Any] = {
        "source": "openteleop",
        "robot_id": robot_id,
        "fps": fps,
        "control_rate_hz": round(1.0 / float(episodes[0].meta["control_dt"]), 6),
        "outcome_filter": outcome,
        "autonomous_filter": autonomous,
        "autonomous_sources": sorted(AUTONOMOUS_SOURCES),
        "episodes": [
            {
                "index": i,
                "openteleop_id": ep.id,
                "outcome": ep.meta["outcome"],
                "frames": len(fr),
                "task": fr.task,
                "input_sources": [s for s in ep.meta.get("input_sources", []) if s != "none"],
                "autonomous_frames": int(fr.columns["openteleop.autonomous"].sum()),
            }
            for i, (ep, fr) in enumerate(zip(episodes, frames))
        ],
        "total_frames": sum(len(f) for f in frames),
        "cameras": cams,
        "image_size": {"width": size[0], "height": size[1]} if cams else None,
        "images": "synthetic MuJoCo renders of the recorded state (not real camera images)" if cams else None,
        "units": {
            "joints": "rad (revolute) | m (prismatic), simulator joint zero",
            "gripper_state": "raw MuJoCo gripper joint position (rad or m)",
            "gripper_action": "normalised opening in [0, 1], 0 = closed",
            "environment_state": "object positions [m] then quaternions (w,x,y,z), world frame, +Z up",
        },
        "simulated": True,
        "mujoco_version": episodes[0].meta.get("mujoco_version"),
        "disclaimer": DISCLAIMER,
    }
    (out / "meta" / "openteleop.json").write_text(json.dumps(summary, indent=1))
    return summary


def main(argv: list[str] | None = None) -> int:
    from openteleop.robots.registry import REPO_ROOT

    default_dir = Path(os.environ.get("OPENTELEOP_DATA_DIR", REPO_ROOT / "data" / "episodes"))  # as the server
    p = argparse.ArgumentParser(description="Export OpenTeleop episodes as a LeRobot dataset (v3.0).")
    p.add_argument("--robot", required=True, help="robot id (one robot per dataset), e.g. so101")
    p.add_argument("--out", required=True, type=Path, help="output directory (must not exist)")
    p.add_argument("--repo-id", default=None, help="LeRobot repo id (default local/openteleop_<robot>)")
    p.add_argument("--fps", type=int, default=100, help="must divide the 100 Hz control rate (100, 50, 25, 20, 10...)")
    p.add_argument("--outcome", choices=["success", "failure", "unlabeled", "any"], default="success")
    p.add_argument(
        "--autonomous",
        choices=["exclude", "include", "only"],
        default="exclude",
        help="episodes the planner (waypoint trajectory) drove: exclude (default, human demos only), include, only",
    )
    p.add_argument("--episodes", nargs="*", default=None, help="explicit episode ids (default: all matching)")
    p.add_argument("--no-environment-state", action="store_true", help="omit object poses")
    p.add_argument("--cameras", nargs="*", default=None, help="camera names (default: the robot's; none: --cameras)")
    p.add_argument("--image-size", nargs=2, type=int, metavar=("W", "H"), default=None, help="image size in px")
    p.add_argument("--video", action="store_true", help="store images as video instead of PNG frames")
    p.add_argument("--data-dir", type=Path, default=default_dir, help=f"episode store (default {default_dir})")
    args = p.parse_args(argv)
    s = export_lerobot(
        EpisodeStore(args.data_dir),
        args.out,
        args.robot,
        repo_id=args.repo_id,
        fps=args.fps,
        outcome=args.outcome,
        autonomous=args.autonomous,
        episode_ids=args.episodes,
        environment_state=not args.no_environment_state,
        cameras=args.cameras,
        image_size=tuple(args.image_size) if args.image_size else None,
        video=args.video,
    )
    secs = s["total_frames"] / s["fps"]
    cams = ", ".join(s["cameras"]) or "none"
    print(
        f"wrote {len(s['episodes'])} episodes, {s['total_frames']} frames ({secs:.1f} s), cameras: {cams} -> {args.out}"
    )
    print(DISCLAIMER)
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
