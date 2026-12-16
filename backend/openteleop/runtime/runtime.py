"""Robot runtime: control intent -> validation -> IK -> velocity-limited setpoints -> adapter.

Synchronous and clock-free so it can be unit-tested deterministically; the async
server drives `tick()` at `control_dt` against the wall clock.

One flat joint vector covers all arms (registry order); IK, end effectors, targets and
grippers are per arm (`arm` id, default: the first arm).

Setpoint pipeline (arm joints):
    goal_q   - latest validated target (from joint UI or IK), clamped to limits
    cmd_q    - goal_q after per-joint velocity limiting at control rate
    ctrl     - cmd_q written to the position actuators each control tick
"""

from __future__ import annotations

import functools
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray

from openteleop.adapters.base import RobotAdapter
from openteleop.adapters.mujoco_sim import MujocoAdapter, subtree_bodies
from openteleop.control.trajectory import Plan, TrajectoryRun, Waypoint, merge_plans, plan_paths, plan_trajectory
from openteleop.kinematics.collision import Collision, CollisionChecker
from openteleop.kinematics.ik import IkResult, IkSolver
from openteleop.recording.episode import Episode
from openteleop.recording.playback import Playback, PlaybackMode
from openteleop.recording.recorder import Recorder
from openteleop.robots.registry import ArmSpec, RobotSpec, get_robot
from openteleop.safety.limits import CommandRejected, clamp_to_limits, clamp_to_workspace, rate_limit
from openteleop.tasks.tasks import TASKS, TaskMonitor

GRIPPER_MAX_RATE = 2.0  # [1/s] normalised opening per second
COLLISION_PATH_STEP = 0.05  # [rad|m] max joint change between collision-checked path samples


@dataclass
class IkReport:
    seq: int
    result: IkResult
    target_pos: NDArray[np.float64]
    target_quat: NDArray[np.float64] | None
    workspace_clamped: bool
    collision: Collision | None = None  # set when the move was refused (goal left unchanged)


class Runtime:
    def __init__(self, robot_id: str = "so101", scene: str = "cubes", control_dt: float = 0.01):
        self.control_dt = control_dt
        self.recorder: Recorder | None = None
        self.playback: Playback | None = None
        # Episodes ended by the runtime itself (reset, robot switch, length cap); drained by the server.
        self.finished: list[Episode] = []
        self.task: TaskMonitor | None = None
        # Physical arm when driving hardware; the MuJoCo adapter is then a kinematic twin that
        # mirrors the measured state and is never stepped.
        self.hw: RobotAdapter | None = None
        self.load(robot_id, scene)

    # ---- lifecycle ----------------------------------------------------------
    def load(self, robot_id: str, scene: str, hardware: RobotAdapter | None = None) -> None:
        """Load a robot. With `hardware`, drive that adapter (already constructed and gated)
        and keep MuJoCo as a kinematic twin of its measured state."""
        robot: RobotSpec = get_robot(robot_id)
        if hardware is not None:
            # The twin of a physical arm shows the arm only: simulated cubes would be fictional
            # objects next to a real robot.
            scene = "empty"
        self._cancel_trajectory("robot switched")
        self._end_task("failure", "robot_switch")
        self.task = None
        self._end_recording("robot_switch")
        self.playback = None
        self.close_hardware()
        self.robot = robot
        self.scene = scene
        self.adapter = MujocoAdapter(robot, scene)
        m = self.adapter.model
        n = round(self.control_dt / m.opt.timestep)
        if n < 1 or abs(n * m.opt.timestep - self.control_dt) > 1e-9:
            raise ValueError(f"control_dt {self.control_dt} not a multiple of timestep {m.opt.timestep}")
        self.substeps = n
        self.ik = {
            a.id: IkSolver(m, a.ee_site, a.joints, hold_axis=a.approach_axis, locked=a.ik_locked_joints)
            for a in robot.arms
        }
        self.collision = self._new_collision_checker()
        self.vmax = np.array(robot.max_joint_velocity)
        self.ws_lo = np.array(robot.workspace_min)
        self.ws_hi = np.array(robot.workspace_max)
        self.armed = False
        self.reset()
        if hardware is not None:
            if hardware.capabilities().robot_id != robot.id:
                raise ValueError(f"hardware adapter is for {hardware.capabilities().robot_id}, not {robot.id}")
            hardware.connect()
            self.hw = hardware
            self._hw_t0 = hardware.get_state().time
            self._sync_twin()
            # Start from where the arm actually is: never command a jump to the registry home.
            q = self.adapter.get_state().q
            self.goal_q, self.cmd_q = q.copy(), q.copy()
            self.gripper_goal = self.gripper_cmd = self._hw_openings()

    def _new_collision_checker(self) -> CollisionChecker:
        m = self.adapter.model
        home_qpos = self.adapter.data.qpos.copy()
        home_qpos[self.adapter.arm_qadr] = np.array(self.robot.home)
        return CollisionChecker(
            m,
            robot_bodies=set().union(*self.adapter.arm_bodies.values()),
            ee_subtrees=[subtree_bodies(m, int(m.site_bodyid[s])) for s in self.adapter.site_ids],
            object_bodies=set(self.adapter.object_ids),
            home_qpos=home_qpos,
        )

    @property
    def simulated(self) -> bool:
        return self.hw is None

    def close_hardware(self) -> None:
        """Disconnect the physical arm (LeRobot disables torque on disconnect)."""
        if getattr(self, "hw", None) is not None:
            assert self.hw is not None
            try:
                self.hw.disconnect()
            finally:
                self.hw = None

    def _hw_openings(self) -> NDArray[np.float64]:
        """Normalised gripper openings from the twin's mirrored gripper joints."""
        out = []
        q = self.adapter.data.qpos
        k = 0
        for a in self.robot.arms:
            if a.gripper is None:
                out.append(0.0)
                continue
            jq = float(q[self.adapter.grip_qadr[k]])
            k += len(a.gripper.joints)
            g = a.gripper
            out.append(float(np.clip((jq - g.ctrl_closed) / (g.ctrl_open - g.ctrl_closed), 0.0, 1.0)))
        return np.array(out)

    def _sync_twin(self) -> None:
        """Mirror the arm's measured state into the MuJoCo twin (kinematics only, no physics)."""
        assert self.hw is not None
        s = self.hw.get_state()
        a, m, d = self.adapter, self.adapter.model, self.adapter.data
        d.qpos[a.arm_qadr] = s.q
        d.qvel[a.arm_vadr] = s.qd
        d.qpos[a.grip_qadr] = s.gripper_q
        d.time = s.time - self._hw_t0
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        mujoco.mj_camlight(m, d)

    def _require_sim(self, what: str) -> None:
        if self.hw is not None:
            raise CommandRejected("not_on_hardware", f"{what} is only available in simulation")

    def reset(self, seed: int | None = None) -> None:
        """Reset to the deterministic initial state: default object layout, or the layout drawn
        from `seed` (recorded in episodes as scene_seed)."""
        if getattr(self, "hw", None) is not None:
            raise CommandRejected("not_on_hardware", "a physical arm cannot be reset; move it home under supervision")
        # A reset is a state discontinuity: it ends the episode so command replay stays valid.
        self._cancel_trajectory("reset")
        self.trajectory: TrajectoryRun | None = None
        self._end_task("failure", "reset")
        self.task = None
        self._end_recording("reset")
        self.playback = None
        self.adapter.reset(seed)
        self.scene_seed = seed
        home = np.array(self.robot.home)
        self.goal_q = home.copy()
        self.cmd_q = home.copy()
        self.gripper_goal = np.array([a.gripper_home for a in self.robot.arms])
        self.gripper_cmd = self.gripper_goal.copy()
        self.last_ik: dict[str, IkReport] = {}
        self.last_cmd_seq = -1
        self.last_source: str | None = None

    # ---- commands (all raise CommandRejected on invalid input) -------------
    def _require_armed(self) -> None:
        if self.playback is not None:
            raise CommandRejected("playback_active", "stop playback before commanding the robot")
        if not self.armed:
            raise CommandRejected("not_armed", "motion commands require the robot to be armed")

    def set_armed(self, armed: bool) -> None:
        if armed and self.playback is not None:
            raise CommandRejected("playback_active", "stop playback before arming")
        if armed != self.armed and self.recorder is not None:
            self.recorder.event("arm" if armed else "disarm", sim_time=self.adapter.data.time)
        if not armed:
            self._cancel_trajectory("disarmed")
        if armed and not self.armed:
            # Re-arm from the current measured state: never resume an old goal.
            q = self.adapter.get_state().q
            self.goal_q = q.copy()
            self.cmd_q = q.copy()
        self.armed = armed

    def stop(self) -> None:
        """Stop motion: disarm and hold the measured configuration."""
        if self.playback is not None:
            self.stop_playback()
            return
        self._cancel_trajectory("STOP")
        if self.recorder is not None:
            self.recorder.event("stop", sim_time=self.adapter.data.time)  # operator intervention
        self.armed = False
        q = self.adapter.get_state().q
        self.goal_q = q.copy()
        self.cmd_q = q.copy()
        self.gripper_goal = self.gripper_cmd.copy()
        self.adapter.stop()
        if self.hw is not None:
            self.hw.stop()

    def _motion_collision(self, goal: NDArray[np.float64]) -> Collision | None:
        """Collision along the straight joint-space path from the commanded setpoint to `goal`
        (sampled every COLLISION_PATH_STEP). A move is refused only if it makes things worse than
        where the robot is commanded now, so an arm already in contact can always back out."""
        q_full = self.adapter.data.qpos.copy()
        start = self.cmd_q.copy()
        q_full[self.adapter.arm_qadr] = start
        allowed = self.collision.excess(q_full) + 1e-4
        n = max(1, int(np.ceil(float(np.max(np.abs(goal - start))) / COLLISION_PATH_STEP)))
        for k in range(1, n + 1):
            q_full[self.adapter.arm_qadr] = start + (goal - start) * (k / n)
            if self.collision.excess(q_full) > allowed:
                hits = self.collision.check(q_full)
                return hits[0] if hits else None
        return None

    def joint_targets(self, seq: int, targets: dict[str, float], source: str | None = None) -> bool:
        self._require_armed()
        self._cancel_trajectory("operator input")
        self.last_source = source or "joint"
        unknown = set(targets) - set(self.robot.arm_joints)
        if unknown:
            raise CommandRejected("unknown_joint", f"unknown joint(s): {sorted(unknown)}")
        q = self.goal_q.copy()
        for i, name in enumerate(self.robot.arm_joints):
            if name in targets:
                q[i] = targets[name]
        c = clamp_to_limits(q, self.adapter.lower, self.adapter.upper)
        hit = self._motion_collision(c.value)
        if hit is not None:
            raise CommandRejected("collision", f"move refused: {hit.describe()}")
        self.goal_q = c.value
        self.last_cmd_seq = seq
        return c.clamped

    def _arm(self, arm: str | None) -> tuple[int, ArmSpec]:
        try:
            a = self.robot.arm(arm)
        except KeyError as e:
            raise CommandRejected("unknown_arm", str(e)) from e
        return self.robot.arms.index(a), a

    def cartesian_target(
        self,
        seq: int,
        pos: list[float],
        quat: list[float] | None,
        source: str | None = None,
        arm: str | None = None,
        approach_pitch: float | None = None,
    ) -> IkReport:
        """approach_pitch [rad] (position-only arms with an approach axis): gripper elevation,
        -pi/2 = pointing straight down. None holds the current pitch."""
        self._require_armed()
        self._cancel_trajectory("operator input")
        _, a = self._arm(arm)
        self.last_source = source or "cartesian"
        c = clamp_to_workspace(np.asarray(pos, float), self.ws_lo, self.ws_hi)
        q_target = None
        if quat is not None and a.ik_mode == "pose":
            q_target = np.asarray(quat, float)
        sl = self.adapter.arm_slices[a.id]
        ik = self.ik[a.id]
        ik.set_context(self.adapter.data.qpos)
        hold = None
        if approach_pitch is not None and a.approach_axis is not None and q_target is None:
            if not np.isfinite(approach_pitch):
                raise CommandRejected("non_finite", "approach_pitch is not finite")
            hold = float(np.sin(np.clip(approach_pitch, -np.pi / 2, np.pi / 2)))
        res = ik.solve(self.goal_q[sl], c.value, q_target, hold_value=hold)
        if res.status == "invalid":
            raise CommandRejected("ik_invalid", "IK rejected the target (non-finite or degenerate)")
        # Converged or best-effort (closest reachable) solution; unreachable is reported, never hidden.
        goal = self.goal_q.copy()
        goal[sl] = clamp_to_limits(res.q, self.adapter.lower[sl], self.adapter.upper[sl]).value
        hit = self._motion_collision(goal)
        if hit is None:
            self.goal_q = goal  # a colliding solution is reported and not applied
        self.last_cmd_seq = seq
        self.last_ik[a.id] = IkReport(seq, res, c.value, q_target, c.clamped, hit)
        return self.last_ik[a.id]

    def gripper(self, seq: int, opening: float, source: str | None = None, arm: str | None = None) -> None:
        self._require_armed()
        self._cancel_trajectory("operator input")
        i, a = self._arm(arm)
        self.last_source = source or "gripper"
        if a.gripper is None:
            raise CommandRejected("no_gripper", f"{self.robot.id}/{a.id} has no gripper")
        if not np.isfinite(opening):
            raise CommandRejected("non_finite", "gripper opening is not finite")
        self.gripper_goal[i] = float(np.clip(opening, 0.0, 1.0))
        self.last_cmd_seq = seq

    # ---- control loop -------------------------------------------------------
    # ---- trajectories -------------------------------------------------------
    def _cancel_trajectory(self, reason: str) -> None:
        tr = getattr(self, "trajectory", None)
        if tr is not None and tr.status == "running":
            tr.cancel(reason)
            if self.recorder is not None:
                self.recorder.event("trajectory_cancelled", {"reason": reason}, sim_time=self.adapter.data.time)

    def trajectory_planner(self, paths: list[tuple[str | None, list[Waypoint]]], speed: float) -> Callable[[], Plan]:
        """Snapshot everything a plan needs (call under the runtime lock) and return a function that
        validates and times the trajectory from the current commanded pose: one waypoint list per
        arm, all arms starting together. The function touches no live state (private IK / collision
        copies), so it can run on a worker thread."""
        self._require_armed()
        self._require_sim("trajectories")
        if not 1 <= len(paths) <= len(self.robot.arms):
            raise CommandRejected("trajectory_invalid", f"1..{len(self.robot.arms)} arm paths required")
        resolved = [(self._arm(arm), wps) for arm, wps in paths]
        ids = [a.id for (_, a), _ in resolved]
        if len(set(ids)) != len(ids):
            raise CommandRejected("trajectory_invalid", "each arm may have only one path")
        m = self.adapter.model
        qpos, qadr, goal = self.adapter.data.qpos.copy(), self.adapter.arm_qadr.copy(), self.goal_q.copy()
        planners = [
            functools.partial(
                plan_trajectory,
                arm=a.id,
                arm_index=i,
                ik=IkSolver(m, a.ee_site, a.joints, hold_axis=a.approach_axis, locked=a.ik_locked_joints),
                collision=self._new_collision_checker(),
                qpos_full=qpos,
                arm_qadr=qadr,
                arm_slice=self.adapter.arm_slices[a.id],
                goal_q=goal,
                lower=self.adapter.lower.copy(),
                upper=self.adapter.upper.copy(),
                vmax=self.vmax.copy(),
                ws_lo=self.ws_lo.copy(),
                ws_hi=self.ws_hi.copy(),
                pose_ik=a.ik_mode == "pose",
                pitch_axis=a.approach_axis,
                waypoints=list(wps),
                speed=speed,
                gripper_rate=GRIPPER_MAX_RATE,
                collision_step=COLLISION_PATH_STEP,
            )
            for (i, a), wps in resolved
        ]
        merge = functools.partial(
            merge_plans,
            collision=self._new_collision_checker(),
            qpos_full=qpos,
            arm_qadr=qadr,
            collision_step=COLLISION_PATH_STEP,
        )
        return functools.partial(plan_paths, planners, merge)

    def plan_paths(self, paths: list[tuple[str | None, list[Waypoint]]], speed: float) -> Plan:
        """Validate and time a trajectory for one or more arms (no motion). Raises CommandRejected."""
        return self.trajectory_planner(paths, speed)()

    def plan_trajectory(self, arm: str | None, waypoints: list[Waypoint], speed: float) -> Plan:
        """Single-arm convenience for plan_paths."""
        return self.plan_paths([(arm, waypoints)], speed)

    def run_trajectory(self, seq: int, plan: Plan) -> None:
        """Start executing a validated plan. Rejected if the robot's goal changed since planning."""
        self._require_armed()
        if not np.allclose(plan.q[0], self.goal_q, atol=1e-6):
            raise CommandRejected(
                "trajectory_stale", "the robot moved while the trajectory was being checked; run it again"
            )
        self._cancel_trajectory("replaced")
        self.trajectory = TrajectoryRun(plan)
        self.last_source = "trajectory"
        self.last_cmd_seq = seq
        if self.recorder is not None:
            self.recorder.event(
                "trajectory_start",
                {"waypoints": {a: len(w) for a, w in plan.arrivals.items()}},
                sim_time=self.adapter.data.time,
            )

    def cancel_trajectory(self) -> None:
        if self.trajectory is None or self.trajectory.status != "running":
            raise CommandRejected("no_trajectory", "no trajectory is running")
        self._cancel_trajectory("cancelled by operator")

    def tick(self) -> None:
        if self.playback is not None:
            self.playback.step()
            return
        dt = self.control_dt
        if self.trajectory is not None and self.trajectory.status == "running":
            self.trajectory.advance(dt, self.goal_q, self.gripper_goal)
        self.cmd_q = rate_limit(self.cmd_q, self.goal_q, self.vmax, dt)
        self.adapter.set_joint_targets(self.cmd_q)
        self.gripper_cmd = rate_limit(
            self.gripper_cmd, self.gripper_goal, np.full(len(self.gripper_cmd), GRIPPER_MAX_RATE), dt
        )
        if self.hw is not None:
            self.hw.set_joint_targets(self.cmd_q)
            self.hw.set_grippers(self.gripper_cmd)
            self._sync_twin()
        else:
            self.adapter.set_grippers(self.gripper_cmd)
            self.adapter.step(self.substeps)
        if self.recorder is not None:
            self.recorder.sample(self)
            if self.recorder.full(self):
                self._end_task("failure", "max_length")
                self._end_recording("max_length")
        if self.task is not None and self.task.status == "running":
            self.task.update(self)
            if self.task.status != "running":
                self._close_task_episode()

    # ---- tasks --------------------------------------------------------------
    def start_task(self, task_id: str, seed: int | None = None) -> str:
        """Load the task's scene (deterministic reset, optionally a seeded object layout) and
        start a recording labelled with it."""
        spec = TASKS.get(task_id)
        if spec is None:
            raise CommandRejected("unknown_task", f"unknown task '{task_id}'")
        if not spec.available_for(self.robot):
            raise CommandRejected("task_unavailable", f"{task_id} is not defined for {self.robot.id}")
        self._require_sim("tasks")
        if self.recorder is not None or self.playback is not None:
            raise CommandRejected("busy", "stop recording / playback before starting a task")
        self.load(self.robot.id, spec.scene)
        if seed is not None:
            self.reset(seed)
        monitor = TaskMonitor(spec, self)
        eid = self.start_recording(task=spec.title, control_mode=None)
        assert self.recorder is not None
        self.recorder.meta |= {
            "task_id": spec.id,
            "task_description": spec.description,
            "success_criteria": spec.criteria(self.robot),
        }
        monitor.episode_id = eid
        self.task = monitor
        return eid

    def abort_task(self) -> None:
        """Abort a running task (recorded as failure), or dismiss a finished one."""
        if self.task is None:
            raise CommandRejected("no_task", "no task active")
        if self.task.status == "running":
            self._end_task("failure", "aborted")
        else:
            self.task = None

    def _end_task(self, status: str, reason: str) -> None:
        if getattr(self, "task", None) is not None and self.task is not None and self.task.status == "running":
            self.task.finish("success" if status == "success" else "failure", reason)
            self._close_task_episode()

    def _close_task_episode(self) -> None:
        t = self.task
        assert t is not None
        if self.recorder is not None and self.recorder.id == t.episode_id:
            self.recorder.event(f"task_{t.status}", {"reason": t.end_reason}, sim_time=self.adapter.data.time)
            self.finished.append(self.recorder.finish(t.status, t.end_reason or "task"))
            self.recorder = None

    # ---- recording ----------------------------------------------------------
    def start_recording(self, task: str = "", notes: str = "", control_mode: str | None = None) -> str:
        if self.recorder is not None:
            raise CommandRejected("already_recording", "a recording is already in progress")
        if self.playback is not None:
            raise CommandRejected("playback_active", "cannot record during playback")
        self.recorder = Recorder(self, task, notes, control_mode)
        return self.recorder.id

    def stop_recording(self, outcome: str = "unlabeled") -> Episode:
        if self.recorder is None:
            raise CommandRejected("not_recording", "no recording in progress")
        if self.task is not None and self.task.status == "running":
            # The verdict of a task attempt is decided by its success check, never hand-labelled.
            raise CommandRejected("task_active", "abort the task instead; its outcome is evaluated automatically")
        ep = self.recorder.finish(outcome, "operator")
        self.recorder = None
        return ep

    def _end_recording(self, reason: str) -> None:
        if getattr(self, "recorder", None) is not None:
            assert self.recorder is not None
            self.finished.append(self.recorder.finish("unlabeled", reason))
            self.recorder = None

    # ---- playback -----------------------------------------------------------
    def start_playback(self, ep: Episode, mode: PlaybackMode) -> None:
        self._require_sim("playback")
        if self.recorder is not None:
            raise CommandRejected("recording_active", "stop recording before playback")
        if ep.meta["robot_id"] != self.robot.id or ep.meta["scene"] != self.scene:
            self.load(ep.meta["robot_id"], ep.meta["scene"])
        self._cancel_trajectory("playback")
        self.armed = False
        self._pre_playback = np.empty_like(ep.initial_state)
        spec = mujoco.mjtState.mjSTATE_INTEGRATION
        mujoco.mj_getState(self.adapter.model, self.adapter.data, self._pre_playback, spec)
        try:
            pb = Playback(ep, mode, self.adapter.model, self.adapter.data, self.substeps)
        except ValueError as e:
            raise CommandRejected("episode_incompatible", str(e)) from e
        pb.bind(self.adapter.arm_qadr, self.adapter.object_ids)
        self.playback = pb

    def stop_playback(self) -> None:
        """End playback and restore the live simulation exactly as it was before playback."""
        if self.playback is None:
            raise CommandRejected("not_playing", "no playback in progress")
        self.playback = None
        mujoco.mj_setState(
            self.adapter.model, self.adapter.data, self._pre_playback, mujoco.mjtState.mjSTATE_INTEGRATION
        )
        mujoco.mj_forward(self.adapter.model, self.adapter.data)
        q = self.adapter.get_state().q
        self.goal_q = q.copy()
        self.cmd_q = q.copy()
        self.adapter.set_joint_targets(q)

    # ---- telemetry ----------------------------------------------------------
    def capabilities_dict(self) -> dict[str, Any]:
        caps = self.adapter.capabilities()
        r = self.robot
        m = self.adapter.model
        arms = []
        kin = mujoco.MjData(m)  # fixed-base arms: the first joint's anchor/axis do not depend on q
        mujoco.mj_kinematics(m, kin)
        for a, sid in zip(r.arms, self.adapter.site_ids):
            j0 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, a.joints[0])
            vertical = abs(float(kin.xaxis[j0][2])) > 0.999
            arms.append(
                {
                    "id": a.id,
                    "joints": list(a.joints),
                    "home": list(a.home),
                    "ik_mode": a.ik_mode,
                    "ee_site": a.ee_site,
                    # Body carrying the EE site: the frontend makes this subtree draggable.
                    "ee_body": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.site_bodyid[sid])),
                    "gripper": None
                    if a.gripper is None
                    else {"joints": list(a.gripper.joints), "home": a.gripper_home},
                    # World point on the vertical base (waist) axis, or None: the frontend turns
                    # the target orientation with the arm's azimuth around it when translating.
                    "yaw_pivot": [float(v) for v in kin.xanchor[j0]] if vertical else None,
                    # Position-only arms: EE-site frame column along the gripper; its pitch is
                    # commandable (cartesian_target.approach_pitch) and held by the IK.
                    "approach_axis": a.approach_axis,
                    "top_down_pitch": a.top_down_pitch,
                    "ik_locked_joints": list(a.ik_locked_joints),
                }
            )
        return {
            "robot_id": r.id,
            "display_name": r.display_name,
            "description": r.description,
            "source": r.source,
            "license": r.license,
            "backend": caps.backend if self.hw is None else self.hw.capabilities().backend,
            "simulated": self.hw is None,
            "hardware": None
            if self.hw is None
            else {"untested": True, "optional": sorted(self.hw.capabilities().optional)},
            "scene": self.scene,
            "topology": r.topology,
            "control_modes": list(r.control_modes),
            "arms": arms,
            "home": list(r.home),
            "joints": [j.__dict__ for j in caps.arm_joints],
            "workspace": {"min": list(r.workspace_min), "max": list(r.workspace_max)},
            "sensors": list(r.sensors),
            "optional": sorted(caps.optional),
            "notes": list(r.notes),
            # Rendering the twin of a physical arm would be a fake image of a real scene.
            "cameras": list(r.cameras) if self.hw is None else [],
            "camera_resolution": list(r.camera_resolution),
            "control": {
                "gravity_feedforward": r.gravity_feedforward,
                "gravity_compensation_physics": r.gravity_compensation,
            },
            "timing": {
                "physics_dt": float(self.adapter.model.opt.timestep),
                "control_dt": self.control_dt,
            },
        }

    def _commanded(self) -> tuple[list[float], list[float], list[float], list[float]]:
        """(q_cmd, q_goal, gripper_cmd, gripper_goal); during playback, the episode's recorded actions."""
        pb = self.playback
        if pb is not None and pb.n:
            a, i = pb.ep.arrays, pb.i
            g = np.atleast_1d(a["action_gripper"][i]).tolist()
            return a["action_q"][i].tolist(), a["action_q_goal"][i].tolist(), g, g
        return self.cmd_q.tolist(), self.goal_q.tolist(), self.gripper_cmd.tolist(), self.gripper_goal.tolist()

    def snapshot(self) -> dict[str, Any]:
        s = self.adapter.get_state()
        q_cmd, q_goal, g_cmd, g_goal = self._commanded()
        obs = self.adapter.observations()
        ik = {}
        for arm_id, rep_ in self.last_ik.items():
            r = rep_.result
            ik[arm_id] = {
                "seq": rep_.seq,
                "status": r.status,
                "position_error": r.position_error,
                "orientation_error": r.orientation_error,
                "iterations": r.iterations,
                "at_joint_limit": r.at_joint_limit,
                "workspace_clamped": rep_.workspace_clamped,
                "collision": None if rep_.collision is None else rep_.collision.describe(),
                "target_pos": rep_.target_pos.tolist(),
                "target_quat": None if rep_.target_quat is None else rep_.target_quat.tolist(),
            }
        return {
            "type": "state",
            "robot_id": self.robot.id,
            "sim_time": s.time,
            "armed": self.armed,
            "last_cmd_seq": self.last_cmd_seq,
            "q": s.q.tolist(),
            "qd": s.qd.tolist(),
            "q_cmd": q_cmd,
            "q_goal": q_goal,
            "gripper": {"q": s.gripper_q.tolist(), "cmd": g_cmd, "goal": g_goal},
            "ee": [
                {"arm": a.id, "pos": s.ee_pos[i].tolist(), "quat": s.ee_quat[i].tolist()}
                for i, a in enumerate(self.robot.arms)
            ],
            "ik": ik,
            "contacts": obs["contacts"],
            "recording": None
            if self.recorder is None
            else {"episode_id": self.recorder.id, "duration": self.recorder.elapsed(self)},
            "playback": None if self.playback is None else self.playback.status(),
            "task": None if self.task is None else self.task.status_dict(),
            "trajectory": None if self.trajectory is None else self.trajectory.status_dict(),
            "bodies": np.round(self.adapter.body_poses(), 6).ravel().tolist(),
        }
