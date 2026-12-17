# OpenTeleop — Architecture

Status: milestones 1–3 (workspace, IK + direct manipulation, physics runtime) and 6 (recording,
replay, export, local task with deterministic success; see [EPISODES.md](EPISODES.md) and
[TASKS.md](TASKS.md)) implemented on top of a MuJoCo backend. See [ROADMAP.md](ROADMAP.md) for what is and is not done.

## 1. Data flow

```
 Browser (React/R3F)                                    Python backend (FastAPI, asyncio)
 ──────────────────                                     ──────────────────────────────────
 Input adapters                                          
   gizmo / EE drag ─┐                                    
   joint sliders ───┤   control intent                   protocol.py   (pydantic, discriminated union)
   jog / keyboard ──┼─► (cartesian_target, ──WebSocket──►  ├─ schema validation, NaN/Inf rejection
   gripper ─────────┘    joint_targets,      JSON v0.1    ├─ SequenceGuard   (stale / reordered)
                         gripper, stop …)                  ├─ RateLimiter     (200 Hz token bucket)
                                                           └─ ownership       (one controlling client)
                                                                  │
                                                           Runtime (runtime.py)
                                                           ├─ arming gate (motion requires armed)
                                                           ├─ workspace clamp ─► DLS IK (ik.py)
                                                           ├─ joint-limit clamp  → goal_q
                                                           └─ per-joint velocity limit @100 Hz → cmd_q
                                                                  │
                                                           RobotAdapter (adapters/base.py)
                                                           └─ MujocoAdapter: ctrl ← cmd_q, mj_step
                                                                  │
 Digital twin  ◄──── state @30 Hz (bodies, q, qd, ─────── snapshot of *measured* simulation state
 (body poses copied    q_cmd, q_goal, ee, ik,
  from xpos/xquat)     contacts, rtf, last_cmd_seq)
```

**The backend owns all robot state.** The browser never computes robot motion: it renders
MuJoCo body poses (`xpos`, `xquat`) streamed from the simulator. The operator's Cartesian target
is drawn separately from the actual end-effector frame, so lag, steady-state error and
unreachable targets are visible rather than hidden.

## 2. Key decisions

| Decision | Rationale |
|---|---|
| **MJCF (MuJoCo Menagerie) is the single source of truth** for kinematics, dynamics *and* rendered geometry. No URDF loader in the frontend. | A second FK implementation in JS (urdf-loader) could silently disagree with the simulator. The frontend renders the *compiled* `MjModel` geometry (`mesh_vert`/`mesh_face`, `geom_pos`/`geom_quat`), which already includes MuJoCo's mesh recentring; loading the source STL/OBJ files directly would be misaligned. A new robot needs no frontend code. |
| Vendored robot files are **never edited**. Scene composition (ground plane, cubes, TCP site, gravity compensation) happens in `simulation/scene.py` via `mujoco.MjSpec`. | Clean attribution and trivially updatable vendor drops. |
| **Damped least squares IK on MuJoCo Jacobians** (`mj_jacSite`), not an external IK library. | Zero extra dependencies, guaranteed consistency with the simulated kinematics, ~0.1 ms/solve. Revisit (e.g. mink / Pinocchio) when we need constraint-aware QP IK or collision avoidance. |
| **Teleop-natural IK.** Pose-IK arms (Panda, ALOHA): when the target is *translated*, its orientation turns with the arm's azimuth about the vertical base axis (`controls/yawFollow.ts`, `yaw_pivot` in capabilities) instead of staying fixed in the world. 5-DoF SO-101: a secondary task holds the gripper **pitch** (commandable, `approach_pitch`; "Top-down" preset −80°) in the exact null space of the position task, and `wrist_roll` is locked out of Cartesian IK. | Measured for a 10 cm drag. ALOHA sideways: 238° of joint travel (waist 51°, forearm roll 68°, wrist rotate 61°) → 31° (waist 20°, no roll/rotate): a world-fixed orientation forced the wrist to counter-rotate the waist. SO-101: the min-norm step tilted the gripper 15–33° per drag → <0.5°. Roll: the gripper point is 12 mm off the roll axis, so the solver spun it 60–160° for a few mm near limits; locking it costs 2/400 sampled reachable points. Position always wins: the pitch step only gets the step budget left after the position step, and a pitch-holding solve that misses the position falls back to the plain solve. −80° is held within 1° at 138/164 reachable tabletop points (−90° at 10/163). |
| **Waypoint trajectories are validated whole, then replayed exactly** (`control/trajectory.py`). The straight-line path is sampled every 5 mm / 3°, solved by the same IK (seeded sample to sample), and every joint-space step is collision-checked with the live rule; any failure rejects the run before motion. Execution interpolates the validated joint path in `tick()` (no IK at run time) with per-step times max(Δp/speed, max_i Δq_i/(0.8·vmax_i)). Several arms: each arm is planned against the others held still, then all are merged onto one timeline and the merged path is collision-checked again between every pair of consecutive merged samples (arms are piecewise-linear in their own sample times, so this checks exactly what executes). Planning snapshots its inputs under the lock and runs on a worker thread with private IK / collision copies. | A trajectory is autonomous motion: the operator must be able to trust it before it starts, so "fails halfway" is not acceptable. Replaying the validated joint path means what runs is exactly what was checked, and the 0.8 margin keeps the safety rate limiter from ever binding (test: zero setpoint lag). Planning a 0.5 m, 8-waypoint path takes ~60 ms, off the 100 Hz loop. Any manual input cancels it: a human always overrides. |
| Unreachable targets are solved **best-effort** (closest reachable configuration within joint limits) and flagged `unreachable` with the residual. | Gives smooth behaviour at the workspace boundary while never pretending the target was reached. Red target marker + residual in the UI. |
| Panda uses MuJoCo body `gravcomp`; SO-101 does not. | The Franka controller compensates gravity internally (libfranka commands run on top of it); Menagerie's PD actuators do not. STS3215 hobby servos have no gravity compensation, so SO-101 shows realistic sag. Measured Panda steady-state error went from ~9 mm to 0.01 mm. Declared per robot in the registry (`gravity_compensation`). |
| **N arms per robot.** `RobotSpec.arms: tuple[ArmSpec, ...]`; one flat joint vector for the whole robot (limits, velocity limiting and joint commands unchanged), with IK solvers, end-effector sites, targets and grippers per arm. Commands carry an optional `arm`; state reports `ee[]` and `ik{arm}`. | Adding ALOHA (2 × 6-DoF) required no robot-specific code in the runtime or frontend: the same panels gain arm tabs, the viewport draws a gizmo per arm, and tasks attribute contacts per arm via each arm's body subtree. |
| ALOHA keeps Menagerie's system-identified gains and full gravity in the physics, and gets **controller-side gravity feed-forward** (`control/gravity.py`): position setpoints are offset so the actuator supplies g(q_cmd), computed by inverse dynamics on a private MjData. | Body `gravcomp` (used for the Panda, whose real controller compensates gravity internally) would remove gravity from ALOHA's physics and make the twin diverge from the real follower arms. Feed-forward fixes the servo sag in the controller instead, a change the real robot's controller could also make. Measured on the left arm: static sag 15.7 → 0.0 mm, after a move 10.4 → 2.1 mm (remaining: joint-friction dead band), holding the 32 g cube 11.5 → 1.5 mm (payload is not compensated). Untested on hardware. |
| Python **3.12** venv, not the system 3.15. | MuJoCo wheels are not published for 3.15 yet (`requires-python >=3.11,<3.14`). |
| asyncio control loop (single process, single lock). | MuJoCo steps for these models take tens of µs; IK ≈0.1 ms. A thread/process split adds complexity without measured need. Overruns are counted and exposed (`control_overruns`); loading a new robot currently causes one. |
| Episodes record **full MuJoCo state + raw ctrl + the initial integration state** (`mj_getState`), in addition to the semantic arrays. | Enables two honest replay modes: exact kinematic state replay, and physics re-execution from the identical initial state whose divergence is measured rather than assumed. Costs ~300 kB per 15 s compressed. |
| Recording is sampled inside `Runtime.tick()`, saving runs in a worker thread. | Observation and action are synchronised by construction (same tick); npz compression never blocks the 100 Hz loop. |
| **Camera images are rendered from recorded state, not stored or rendered live.** | A render is a function of `qpos` (verified pixel-exact against a live render), and a 320×240 frame costs 6–9 ms against a 10 ms control period. Episodes stay small, the control loop is unaffected, and any camera or resolution can be chosen at export. Rendering runs on a renderer-owned worker thread (GL contexts are thread-bound). |
| JSON telemetry. | ~1–2 kB/msg at 30 Hz is negligible on localhost. Switch to binary (e.g. msgpack / flat float32) when camera streams or many clients appear. |

## 3. Conventions

* **Units:** SI everywhere on the wire and in the backend (m, rad, s, N). UI displays degrees and
  millimetres, with radians in tooltips.
* **World frame:** MuJoCo world, right-handed, **+Z up**, robot base at the origin, work surface at
  z = 0. Three.js is configured with `Object3D.DEFAULT_UP = (0,0,1)` so no axis swap is needed.
* **Quaternions:** `(w, x, y, z)` Hamilton, as MuJoCo. Converted to Three's `(x, y, z, w)` only at the
  renderer boundary (`wxyzToThree`, `RobotModel.tsx`).
* **IK rotation error:** world-frame axis-angle of `q_target ⊗ q_current⁻¹`
  (`mju_mulQuat` + `mju_quat2Vel`), matching the world-frame rotational Jacobian `jacr`.
* **End-effector frame:** a MuJoCo site per arm (`gripperframe` for SO-101; `tcp` for Panda, added
  0.1034 m along the hand z axis, the Franka Hand TCP offset; `left/gripper`, `right/gripper` for ALOHA).
* **Gripper:** normalised opening ∈ [0, 1] (0 = closed) mapped linearly to the actuator's ctrl range
  in the registry. SO-101 "closed" commands slightly past zero jaw angle (−0.17 rad) so that it
  applies grip force on an object.

## 4. Timing

| Loop | Rate | Where |
|---|---|---|
| Physics | model timestep: SO-101 5 ms (200 Hz), Panda 2 ms (500 Hz) | `mj_step(nstep=…)` inside the control tick |
| Control (setpoint generation, velocity limiting, watchdog) | 100 Hz | `Hub.control_loop`, paced to the wall clock; falls back rather than fast-forwarding if >100 ms late |
| Telemetry | 30 Hz | `Hub.telemetry_loop`; latest-wins per client (slow clients drop states, never replies/errors) |
| Command input | ≤50 Hz (frontend throttle), ≤200 Hz accepted | `targetSender.ts`, `RateLimiter` |
| Rendering | browser rAF | draws the newest received state; no extrapolation |

Measured on the development machine (Apple A18 Pro, macOS 26.6, localhost, 2026-12-09):
real-time factor 1.00; WebSocket ping RTT ≈2 ms; **command → first state reflecting it: median
29.8 ms, max 42.8 ms (n = 20)**, dominated by the 33 ms telemetry period. These are localhost
numbers and say nothing about network teleoperation.

## 5. Safety model (simulation-first)

Implemented and tested:

* Schema validation; NaN/Inf rejection (protocol and safety layer).
* Joint position limits (clamp, flagged), Cartesian workspace box (clamp, flagged).
* Per-joint velocity limits on the setpoint (`max_joint_velocity` in the registry, set well below
  datasheet values).
* Explicit arming: motion commands are rejected while disarmed. Arming re-initialises the goal
  from the **measured** configuration; an old goal is never resumed.
* Stop: disarms and holds the measured configuration (`Space` key or STOP button). Accepted
  from any connected window, not only the controlling one.
* One controlling window: others are view-only (top bar: "view only · window N has control").
  `take_control` hands over explicitly and stops the robot first, so the new operator never
  inherits motion they did not command.
* Strictly increasing per-connection `seq`: stale / replayed / reordered commands are rejected.
  Commands are never queued client-side while disconnected, so nothing is replayed on reconnect.
* Single controlling client (ownership); observers receive telemetry only.
* Communication watchdog: if the controlling client is silent for >1 s while armed, the robot is
  disarmed and holds position. Client disconnect has the same effect.
* Command rate limit (token bucket).

* **Collision-aware commands** (`kinematics/collision.py`): every IK goal and joint command is
  checked along its joint-space path (samples every 0.05 rad, starting from the current setpoint)
  using MuJoCo's own collision pipeline on a private MjData. A move that would push a link into
  the environment by more than 5 mm, or into the robot itself (or the other arm) by more than
  1 mm, is refused: a joint command gets a `collision` error, and an IK target is reported
  (`ik.collision`, red marker) without being applied, so the robot holds its last safe target.
  Ignored: contacts with free objects (grasping), contacts inside one gripper, and pairs already in
  contact at home. Moves that reduce an existing penetration are always allowed, so an arm can
  back out. The 5 mm environment tolerance is deliberate: scripted SO-101 tabletop grasps graze
  the table by up to 2.1 mm (measured over 7260 IK goals), and a 1 mm rule would forbid them. Cost:
  0.10–0.14 ms median per teleop command (p99 ≤ 1.3 ms); a large joint move takes 1–4 ms. This is a
  filter, not a planner: it does not find a way around an obstacle, and it checks the commanded
  path, not the physics (contact forces still come from MuJoCo).
**No hardware path is enabled.** The SO-101 adapter (`adapters/so101_lerobot.py`) is an untested
skeleton, not registered in the server: it requires explicit activation (`activate=True` and
`OPENTELEOP_ENABLE_HARDWARE=so101`), an existing LeRobot calibration (never calibrates itself),
keeps LeRobot's per-step `max_relative_target` clamp and clips targets to joint limits. Before
any use it needs robot-specific validation (joint signs, zero offsets, gripper range) and an
independent physical emergency stop; the software STOP is not an e-stop.

Not implemented yet: self-collision / environment collision checking in IK.
**Hardware mode (untested on a physical arm).** `Runtime.load(..., hardware=adapter)` drives a
`RobotAdapter`. The MuJoCo model becomes a **kinematic twin**: each control tick sends the
velocity-limited setpoints to the arm, reads its measured state, and mirrors that into the twin
(`mj_kinematics` + `mj_camlight`, no physics step). IK, telemetry, the 3D view, the watchdog,
STOP and recording therefore work unchanged. Loading starts from the arm's measured pose (never a
jump to the registry home), and the twin loads the robot only, with no simulated objects. Refused
on hardware: reset, tasks, replay, camera renders (an image rendered from the twin is not an image
of the real scene).

The server enables it only with `OPENTELEOP_ENABLE_HARDWARE=so101` plus either
`OPENTELEOP_SO101_PORT=<serial port>` or `OPENTELEOP_FAKE_HARDWARE=1`, which is a **fake** LeRobot
bus (`adapters/fake_follower.py`) with servo-like dynamics and LeRobot's clamp, for development and
tests. `GET /api/backends` reports availability and the reason. The SO-101 adapter itself requires
`activate=True` and the same environment variable, never calibrates itself, keeps LeRobot's per-step
`max_relative_target` clamp, and clips targets to the joint limits. It has only run against the
fake bus. Before real use it needs robot-specific validation (joint signs, zero offsets, gripper
range), low-speed trials with the arm unloaded, and an independent physical emergency stop. The
software STOP is not an e-stop. A 100 Hz control rate with one bus write for the joints, one for the
gripper and one read per tick has not been checked against the real Feetech bus timing.

## 6. Extending

**Add a robot:** put the MJCF under `robots/_vendor/…` (or extend `scripts/fetch_assets.sh`), add a
`RobotSpec` with one `ArmSpec` per end effector in `backend/openteleop/robots/registry.py` (joints +
position actuators, home, velocity limits, EE site, IK mode, root body, gripper mapping) plus workspace
and object/zone regions, then run the test suite: IK round-trip tests run per arm and the runtime
tests run per robot. The frontend needs no change (ALOHA was added this way).
A robot built from several copies of one arm file (the YAM pair) lists `mounts` instead: each copy
is attached with a name prefix (`left/`, `right/`) at its own base pose, the arm file's physics
options are kept (attach would otherwise keep the parent's defaults: YAM's stiff finger PD is tuned
for `implicitfast`), and cameras are renamed to plain identifiers because they become dataset keys.

**Add an input device:** produce the same commands (`cartesian_target`, `joint_targets`,
`gripper`, `stop`) through the store's `send` with a `source` tag. Keyboard jog (`useKeyboard.ts`)
is the simplest reference; the gamepad (`gamepad.ts` pure mapping + `gamepadController.ts`
polling) shows a continuous device: deadman, target kept near the measured EE, hold on release.

**Add a backend (hardware):** implement `RobotAdapter` (`adapters/base.py`). The runtime does
validation, limits and IK; an adapter only executes validated joint position targets and reports
measured state. `adapters/so101_lerobot.py` is the (untested) template. The Runtime itself still
uses MuJoCo-only members of the sim adapter (`model`, `data`, `step`), so driving hardware also
needs the Runtime split into a sim-only part and a backend-neutral part.

## 7. Layout

```
backend/openteleop/
  api/          protocol.py (wire schema), server.py (REST + WebSocket hub, loops, watchdog)
  adapters/     base.py (RobotAdapter protocol), mujoco_sim.py, so101_lerobot.py (untested skeleton)
  kinematics/   ik.py (DLS IK, FK)
  robots/       registry.py (RobotSpec entries)
  runtime/      runtime.py (intent → validated setpoints → adapter)
  recording/    episode.py (format + store), recorder.py, playback.py (state / command),
                lerobot_export.py (LeRobot v3.0 dataset export, CLI)
  safety/       limits.py (pure validation/limiting functions)
  tasks/        tasks.py (TaskSpec registry, TaskMonitor success predicate)
  simulation/   scene.py (MjSpec composition), geometry.py (compiled-model export)
backend/tests/  ik, safety, protocol, runtime, server (WebSocket + REST), pick (physics end-to-end),
                recording (consistency, bit-exact command replay, restore, store), tasks
apps/web/src/
  networking/   protocol.ts (types), connection.ts (WS, reconnect, latency), useBackend.ts
  stores/       teleop.ts (zustand)
  robots/       modelLoader.ts (MjModel geometry → Three.js)
  workspace/    Viewport, RobotModel, TargetGizmo, EeFrame, WorkspaceBox
  controls/     JointPanel, GripperPanel, CartesianPanel, IkPanel, keyboard,
                gamepad (pure mapping + tests), gamepadController, GamepadPanel
  handtracking/ oneEuro, gestures, handTeleop (pure state machine + tests), mediapipe,
                webcamController, WebcamPanel
  recording/    RecordingControls, EpisodeList, PlaybackBar, TrajectoryPlot, api.ts
  tasks/        TaskPanel
  components/   TopBar, LeftSidebar, RightSidebar, BottomBar
packages/protocol/PROTOCOL.md
robots/_vendor/  fetched MuJoCo Menagerie files (git-ignored; pinned commit)
data/episodes/   recorded episodes (git-ignored)
```
