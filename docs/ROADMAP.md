# OpenTeleop — Roadmap

Each milestone lists acceptance criteria. ✅ = met and verified (test or manual check noted),
☐ = not done.

## M1 — Interactive robot workspace ✅

- ✅ Authentic articulated SO-101 from MuJoCo Menagerie (Apache-2.0), pinned commit, attribution kept.
- ✅ 3D viewport: orbit/pan/zoom, ground grid, world axes, view gizmo, +Z up.
- ✅ Joint transforms come from MuJoCo FK (`xpos`/`xquat`); geometry from the compiled model.
  *Verified visually against MuJoCo's own renderer for the same state.*
- ✅ Joint controls generated from capabilities (5 DoF SO-101, 7 DoF Panda), limits shown, actual vs
  commanded, velocity readout.
- ✅ Gripper open/close/slider with rate limiting; raw gripper joint feedback.
- ✅ Reset to deterministic initial state. *`test_reset_is_deterministic` (bitwise).*
- ✅ Joint limit enforcement. *`test_joint_targets_clamped_to_limits`, `test_safety.py`.*

## M2 — IK and direct manipulation ✅

- ✅ DLS IK on MuJoCo Jacobians, position (5-DoF SO-101) and pose (7-DoF Panda) modes.
- ✅ FK(IK(x)) round trip within 1 mm / 0.01 rad. *`test_fk_of_ik_solution_hits_target`:
  measured 99.8 % (SO-101) / 99.6 % (Panda) convergence over 500 random reachable targets
  from 0.3 rad-perturbed seeds; median solve 0.08 / 0.13 ms.*
- ✅ Unreachable targets reported (status, residual, red marker); workspace clamping flagged.
- ✅ Translate gizmo, rotate gizmo (pose-IK robots, `R`), and direct drag of the gripper mesh.
- ✅ Target vs actual EE frame drawn separately with a connecting line.
- ✅ Continuity: successive solutions seeded from the previous one. *`test_small_target_motion…`.*

## M3 — Physics runtime ✅ (pulled forward; the frontend renders backend state from M1)

- ✅ FastAPI + WebSocket, versioned JSON protocol (v0.1), seq numbers, timestamps.
- ✅ MuJoCo scene with gravity, contacts, graspable cubes.
- ✅ Grasp, lift and carry a cube through the teleop API on both robots.
  *`test_pick_lift_and_carry_cube` (cube rises > 70 mm, stays within 15 mm of the EE during a 60 mm carry).*
- ✅ Stale-command rejection, NaN rejection, arming, stop, watchdog, ownership, disconnect → disarm.
- ✅ Measured latency displayed (ping RTT and command→state).
- ☐ Table-height scene (currently the ground plane is the work surface).
- ✅ Target-zone marker for place tasks (`pick_place` scene). ✅ Containers (`container` scene, open box).

## M4 — Cross-embodiment ✅ (partially)

- ✅ Robot registry; Franka Panda added with zero frontend changes.
- ✅ Same input modes on both robots.
- ✅ Bimanual ALOHA 2 (Menagerie, 2 × ViperX 300 6-DoF): N-arm registry/runtime, per-arm IK, targets,
  grippers, gizmos and panels; protocol v0.4 (`arm` on commands, `ee[]`, `ik{arm}`); episode schema
  0.2 (per-arm channels, 0.1 episodes upgraded on load). *`test_bimanual.py` (per-arm independence,
  shapes, handover predicate, scripted handover success); all runtime tests run on ALOHA; IK round
  trips per arm. Browser: handover task succeeded (39 s) and its episode replayed with Δq = 0.*
- ✅ Two-hand webcam tracking for multi-arm robots: the operator's left hand drives the first arm and the
  right hand the second, each with its own clutch, pinch-to-grip and tracking-loss hold
  ([HANDTRACKING.md](HANDTRACKING.md)). *`twoHands.test.ts` (6 tests incl. a mutation-checked
  midline crossing); browser, real controller with synthetic two-hand frames on ALOHA: left hand moved only
  the left arm (50 mm / 0 mm), right pinch closed only the right gripper, losing the left hand held the
  left arm at its measured pose while the right hand kept control.* **Not tested with two real hands.**
  ☐ Finger retargeting for dexterous hands.
- ✅ ALOHA gravity feed-forward in the controller (physics unchanged): static sag 15.7 → 0.0 mm.
  *`test_gravity.py` (sag removed with it, still present without it, closed-form check against
  inverse dynamics, actuator validation, bit-exact command replay).*
- ✅ I2RT YAM in simulation (Menagerie `i2rt_yam/yam_linear_4310`, MIT, same pinned commit): single
  arm and a side-by-side pair composed from one arm file (`RobotSpec.mounts`). Home, workspace, cube
  region and zone measured by IK (top-down grasps solve floor-free out to ~0.5 m; in the pair the
  cube region is the left arm's and the zone the right's, so placing needs a handover). *Composed
  pair checked equal to two vendor arms (options, ranges, gains, armature, friction, masses,
  gravcomp, geoms, exclusions, couplings); all per-robot tests run on both; `test_pick` on YAM:
  cube lifted 97 mm, carried 57 mm, 0.8 mm slip (with the gripper held open the test fails);
  YAM-pair handover task scripted to success; browser: pair loads, renders and jogs (IK
  converged, 0.44 mm). Measured, not fixed: the 109 g wrist camera is Menagerie's one
  uncompensated body, so the arm holds 2.8 mm low. No YAM hardware adapter yet.*
- ✅ Hardware adapter **skeleton** for SO-101 via LeRobot (`adapters/so101_lerobot.py`):
  `RobotAdapter` over LeRobot's `SO101Follower` (calibrated degrees ↔ rad, gripper % ↔ opening),
  FK from the same compiled model, double activation gate (`activate=True` +
  `OPENTELEOP_ENABLE_HARDWARE=so101`), never auto-calibrates, LeRobot `max_relative_target` always
  set, targets clipped to joint limits. *`test_so101_hardware.py` against a fake follower (gates,
  conversions, limit clip, FK equals the simulator's); constructs the real LeRobot 0.7.1 follower
  and fails cleanly with no arm attached.* **Never run on a physical arm. Joint signs/zero offsets
  and gripper range are placeholders.**
- ✅ Runtime hardware mode: drives a `RobotAdapter` with MuJoCo as a kinematic twin of the measured
  state; env-gated server backend (`select_robot.backend = "hardware"`, `GET /api/backends`); UI
  backend selector with confirmation and an "untested" banner; fake LeRobot bus for development.
  *`test_hardware_runtime.py` against the fake bus with a fake clock: twin mirrors the arm, starts
  from the measured pose, joint and Cartesian (IK) targets reach the arm through both limiters,
  STOP holds, sim-only features refused, robot switch disconnects; server gating tests; browser:
  keyboard jog moved the measured EE exactly +30/0/−20 mm.* **Never run on a physical arm; the real
  bus timing at 100 Hz is unverified.**

- ✅ Collision-aware commands: IK goals and joint commands are refused when their path would
  push a link into the environment (> 5 mm) or into the robot / the other arm (> 1 mm); refused
  IK targets are reported and not applied. *`test_collision.py` (target inside a box wall, arm
  through the floor, Panda self-collision found by search, ALOHA arm-vs-arm, backing out allowed,
  collision-free homes); every existing scripted grasp still passes (0 false refusals over 7260 IK
  goals at the 5 mm environment tolerance); all-upper-limit poses on SO-101 / ALOHA are refused
  (lower arm 27 mm into the shoulder, wrist 66 mm into the base).*

## M5 — Input methods

- ✅ Keyboard Cartesian jog + gripper toggle + stop (`W/S A/D Q/E`, `G`, `Space`).
- ✅ Webcam hand tracking (MediaPipe, in-browser, offline): relative clutched mapping, motion
  scaling, One Euro filtering, pinch-to-grip, fist clutch, calibration, relative depth cue (optional),
  tracking-loss → hold at measured pose ([HANDTRACKING.md](HANDTRACKING.md)).
  *10 vitest tests on synthetic landmark streams; browser: local model load, 5–7 ms GPU inference,
  synthetic-landmark end-to-end run through the real controller.* **Not yet tested with a real hand
  on a real webcam; thresholds untuned.**
- ✅ Bimanual hand tracking (see M4). ☐ Finger retargeting for dexterous hands.
- ✅ Gamepad (browser Gamepad API, standard mapping) through the same intent pipeline: LT deadman,
  left stick horizontal in the view frame, right stick vertical, A gripper, B STOP (any mode),
  LB/RB arm switch; radial deadzone + squared response; the integrated target is kept within 3 cm
  of the measured EE; deadman release holds at the measured pose. Recorded as source `gamepad`.
  *8 vitest tests on synthetic pad snapshots; browser (synthetic `navigator.getGamepads`, real
  backend): no motion without deadman, 35 mm move with it, 0.00 mm drift after release, A toggles
  the gripper, B disarms.* **Not yet tried with a physical controller.** Orientation (pose-IK
  robots) is not commandable from the pad.
- ✗ Velocity-mode intents for continuous inputs: **dropped after measurement.** The premise was
  that position streaming needs it to fail safe; it already does. A stalled gamepad stream (deadman
  still held, socket alive) leaves the robot to finish the client's leashed lead and stop:
  measured 0.4–7.5 mm (SO-101) and 4–21 mm (Panda) at 5–15 cm/s with 0–50 ms latency, never more
  than the 30 mm leash. A server-side velocity lease cannot do much better: travel after a stall is
  speed × (lease + latency), ≈ 22 mm at 15 cm/s with 100 + 50 ms. Webcam (absolute, hold on loss),
  drag (absolute) and keys (discrete steps) cannot run away either.
- ✅ Waypoint trajectories: place waypoints, the whole straight-line path is checked (IK every
  5 mm / 3°, collisions between samples) before anything moves, then followed exactly; any manual
  input cancels. *`test_trajectory.py` (task success by trajectory on SO-101 and Panda, speed and
  joint-velocity bounds with zero setpoint lag, unreachable / collision / out-of-workspace
  rejections leave the goal untouched, cancellation, stale plans); browser: 8-waypoint pick and
  place scored success (lifted 81 mm), an unreachable waypoint was rejected with nothing moving.*
- ✅ Multi-arm trajectories (ALOHA): one path per arm on one timeline, the merged motion
  collision-checked with both arms moving. *`test_bimanual_trajectory.py` (both arms move
  simultaneously and reach their waypoints, an early-finishing arm holds exactly, paths that are
  each safe alone but collide together are rejected with nothing moving (mutation-checked: without
  the merged check that test fails), invalid path sets); browser on ALOHA: both arms moved together
  (1.9 s), the centre-meeting pair was rejected (left finger <-> right finger at 4.96 s).*
- ✅ Saved waypoint lists: named saves per robot in the browser, JSON download / upload
  (`openteleop.waypoints/1`, parsed strictly; positions are robot-specific, so a list for another
  robot is refused). *`waypointFile.test.ts` (13: exact round trip, every rejection, quaternion
  normalisation, per-robot storage, corrupt storage); browser on ALOHA: save → clear → load
  restored 3 two-arm waypoints, gripper actions and speed exactly, and ran; an SO-101 file was
  refused with the current list kept.*

## M6 — Data infrastructure ✅

See [EPISODES.md](EPISODES.md).

- ✅ Episode recording at control rate (100 Hz): commanded actions (setpoint, goal, raw ctrl,
  gripper), measured joints, EE pose, object poses, per-object contact force, IK status, input
  source, arm state; events for arm/disarm/stop/watchdog; outcome label; failures kept.
  *`test_episode_is_consistent` (real pick on both robots: cube lifted, contact force recorded).*
- ✅ Episode boundaries on reset / robot switch / 600 s cap. *`test_reset_and_switch_end_recording`.*
- ✅ Two distinguished replay modes: kinematic state replay (seekable) and physics command
  re-execution with measured divergence. *Command replay is bit-exact (Δq = 0) on the same build:
  `test_command_replay_reproduces_trajectory`, and verified in the UI after a server restart.*
- ✅ Replay blocks motion and arming; exiting restores the live sim exactly.
  *`test_state_replay_and_restore`.*
- ✅ Episode list, outcome relabel, delete (with confirmation), EE path in 3D, joint plot
  (measured vs commanded) with playhead.
- ✅ Export: strict JSON (non-finite → null) and NPZ. *`test_record_playback_export_over_api`.*
- ✅ LeRobot dataset export (format v3.0, written by LeRobot's own `LeRobotDataset` API):
  `python -m openteleop.recording.lerobot_export --robot so101 --out DIR`; one robot per dataset,
  outcome filter, fps downsampling, object poses as `observation.environment_state`.
  *`test_lerobot_export.py` (channel mapping, downsampling, refusal of non-uniform / non-finite
  episodes, selection) and a round trip that loads the dataset back with LeRobot 0.7.1 (CI job
  `lerobot`); ALOHA export verified by hand (2 episodes, 500 frames at 50 fps).* **Simulator units
  (rad, normalised gripper), not LeRobot's real-robot units.**
- ✅ Camera observations: registry cameras per robot (SO-101 front + wrist, Panda front + overhead,
  ALOHA operator view + two wrist cams), rendered on demand from recorded state on a worker thread,
  live preview in the UI, `observation.images.*` in the LeRobot export (PNG or `--video`).
  *`test_cameras.py` (render of recorded state equals the live render pixel-exactly, lit and
  non-blank images for every robot camera, batching and validation, PNG encoder, look-at maths);
  LeRobot round trip compares every exported image with an independent render (exact for PNG);
  video verified by hand (mean error 1.7–2.2/255); browser: 3 ALOHA cameras streaming at ~5 Hz with
  no control overruns and RTF 1.000.* **Synthetic renders, not real camera images; no camera noise,
  distortion or exposure model.**
- ✅ Local task with deterministic success check: place the red cube in the zone
  ([TASKS.md](TASKS.md)). Attempts are auto-recorded and auto-labelled; manual labels are refused
  while a task runs. *`test_tasks.py` (success on both robots, held-in-zone and released-outside
  negatives, timeout/abort/reset/switch failures, determinism); verified in the browser.*
- ✅ More task types: `place_in_box` (container) and `stack_blue_on_red`, plus seeded random starts
  recorded as `scene_seed` ([TASKS.md](TASKS.md)). *`test_task_variety.py`: scripted successes on
  SO-101 and Panda, exact-fixture negatives, 1000/1000 valid seeded layouts per robot, exact command
  replay of a seeded episode; browser: random-start box task.* Not yet: tasks across arms on ALOHA
  other than the handover, or cluttered and occluded scenes.

## M7 — Release

- ✅ CI (GitHub Actions: `setup.sh` + `check.sh` on Python 3.11 and 3.13; LeRobot round-trip job).
- ✅ Frontend unit tests (vitest) for hand teleop and gamepad. ✅ Protocol/type drift (below). ☐ Model loader.
- ✅ Protocol types generated from one source: pydantic (`api/protocol.py`, `api/messages.py`) →
  JSON Schema → TS (`api/codegen.py`, both directions). *Every message the server sends in the
  test suite is validated against the models (all 11 message types exercised; mutation-checked:
  a model missing a sent field fails 10 tests, a dropped field fails 2); removing a model field
  the UI uses breaks `tsc` at each use; `codegen --check` in `scripts/check.sh` fails on a stale
  file.* REST payloads (`/api/robots`, episodes, tasks) are still hand-typed.
- ✅ CONTRIBUTING.md. ☐ Demo recording.

## Known limitations

- Loading a robot blocks the control loop briefly (counted as a control overrun).
- Collision checking refuses colliding moves but does not plan around obstacles (no motion planner).
- SO-101 orientation is not commandable (5 DoF); the drag controls position only.
- Telemetry is JSON; fine for localhost, not tuned for remote operation.
- Episode saves run in a worker thread; a very long episode (minutes) takes a moment to compress
  and appears in the list when done.
- The bottom panel is cramped below ~1000 px window width.
- ALOHA gravity feed-forward is controller-side and sim-validated only: it does not compensate held
  payloads or joint friction (~2 mm residual after moves) and is clipped by `ctrlrange` at joint
  limits. A hardware implementation (Dynamixel goal offset / current feed-forward) is untested.
- The handover check accepts a table relay (place, then re-grasp by the other arm) as well as a
  mid-air exchange: it requires every arm to have touched the cube, not simultaneous contact.
