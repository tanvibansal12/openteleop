# OpenTeleop

Browser-native robot teleoperation on top of a real physics simulation. Pick a robot, grab its end
effector in a 3D workspace, and drive a MuJoCo-simulated arm to pick up objects. No VR, gloves or
hardware required.

**Status: early prototype (milestones 1–3 and 6 of [docs/ROADMAP.md](docs/ROADMAP.md)).** Simulation
only by default. Nothing here has been run on a physical robot. An SO-101 hardware path exists but
is **untested** and disabled unless you explicitly enable it (see below).

What works today (all verified by tests and/or in the browser):

* SO-101 (5-DoF + jaw), Franka Panda (7-DoF + hand), bimanual ALOHA 2 (2 × 6-DoF + grippers), and
  the I2RT YAM, alone or as a side-by-side pair (6-DoF + linear gripper + wrist camera; simulation only)
  from MuJoCo Menagerie, rendered from the compiled MuJoCo model; poses streamed from the simulator.
  Robots are registry entries: ALOHA needed no robot-specific runtime or frontend code.
  ALOHA uses controller-side gravity feed-forward (physics keeps full gravity).
* Direct manipulation: drag the gripper, or use the translate/rotate gizmo; damped-least-squares IK
  in the loop with reachability/limit status and residuals.
* Joint sliders (generated from the robot description), gripper control, Cartesian jog, keyboard.
* Webcam hand tracking (MediaPipe, runs locally in the tab): clutched relative control, pinch to
  grip, safe hold on tracking loss, and a both-hands mode on ALOHA (one hand per arm). **Not yet
  tested with a real hand**; see
  [docs/HANDTRACKING.md](docs/HANDTRACKING.md).
* Gamepad (browser Gamepad API): hold LT to move, sticks drive the end effector, A grips, B stops.
  Tested with a synthetic pad in the browser; **not yet with a physical controller**.
* Physics: grasp, lift and carry cubes (automated test on both robots).
* Safety layer: arming, stop, joint/workspace/velocity limits, stale-command rejection, watchdog.
* Recording at 100 Hz (actions, joint/EE/object state, contact forces, events, outcome labels),
  kinematic state replay, bit-exact physics command replay with measured divergence, JSON/NPZ
  export, and export to a LeRobot (v3.0) dataset in simulator units with camera images (synthetic
  MuJoCo renders of the recorded state; live camera previews in the UI). See
  [docs/EPISODES.md](docs/EPISODES.md).
* Tasks: pick-and-place, place in a box and stacking (single arm), plus a handover (bimanual), with seeded random starts and with a deterministic, simulator-evaluated success
  check; every attempt is recorded and labelled automatically. See [docs/TASKS.md](docs/TASKS.md).

Hardware is **untested**. The runtime can drive an SO-101 through LeRobot
(`adapters/so101_lerobot.py`), with MuJoCo as a kinematic twin of the measured state. It has
**never run on a real arm**: the calibration is a placeholder and the bus timing is unverified. It
is off unless you set `OPENTELEOP_ENABLE_HARDWARE=so101` and either `OPENTELEOP_SO101_PORT` or
`OPENTELEOP_FAKE_HARDWARE=1` (a fake bus, no arm), then pick "Hardware" under Backend. Keep an
independent physical e-stop in reach; the software STOP is not one.

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md),
[packages/protocol/PROTOCOL.md](packages/protocol/PROTOCOL.md) and
[CONTRIBUTING.md](CONTRIBUTING.md).

## Requirements

macOS (Apple Silicon tested) or Linux; Python **3.11–3.13** (MuJoCo has no wheels for 3.14+ yet);
Node.js ≥ 20; git. On macOS: `brew install python@3.12 node@22`.

## Run

```bash
./scripts/setup.sh     # fetch robot + hand-tracking assets (pinned), create backend/.venv, npm ci
./scripts/dev.sh       # backend :8000 + web :5173
```

Open http://127.0.0.1:5173.

1. Click **Arm** (top right). Motion commands are rejected while disarmed. Only one browser
   window drives the robot; others show "view only" and a **Take control** button (which stops
   the robot before handing over). STOP works from any window.
2. Drag the gripper (or the gizmo arrows). The white sphere is your target; the axes at the
   gripper are the *actual* end-effector frame from simulation. Red sphere = unreachable.
3. `G` toggles the gripper; `W/S A/D Q/E` jog ±x/±y/±z by 5 mm; `Space` = STOP; `R` toggles
   rotate mode on pose-IK gizmos (Panda, ALOHA). SO-101 (5-DoF): the IK holds the gripper pitch;
   `Z/X` tilt it, `T` = top-down (use it before grasping), `C/V` roll the wrist to line the jaws
   up with a cube (dragging never spins the wrist). On ALOHA, `1`/`2` (or the left/right tabs, or
   clicking a gripper) select the arm that keys, panels, the webcam and the gamepad drive.
4. **Waypoint trajectory** mode: the target becomes a cursor that does not move the robot. Place
   it (drag, gizmo, keys), press `P` to drop a waypoint, set *open*/*close* per waypoint, pick a
   speed and **Run**. The whole path is checked first (reachability + collisions); if any part
   fails, nothing moves and the panel says where. STOP or any manual input cancels a run. On
   ALOHA, give each arm its own waypoints (arm tabs): Run moves both together, and the two paths
   are checked against each other while both move. *Saved lists* keeps named waypoint lists in
   this browser (per robot) and downloads / loads them as JSON; a loaded list is checked like any
   other when you Run it, and a list made for another robot is refused.
5. Switch robots in the left sidebar. **Reset** restores the deterministic initial scene.
6. Bottom panel: **Record**, do the task, stop with Success / Failure / Unlabeled. Click an
   episode to plot it and draw its end-effector path; **▶ state** / **▶ cmd** replay it;
   **JSON** / **NPZ** export it. Episodes are stored in `data/episodes/`.
7. Left sidebar → **Start task**: arm, pick the red cube, set it down in the green square and let
   go. The checklist turns green and the attempt is saved as success (or failure on timeout/abort).
8. Control mode **Webcam hand tracking** → Start camera → Calibrate (open hand, still) → tick
   Control active → Arm. Open hand moves, fist clutches, pinch grips.
9. Control mode **Gamepad** (press a button so the browser exposes the pad) → Arm. Hold **LT**
   and use the left stick (horizontal, relative to the view) and right stick (up/down); **A**
   gripper, **B** STOP, **LB/RB** switch arm. Releasing LT holds the robot.

Export recorded successes as a LeRobot dataset (optional extra, pulls in PyTorch):

```bash
backend/.venv/bin/pip install -e "backend[lerobot]"
cd backend && .venv/bin/python -m openteleop.recording.lerobot_export --robot so101 --out ../lerobot_so101
```

## Verify

```bash
./scripts/check.sh     # ruff, mypy --strict, pytest (108), tsc, oxlint, vitest (18), vite build
```

Key tests: `backend/tests/test_ik.py` (FK∘IK round trip, unreachable reporting),
`test_runtime.py` (limits, arming, determinism, physics tracking), `test_server.py` (WebSocket,
stale commands, disconnect → disarm), `test_pick.py` (grasp/lift/carry through the teleop API), `test_recording.py` (episode
consistency, bit-exact command replay, state restore, store safety), `test_tasks.py` (success
detection and its negatives), `test_lerobot_export.py` (mapping, and a round trip through LeRobot
when installed), `test_so101_hardware.py` (hardware skeleton against a fake follower),
`apps/web/src/controls/gamepad.test.ts`. CI runs `check.sh` on Python 3.11 and 3.13.

## License

Apache-2.0. Robot models: see [robots/README.md](robots/README.md) for sources and licenses.
