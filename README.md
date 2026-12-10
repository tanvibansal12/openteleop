# OpenTeleop

Browser-native robot teleoperation on top of a real physics simulation. Pick a robot, grab its end
effector in a 3D workspace, and drive a MuJoCo-simulated arm to pick up objects. No VR, gloves or
hardware required.

**Status: early prototype (milestones 1–3 and 6 of [docs/ROADMAP.md](docs/ROADMAP.md)).** Simulation
only. There is **no hardware support yet**; nothing here has been run on a physical robot.

What works today (all verified by tests and/or in the browser):

* SO-101 (5-DoF + jaw), Franka Panda (7-DoF + hand) and bimanual ALOHA 2 (2 × 6-DoF + grippers)
  from MuJoCo Menagerie, rendered from the compiled MuJoCo model; poses streamed from the simulator.
  Robots are registry entries: ALOHA needed no robot-specific runtime or frontend code.
  ALOHA uses controller-side gravity feed-forward (physics keeps full gravity).
* Direct manipulation: drag the gripper, or use the translate/rotate gizmo; damped-least-squares IK
  in the loop with reachability/limit status and residuals.
* Joint sliders (generated from the robot description), gripper control, Cartesian jog, keyboard.
* Webcam hand tracking (MediaPipe, runs locally in the tab): clutched relative control, pinch to
  grip, safe hold on tracking loss. **Not yet tested with a real hand**; see
  [docs/HANDTRACKING.md](docs/HANDTRACKING.md).
* Physics: grasp, lift and carry cubes (automated test on both robots).
* Safety layer: arming, stop, joint/workspace/velocity limits, stale-command rejection, watchdog.
* Recording at 100 Hz (actions, joint/EE/object state, contact forces, events, outcome labels),
  kinematic state replay, bit-exact physics command replay with measured divergence, JSON/NPZ
  export. See [docs/EPISODES.md](docs/EPISODES.md).
* Pick-and-place (single arm) and handover (bimanual) tasks with a deterministic, simulator-evaluated success
  check; every attempt is recorded and labelled automatically. See [docs/TASKS.md](docs/TASKS.md).

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and
[packages/protocol/PROTOCOL.md](packages/protocol/PROTOCOL.md).

## Requirements

macOS (Apple Silicon tested) or Linux; Python **3.11–3.13** (MuJoCo has no wheels for 3.14+ yet);
Node.js ≥ 20; git. On macOS: `brew install python@3.12 node@22`.

## Run

```bash
./scripts/setup.sh     # fetch robot + hand-tracking assets (pinned), create backend/.venv, npm ci
./scripts/dev.sh       # backend :8000 + web :5173
```

Open http://127.0.0.1:5173.

1. Click **Arm** (top right). Motion commands are rejected while disarmed.
2. Drag the gripper (or the gizmo arrows). The white sphere is your target; the axes at the
   gripper are the *actual* end-effector frame from simulation. Red sphere = unreachable.
3. `G` toggles the gripper; `W/S A/D Q/E` jog ±x/±y/±z by 5 mm; `Space` = STOP; `R` toggles
   rotate mode on pose-IK gizmos (Panda, ALOHA). On ALOHA, `1`/`2` (or the left/right tabs, or
   clicking a gripper) select the arm that keys, panels and the webcam drive.
4. Switch robots in the left sidebar. **Reset** restores the deterministic initial scene.
5. Bottom panel: **Record**, do the task, stop with Success / Failure / Unlabeled. Click an
   episode to plot it and draw its end-effector path; **▶ state** / **▶ cmd** replay it;
   **JSON** / **NPZ** export it. Episodes are stored in `data/episodes/`.
6. Left sidebar → **Start task**: arm, pick the red cube, set it down in the green square and let
   go. The checklist turns green and the attempt is saved as success (or failure on timeout/abort).
7. Control mode **Webcam hand tracking** → Start camera → Calibrate (open hand, still) → tick
   Control active → Arm. Open hand moves, fist clutches, pinch grips.

## Verify

```bash
./scripts/check.sh     # ruff, mypy --strict, pytest (96), tsc, oxlint, vitest (10), vite build
```

Key tests: `backend/tests/test_ik.py` (FK∘IK round trip, unreachable reporting),
`test_runtime.py` (limits, arming, determinism, physics tracking), `test_server.py` (WebSocket,
stale commands, disconnect → disarm), `test_pick.py` (grasp/lift/carry through the teleop API), `test_recording.py` (episode
consistency, bit-exact command replay, state restore, store safety), `test_tasks.py` (success
detection and its negatives).

## License

Apache-2.0. Robot models: see [robots/README.md](robots/README.md) for sources and licenses.
