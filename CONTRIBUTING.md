# Contributing to OpenTeleop

Thanks for helping. This is a simulation-first teleoperation stack; the bar for a change is that it
is **verified**, not just written.

## Setup

Requirements: Python **3.11–3.13** (MuJoCo has no 3.14+ wheels yet), Node.js **≥ 20**, git, curl.
On headless Linux, camera rendering needs `MUJOCO_GL=egl` and Mesa EGL (`libegl1 libegl-mesa0
libgl1-mesa-dri`), as in CI; macOS needs nothing extra.

```bash
./scripts/setup.sh   # pinned robot assets + hand model, backend/.venv, npm ci
./scripts/check.sh   # everything CI runs
./scripts/dev.sh     # backend :8000 + web :5173
```

`check.sh` runs ruff (lint + format check), mypy `--strict`, pytest, `tsc`, oxlint, vitest and the
Vite build. CI ([.github/workflows/ci.yml](.github/workflows/ci.yml)) runs the same script on
Python 3.11 and 3.13, plus a separate job that round-trips the LeRobot export through LeRobot
itself. A PR must be green.

Optional extras:

```bash
backend/.venv/bin/pip install -e "backend[lerobot]"    # LeRobot dataset export (pulls in PyTorch)
backend/.venv/bin/pip install -e "backend[hardware]"   # SO-101 adapter skeleton (untested)
```

## Ground rules

* **The backend owns robot state.** The browser renders MuJoCo poses and sends intents; it never
  computes robot motion. See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).
* **SI units, +Z up, quaternions (w, x, y, z)** everywhere on the wire and in the backend. Convert
  only at display or at a hardware boundary.
* **Vendored robot files are never edited.** Compose scenes in `simulation/scene.py`; pin new
  assets in `scripts/fetch_assets.sh`.
* **Robots are registry entries.** A new robot should need no runtime or frontend code; if it
  does, that is a design discussion first.
* **New input devices go through the same pipeline** (`cartesian_target`, `joint_targets`,
  `gripper`, `stop`), with their own `source` tag so episodes record which device acted. Keep the
  device-specific logic in a pure module with unit tests (`handTeleop.ts`, `gamepad.ts`).
* **Safety layers are not optional.** Do not bypass arming, limits, stale-command rejection or the
  watchdog, even "temporarily".
* **Protocol changes**: edit the Python models (`api/protocol.py` for client → server,
  `api/messages.py` for server → client), run `backend/.venv/bin/python -m openteleop.api.codegen`
  to regenerate `apps/web/src/networking/protocol.gen.ts` (never edit it by hand; CI fails if it
  is stale), update `packages/protocol/PROTOCOL.md`, and bump the version if a client could
  break. The test suite validates every message the server sends against `api/messages.py`, so
  a field added to a server dict without the model (or the reverse) fails the tests.

## Claims need evidence

[docs/ROADMAP.md](docs/ROADMAP.md) marks an item ✅ only with the test or manual check that shows
it, written next to it. If something only works in simulation, or was never tried with a real
device, say so in the roadmap and in the relevant doc. "Untested" is an acceptable state; an
unlabelled untested claim is not.

## Hardware

No hardware path is enabled. The SO-101 adapter (`adapters/so101_lerobot.py`) is a skeleton that
has never run on a real arm. Any change that can move a physical robot must:

* stay behind explicit activation (`activate=True` and `OPENTELEOP_ENABLE_HARDWARE`),
* keep LeRobot's per-step `max_relative_target` clamp and the joint-limit clip,
* be validated at low speed with the arm unloaded and an **independent physical e-stop** in reach
  (the software STOP is not an e-stop), and say in the PR exactly what was tested on which arm.

## Pull requests

* One topic per PR; keep commits focused. Commit subjects follow `Area: what changed`
  (e.g. `Web: gamepad input`, `Backend: LeRobot export`, `Docs: …`).
* Add or update tests with the change. Physics behaviour gets a test that runs the real simulator.
* Update the docs a reader would look in (README, ARCHITECTURE, EPISODES, ROADMAP, PROTOCOL).
* Run `./scripts/check.sh` before pushing.

## License

By contributing you agree that your contributions are licensed under the Apache-2.0 license of
this repository. Robot models keep their own licenses ([robots/README.md](robots/README.md)).
