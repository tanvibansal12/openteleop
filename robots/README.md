# Robot descriptions

Robot models are fetched by `scripts/fetch_assets.sh` from
[google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) at a
pinned commit into `robots/_vendor/` (git-ignored). Files are used unmodified; OpenTeleop's
additions (ground plane, cubes, Panda TCP site, gravity compensation flag) are applied at load
time in `backend/openteleop/simulation/scene.py`.

| Robot | Menagerie directory | Upstream | License |
|---|---|---|---|
| SO-101 | `robotstudio_so101` | The Robot Studio, [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) | Apache-2.0 |
| Franka Emika Panda | `franka_emika_panda` | Franka Emika (franka_ros description), via Menagerie | Apache-2.0 |

Each vendored directory retains its `LICENSE`, `README.md` and `CHANGELOG.md`. Physical parameters
(gains, damping, inertias) are Menagerie's, not system-identified by OpenTeleop.
