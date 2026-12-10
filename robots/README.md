# Robot descriptions

Robot models are fetched by `scripts/fetch_assets.sh` from
[google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) at a
pinned commit into `robots/_vendor/` (git-ignored). Files are used unmodified; OpenTeleop's
additions (ground plane, cubes, Panda TCP site, gravity compensation flag) are applied at load
time in `backend/openteleop/simulation/scene.py`. For ALOHA we load `aloha.xml` (arms only)
and use our own work surface at z = 0, which coincides with the tabletop in Menagerie's
`scene.xml`; the frame and table meshes are not rendered.

| Robot | Menagerie directory | Upstream | License |
|---|---|---|---|
| SO-101 | `robotstudio_so101` | The Robot Studio, [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) | Apache-2.0 |
| Franka Emika Panda | `franka_emika_panda` | Franka Emika (franka_ros description), via Menagerie | Apache-2.0 |
| ALOHA 2 (bimanual) | `aloha` | Trossen Robotics / ALOHA 2 team, derived from ViperX 300 6DOF; actuator gains, damping, armature and friction system-identified on the real follower arms | BSD-3-Clause (© 2023 Trossen Robotics) |

Each vendored directory retains its `LICENSE`, `README.md` and `CHANGELOG.md`. Physical parameters
(gains, damping, inertias) are Menagerie's, not system-identified by OpenTeleop.
