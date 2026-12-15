# Episode recording, replay and export

Schema: `openteleop.episode/0.2` (0.2 adds per-arm channels; 0.1 single-arm episodes are upgraded
in memory on load: `ee_pos (T,3)` → `(T,1,3)`, etc.). Implementation: `backend/openteleop/recording/`.

## What is recorded

One sample per **control tick (100 Hz)**, taken after that tick's physics step, so every row is
synchronised by construction: the action applied during tick *i* and the state it produced share
index *i*. Recording does not require the robot to be armed; idle and disarmed periods are kept
(`armed` column).

| field | shape | units / meaning |
|---|---|---|
| `t` | (T,) | s, sim time since episode start |
| `wall_time` | (T,) | ms, server wall clock (unix epoch) |
| `qpos`, `qvel` | (T, nq), (T, nv) | full MuJoCo state (robot + free-joint objects) |
| `ctrl` | (T, nu) | full actuator command applied during the tick — exact action for command replay (includes the gravity feed-forward offset on robots that use it; `action_q` is the joint setpoint before that offset) |
| `action_q` | (T, n_joints) | rad\|m, arm setpoint after velocity limiting (what the actuators tracked) |
| `action_q_goal` | (T, n_joints) | rad\|m, operator goal after IK + limit clamping, before velocity limiting |
| `action_gripper` | (T, n_arms) | normalised opening command per arm, 0 = closed |
| `obs_q`, `obs_qd` | (T, n_joints) | measured arm joint positions / velocities |
| `obs_gripper_q` | (T, n_grip) | raw gripper joint positions |
| `ee_pos`, `ee_quat` | (T, n_arms, 3), (T, n_arms, 4) | end-effector site poses per arm (`meta.arms` order), world, (w,x,y,z) |
| `object_pos`, `object_quat` | (T, n_obj, 3/4) | object body poses, world |
| `object_contact_force` | (T, n_obj) | N, sum of contact normal force magnitudes on each object |
| `n_contacts` | (T,) | active MuJoCo contacts |
| `ik_status`, `ik_position_error` | (T, n_arms) | 0 none / 1 converged / 2 unreachable; m (null/NaN before first solve) |
| `armed` | (T,) | 1 if motion enabled |
| `input_source` | (T,) | index into `meta.input_sources` (`gizmo`, `ee_drag`, `keyboard`, `jog`, `joint_slider`, …, `trajectory`): the source of the last command, so the hold after a finished trajectory is still `trajectory` until the operator commands again |

Plus `initial_state`: `mj_getState(mjSTATE_INTEGRATION)` at t = 0 (includes warm-start, ctrl,
time), which is what makes command replay exact.

Metadata (`episode.json`): id, robot, scene, seed, MuJoCo version, robot source, control/physics
dt, joint/gripper/object names, EE site, frame conventions, task, notes, **outcome**
(`success` / `failure` / `unlabeled`, editable later), `end_reason` (`operator`, `reset`,
`robot_switch`, `max_length` = 600 s), and **events** with sim timestamps: `record_start`,
`arm`, `disarm`, `stop` (operator intervention), `watchdog`, `record_stop`.

Task attempts (see [TASKS.md](TASKS.md)) add `task_id`, `task_description` and
`success_criteria` to the metadata; their outcome comes from the task's success check, not from
the operator.

Episode boundaries: reset and robot switch end the current episode (saved, unlabeled) because
they are state discontinuities that would invalidate command replay. Failed attempts are saved
like any other episode.

Camera images are **not stored**: they are rendered on demand from the recorded `qpos` (see
"Camera images" below). Not yet recorded: operator "recovery" annotations beyond the event log.

## Camera images

A MuJoCo render is a function of the model and the configuration (positions, then camera and
light poses from `mj_camlight`). Rendering an episode's recorded `qpos[i]` therefore gives exactly
the image a camera saw at tick `i`. This is checked pixel-exactly against a live render
(`test_render_of_recorded_state_equals_live_render`). One subtlety: right after `mj_step`, MuJoCo's
camera and light poses still describe the pre-integration state, so a naive live render lags by one
physics substep. Rendering from the recorded state does not have that lag.

Why not render live while recording: a 320×240 frame takes 6–9 ms on Apple Silicon, close to the
10 ms control period, so 2–3 cameras would overrun the control loop. Rendering afterwards costs the
loop nothing and allows any camera or resolution at export.

| robot | cameras (registry order) | source |
|---|---|---|
| SO-101 | `front` (fixed, added), `wrist_cam` | Menagerie camera on the SO-101 camera mount |
| Franka Panda | `front`, `overhead` (both fixed, added) | Menagerie's Panda has no wrist camera; none is invented |
| ALOHA 2 | `teleoperator_pov`, `wrist_cam_left`, `wrist_cam_right` | Menagerie (wrist cams match a RealSense D405 field of view) |

Default size 320×240. The scene builder adds a key light and a fill light: the vendored robot files
have none, and renders were too dark to be useful (mean ~10/255). Images are **synthetic** renders,
not real camera images.

* `GET /api/episodes/{id}/frames/{camera}.png?i=TICK&w=&h=`: one frame from an episode.
* `GET /api/cameras/{camera}.png?w=&h=`: the current simulation state (during replay, the replayed
  state). The UI's Cameras panel polls this at ~5 Hz per camera. With ALOHA's three cameras
  streaming, the control loop had no overruns and a real-time factor of 1.000 ± 0.002 (measured).
* Rendering runs on a renderer-owned worker thread with its own GL context, never in the control
  loop. Headless Linux needs `MUJOCO_GL=egl` (or `osmesa`); CI uses EGL with Mesa.

## Replay modes

| mode | what happens | seek | use |
|---|---|---|---|
| **state** | recorded `qpos`/`qvel`/`ctrl` written into the simulator, `mj_forward`; no dynamics | yes | inspect exactly what was recorded |
| **command** | `mj_setState(initial_state)`, then recorded `ctrl` applied tick by tick through `mj_step` | no (must run from t = 0) | verify the actions reproduce the outcome; measures divergence |

During replay, motion commands and arming are rejected (`playback_active`) and telemetry reports
the episode's *recorded* commands as `q_cmd`/`q_goal`. Exiting replay restores the live
simulation to the exact state it had when replay started (`mj_setState`), disarmed.

Command replay divergence (max |Δq| over arm joints, max object position error) is shown live.
On the same machine and MuJoCo build it is exactly 0 (tested: `test_command_replay_reproduces_trajectory`,
and verified through the UI after a server restart, 1443 ticks). Different MuJoCo versions,
platforms or compiler flags are not guaranteed to reproduce bit-exactly; the divergence readout is
how you find out.

## Storage and export

* On disk: `data/episodes/<id>/episode.json` + `data.npz` (override with `OPENTELEOP_DATA_DIR`).
  Git-ignored. ~300 kB per 15 s SO-101 episode (compressed).
* `GET /api/episodes/{id}/export.json` — `{meta, initial_state, arrays}`; non-finite values are
  `null` (strict JSON).
* `GET /api/episodes/{id}/export.npz` — all arrays + `initial_state` + `metadata_json`.
* `GET /api/episodes/{id}/trajectory` — downsampled series for plots (not for training).
* `PATCH /api/episodes/{id}` `{outcome?, notes?}`, `DELETE /api/episodes/{id}`.

## LeRobot export

```bash
backend/.venv/bin/pip install -e "backend[lerobot]"     # optional: pulls in LeRobot + PyTorch
cd backend && .venv/bin/python -m openteleop.recording.lerobot_export --robot so101 --out ../lerobot_so101
```

Options: `--fps` (must divide the 100 Hz control rate: 100, 50, 25, 20, 10 …), `--outcome`
(`success` by default; `failure`, `unlabeled`, `any`), `--autonomous` (`exclude` by default;
`include`, `only`: see below), `--episodes ID …`, `--repo-id`,
`--no-environment-state`, `--data-dir`, `--cameras NAME …` (default: the robot's cameras; `--cameras`
with no names exports none), `--image-size W H`, `--video`. The output directory must not exist. The dataset is
written by LeRobot's own `LeRobotDataset.create` / `add_frame` / `save_episode` (format v3.0), so
it loads with `LeRobotDataset(repo_id, root=DIR)`.

| LeRobot feature | from | names |
|---|---|---|
| `observation.state` | `[obs_q, obs_gripper_q]` | `<joint>.pos` |
| `action` | `[action_q, action_gripper]` (absolute joint setpoints after velocity limiting) | `<joint>.pos`, `<arm>.gripper_opening` |
| `observation.environment_state` | `[object_pos, object_quat]` flattened (simulator ground truth) | `<object>.x`, …, `<object>.qw`, … |
| `openteleop.autonomous` | 1 where the waypoint planner, not a person, was commanding (int64, shape 1) | `autonomous` |
| `observation.images.<camera>` | rendered from that frame's recorded `qpos` (H, W, 3) uint8 | `height`, `width`, `channels` |
| `task` | `task_description`, else the recording's task label | |

One robot per dataset (one feature layout); episodes are added oldest first, and
`meta/openteleop.json` maps LeRobot episode indices to OpenTeleop episode ids, with units and
the disclaimer. Every frame is one control tick (or every k-th tick when downsampled); episodes
whose samples are not uniform in time, or contain non-finite values, are refused.

**Planner-driven motion is not a human demonstration.** Waypoint trajectories move the robot along
exactly timed straight lines; mixed silently into imitation-learning data they would shift the
action distribution and nobody could filter them out later. So an episode in which the planner
commanded any sample is flagged `autonomous` (episode list: *planner* tag; API: `autonomous` in
the summary) and **left out of exports by default**. `--autonomous include` keeps every episode
and `--autonomous only` exports just those; either way each frame carries
`openteleop.autonomous`, and `meta/openteleop.json` lists every episode's `input_sources` and
`autonomous_frames` next to the `autonomous_filter` used. Naming a flagged episode with
`--episodes` under the default filter is an error, not a silent inclusion.

Units are the simulator's (rad / m, raw gripper joint position in the state, normalised opening in
the action). LeRobot's real-robot convention for SO-101 is calibrated degrees and gripper 0–100 %,
with a zero that depends on each arm's calibration; converting to it needs a measured
calibration and is deliberately not done.

Images default to PNG frames (`dtype: image`), which are lossless: every exported image loaded back
through LeRobot 0.7.1 equals an independent render of that frame's state, pixel for pixel (tested).
`--video` stores MP4 through LeRobot's encoder. It is lossy: the mean error was 1.7–2.2/255 in a
round trip on macOS. LeRobot encodes video in a process pool, so on macOS (spawn start method) a
script that calls `export_lerobot(..., video=True)` needs an `if __name__ == "__main__":` guard; the
CLI already has one. Rendering costs about 7 ms per frame per camera, so expect a 15 s episode at
30 fps with two cameras to take a few seconds to export.

**These are simulated demonstrations. They have not been validated for training policies that run
on real robots.**
