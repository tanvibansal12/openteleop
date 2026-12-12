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
| `input_source` | (T,) | index into `meta.input_sources` (`gizmo`, `ee_drag`, `keyboard`, `jog`, `joint_slider`, …) |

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

Not yet recorded: camera images (no camera rendering yet), operator "recovery" annotations beyond
the event log, task-level success checks.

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
(`success` by default; `failure`, `unlabeled`, `any`), `--episodes ID …`, `--repo-id`,
`--no-environment-state`, `--data-dir`. The output directory must not exist. The dataset is
written by LeRobot's own `LeRobotDataset.create` / `add_frame` / `save_episode` (format v3.0), so
it loads with `LeRobotDataset(repo_id, root=DIR)`.

| LeRobot feature | from | names |
|---|---|---|
| `observation.state` | `[obs_q, obs_gripper_q]` | `<joint>.pos` |
| `action` | `[action_q, action_gripper]` (absolute joint setpoints after velocity limiting) | `<joint>.pos`, `<arm>.gripper_opening` |
| `observation.environment_state` | `[object_pos, object_quat]` flattened (simulator ground truth) | `<object>.x`, …, `<object>.qw`, … |
| `task` | `task_description`, else the recording's task label | |

One robot per dataset (one feature layout); episodes are added oldest first, and
`meta/openteleop.json` maps LeRobot episode indices to OpenTeleop episode ids, with units and
the disclaimer. Every frame is one control tick (or every k-th tick when downsampled); episodes
whose samples are not uniform in time, or contain non-finite values, are refused.

Units are the simulator's (rad / m, raw gripper joint position in the state, normalised opening in
the action). LeRobot's real-robot convention for SO-101 is calibrated degrees and gripper 0–100 %,
with a zero that depends on each arm's calibration; converting to it needs a measured
calibration and is deliberately not done. No camera images (no offscreen rendering yet).

**These are simulated demonstrations. They have not been validated for training policies that run
on real robots.**
