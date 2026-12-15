# OpenTeleop WebSocket protocol — v0.5

v0.5 (additive): `task_start.seed`, `state.task.seed`; new tasks `place_in_box` and `stack_blue_on_red`.

v0.4 (breaking): multi-arm. `cartesian_target` and `gripper` take optional `arm` (default: first
arm); `state.ee` is a list `[{arm,pos,quat}]`, `state.ik` a map `{arm: report}` (each report includes `collision`: null, or the refused contact),
`state.gripper.cmd/goal` lists per arm; capabilities list `arms[]` (`id, joints, home, ik_mode,
ee_site, ee_body, gripper`) instead of top-level `ik_mode/ee_site/ee_body/gripper`; `state.task`
adds `arms_contacted` and an optional `checks.all_arms`.

v0.3 (additive over 0.2): `task_start`, `task_abort`, `state.task`, `GET /api/tasks`.

v0.2 (additive over 0.1): recording/playback messages, optional `source` on motion commands,
`recording`/`playback` in `state`.

Transport: JSON text frames on `ws://<host>/ws`. Authoritative schema:
`backend/openteleop/api/protocol.py` (pydantic). TypeScript mirror:
`apps/web/src/networking/protocol.ts`. Units SI; world frame +Z up; quaternions `(w, x, y, z)`.

## Client → server

Every message has `type` and `seq` (int ≥ 0, **strictly increasing per connection**; reused or
lower values are rejected with `stale_command`). Unknown fields are rejected.

| type | fields | notes |
|---|---|---|
| `hello` | `protocol` | version check |
| `ping` | `client_time` (ms, client clock) | echoed in `pong` |
| `select_robot` | `robot_id`, `scene`, `backend?` (`mujoco` \| `hardware`) | reloads; hardware is env-gated and UNTESTED (see `GET /api/backends`); its twin uses the `empty` scene |
| `set_armed` | `armed` | arming re-initialises goals from measured state |
| `joint_targets` | `targets: {joint: value}`, `source?` | rad or m; clamped to limits (`warning: joint_limit_clamped`) |
| `cartesian_target` | `frame: "world"`, `position[3]`, `quaternion[4] \| null`, `source?`, `arm?` | quaternion ignored for position-IK robots |
| `gripper` | `opening ∈ [0,1]`, `source?`, `arm?` | 0 = closed |
| `reset` | — | deterministic initial state |
| `stop` | — | disarm + hold measured configuration (or exit replay) |
| `record_start` | `task`, `notes`, `control_mode?` | starts an episode |
| `record_stop` | `outcome: success\|failure\|unlabeled` | ends and saves the episode |
| `playback_start` | `episode_id`, `mode: state\|command` | loads the episode's robot/scene if needed |
| `playback_control` | `action: pause\|resume\|stop\|seek`, `t?` | seek: state mode only |
| `task_start` | `task_id`, `seed?` (0..2³¹−1) | loads the task scene, optionally a seeded object layout, starts a labelled recording |
| `task_abort` | — | running task → failure; finished task → dismissed |

`source` is an input-device tag (`^[a-z0-9_]+$`, ≤ 32 chars) recorded with the action.

Motion commands (`joint_targets`, `cartesian_target`, `gripper`) require the robot to be armed
and the sender to be the controlling client (first client to send a command; released on
disconnect).

## Server → client

| type | fields |
|---|---|
| `welcome` | `protocol`, `client_id`, `capabilities` |
| `robot_loaded` | `capabilities` |
| `state` (30 Hz) | `seq`, `server_time` (ms epoch), `sim_time` (s), `rtf`, `robot_id`, `armed`, `owner`, `last_cmd_seq`, `q`, `qd`, `q_cmd`, `q_goal`, `gripper{q,cmd,goal}`, `ee{pos,quat}`, `ik`, `contacts`, `control_overruns`, `recording{episode_id,duration}\|null`, `playback{episode_id,mode,t,duration,index,paused,done,max_q_divergence,max_object_divergence}\|null`, `task{task_id,title,description,status,end_reason,elapsed,time_limit,checks{…},dwell,dwell_required,episode_id,arms_contacted,seed}\|null`, `bodies` (flat `nbody × [px,py,pz,qw,qx,qy,qz]`) |
| `pong` | `seq`, `client_time`, `server_time` |
| `reset_done` | `seq` |
| `recording_started` | `episode_id` |
| `episode_saved` | `episode` (summary) |
| `warning` | `code`, `seq` |
| `error` | `code`, `message`, `seq?` — codes: `invalid_message`, `stale_command`, `rate_limited`, `not_owner`, `not_armed`, `unknown_joint`, `unknown_robot`, `unknown_scene`, `no_gripper`, `unknown_arm`, `non_finite`, `ik_invalid`, `protocol_mismatch`, `watchdog`, `already_recording`, `not_recording`, `recording_active`, `playback_active`, `not_playing`, `unknown_episode`, `episode_incompatible`, `seek_unsupported`, `save_failed`, `hardware_disabled`, `hardware_unsupported`, `hardware_error`, `not_on_hardware`, `unknown_task`, `task_unavailable`, `busy`, `no_task`, `task_active`, `collision` |

`last_cmd_seq` is the seq of the last motion command applied by the runtime for the current
controlling client; the frontend uses it to measure command→state latency.

## REST

* `GET /api/robots` — registry summary.
* `GET /api/scenes`
* `GET /api/backends`: `{mujoco: {available}, hardware: {robot_id, available, reason, bus, untested}}`.
* `GET /api/tasks` — task specs and the robots each supports.
* `GET /api/robots/{id}/scenes/{scene}/model` — bodies, geoms (body-relative pose, rgba, group), mesh table.
* Cameras: `GET /api/cameras/{camera}.png?w=&h=` renders the current simulation state (PNG);
  `GET /api/episodes/{id}/frames/{camera}.png?i=&w=&h=` renders recorded tick `i`. Capabilities list
  `cameras` and `camera_resolution` `[width, height]`; sizes are limited to 1–1024 px.
* Episodes: `GET /api/episodes`, `GET/PATCH/DELETE /api/episodes/{id}`, `GET /api/episodes/{id}/trajectory`, `GET /api/episodes/{id}/export.json`, `GET /api/episodes/{id}/export.npz` — see [docs/EPISODES.md](../../docs/EPISODES.md).
* `GET /api/robots/{id}/scenes/{scene}/meshes.bin` — `float32[vert_floats]` then `uint32[face_ints]`, little endian.

## Versioning

Breaking changes bump the minor version while < 1.0. Server rejects mismatched `hello.protocol`.
