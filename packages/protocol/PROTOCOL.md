# OpenTeleop WebSocket protocol — v0.1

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
| `select_robot` | `robot_id`, `scene` | reloads the simulation |
| `set_armed` | `armed` | arming re-initialises goals from measured state |
| `joint_targets` | `targets: {joint: value}` | rad or m; clamped to limits (`warning: joint_limit_clamped`) |
| `cartesian_target` | `frame: "world"`, `position[3]`, `quaternion[4] \| null` | quaternion ignored for position-IK robots |
| `gripper` | `opening ∈ [0,1]` | 0 = closed |
| `reset` | — | deterministic initial state |
| `stop` | — | disarm + hold measured configuration |

Motion commands (`joint_targets`, `cartesian_target`, `gripper`) require the robot to be armed
and the sender to be the controlling client (first client to send a command; released on
disconnect).

## Server → client

| type | fields |
|---|---|
| `welcome` | `protocol`, `client_id`, `capabilities` |
| `robot_loaded` | `capabilities` |
| `state` (30 Hz) | `seq`, `server_time` (ms epoch), `sim_time` (s), `rtf`, `robot_id`, `armed`, `owner`, `last_cmd_seq`, `q`, `qd`, `q_cmd`, `q_goal`, `gripper{q,cmd,goal}`, `ee{pos,quat}`, `ik`, `contacts`, `control_overruns`, `bodies` (flat `nbody × [px,py,pz,qw,qx,qy,qz]`) |
| `pong` | `seq`, `client_time`, `server_time` |
| `reset_done` | `seq` |
| `warning` | `code`, `seq` |
| `error` | `code`, `message`, `seq?` — codes: `invalid_message`, `stale_command`, `rate_limited`, `not_owner`, `not_armed`, `unknown_joint`, `unknown_robot`, `unknown_scene`, `no_gripper`, `non_finite`, `ik_invalid`, `protocol_mismatch`, `watchdog` |

`last_cmd_seq` is the seq of the last motion command applied by the runtime for the current
controlling client; the frontend uses it to measure command→state latency.

## REST

* `GET /api/robots` — registry summary.
* `GET /api/scenes`
* `GET /api/robots/{id}/scenes/{scene}/model` — bodies, geoms (body-relative pose, rgba, group), mesh table.
* `GET /api/robots/{id}/scenes/{scene}/meshes.bin` — `float32[vert_floats]` then `uint32[face_ints]`, little endian.

## Versioning

Breaking changes bump the minor version while < 1.0. Server rejects mismatched `hello.protocol`.
