// OpenTeleop wire protocol v0.1 — mirrors backend/openteleop/api/protocol.py.
// SI units. World frame: +Z up, right-handed. Quaternions are (w, x, y, z).
export const PROTOCOL_VERSION = '0.7'

export type Vec3 = [number, number, number]
export type QuatWXYZ = [number, number, number, number]

export interface JointInfo {
  name: string
  type: 'revolute' | 'prismatic'
  lower: number
  upper: number
  max_velocity: number
}

export interface ArmCaps {
  id: string
  joints: string[]
  home: number[]
  ik_mode: 'position' | 'pose'
  ee_site: string
  ee_body: string
  gripper: { joints: string[]; home: number } | null
  /** World point on the arm's vertical base axis; null if the first joint is not vertical. */
  yaw_pivot: Vec3 | null
  /** Position-only arms: EE-site frame column along the gripper (pitch is commandable), else null. */
  approach_axis: number | null
  /** "Top-down" pitch preset [rad] for approach_axis arms. */
  top_down_pitch: number | null
  /** Joints Cartesian IK never moves (e.g. SO-101 wrist roll); set via joint targets. */
  ik_locked_joints: string[]
}

export interface Capabilities {
  robot_id: string
  display_name: string
  description: string
  source: string
  license: string
  backend: string
  simulated: boolean
  hardware: { untested: boolean; optional: string[] } | null
  scene: string
  topology: string
  control_modes: string[]
  arms: ArmCaps[] // one per end effector; joints[] below is all arms, flat, in arm order
  home: number[]
  joints: JointInfo[]
  workspace: { min: Vec3; max: Vec3 }
  sensors: string[]
  optional: string[]
  notes: string[]
  cameras: string[]
  camera_resolution: [number, number] // [width, height] px
  timing: { physics_dt: number; control_dt: number }
}

export interface IkInfo {
  seq: number
  status: 'converged' | 'unreachable' | 'invalid'
  position_error: number
  orientation_error: number
  iterations: number
  at_joint_limit: boolean
  workspace_clamped: boolean
  collision: string | null // set when the move was refused (goal unchanged)
  target_pos: Vec3
  target_quat: QuatWXYZ | null
}

export type Outcome = 'success' | 'failure' | 'unlabeled'
export type PlaybackMode = 'state' | 'command'

export interface PlaybackStatus {
  episode_id: string
  mode: PlaybackMode
  t: number
  duration: number
  index: number
  paused: boolean
  done: boolean
  max_q_divergence: number | null
  max_object_divergence: number | null
}

export interface TaskSummary {
  id: string
  title: string
  description: string
  scene: string
  time_limit_s: number
  robots: string[]
}

export interface TaskState {
  task_id: string
  title: string
  description: string
  status: 'running' | 'success' | 'failure'
  end_reason: string | null
  elapsed: number
  time_limit: number
  checks: Record<string, boolean> // in_zone, resting, released, (all_arms)
  arms_contacted: string[]
  seed: number | null // object layout seed; null = default layout
  dwell: number
  dwell_required: number
  episode_id: string | null
}

export interface EpisodeSummary {
  id: string
  robot_id: string
  scene: string
  created: string
  duration_s: number
  n_samples: number
  outcome: Outcome
  task: string
  notes: string
  n_events: number
}

export interface Trajectory {
  t: number[]
  ee_pos: Vec3[][] // [t][arm]
  obs_q: number[][]
  action_q: number[][]
  obs_gripper_q: number[][]
  action_gripper: number[][]
  ik_status: number[][]
  joints: string[]
  arms: string[]
  robot_id: string
  n_samples: number
}

export interface StateMsg {
  type: 'state'
  seq: number
  robot_id: string
  sim_time: number
  server_time: number
  rtf: number
  armed: boolean
  owner: number | null
  last_cmd_seq: number
  control_overruns: number
  q: number[]
  qd: number[]
  q_cmd: number[]
  q_goal: number[]
  gripper: { q: number[]; cmd: number[]; goal: number[] } // cmd/goal per arm
  ee: { arm: string; pos: Vec3; quat: QuatWXYZ }[]
  ik: Record<string, IkInfo> // per arm, only arms that have received a Cartesian target
  contacts: number
  recording: { episode_id: string; duration: number } | null
  playback: PlaybackStatus | null
  task: TaskState | null
  trajectory: TrajectoryStatus | null
  bodies: number[] // nbody * 7: px py pz qw qx qy qz
}

export interface TrajectoryWaypoint {
  position: Vec3
  quaternion?: QuatWXYZ | null
  approach_pitch?: number | null
  /** Gripper opening (0 closed .. 1 open) commanded on arrival. */
  gripper?: number | null
  dwell_s?: number | null
}

export interface TrajectoryStatus {
  arm: string
  status: 'running' | 'done' | 'cancelled'
  reason: string | null
  t: number
  duration: number
  reached: number
  waypoints: number
}

export type ServerMsg =
  | { type: 'welcome'; protocol: string; client_id: number; capabilities: Capabilities }
  | { type: 'robot_loaded'; capabilities: Capabilities }
  | { type: 'reset_done'; seq: number }
  | { type: 'control_changed'; owner: number }
  | { type: 'trajectory_accepted'; seq: number; duration: number }
  | { type: 'pong'; seq: number; client_time: number; server_time: number }
  | { type: 'error'; code: string; message: string; seq?: number }
  | { type: 'warning'; code: string; seq?: number }
  | { type: 'recording_started'; episode_id: string }
  | { type: 'episode_saved'; episode: EpisodeSummary }
  | StateMsg

/** Input-device tag recorded with each action (server pattern: ^[a-z0-9_]+$). */
export type InputSource = 'gizmo' | 'ee_drag' | 'keyboard' | 'jog' | 'joint_slider' | 'joint_home' | 'gripper_ui' | 'webcam' | 'gamepad'

export type ClientCommand =
  | { type: 'hello'; protocol: string }
  | { type: 'ping'; client_time: number }
  | { type: 'select_robot'; robot_id: string; scene: string; backend?: 'mujoco' | 'hardware' }
  | { type: 'set_armed'; armed: boolean }
  | { type: 'joint_targets'; targets: Record<string, number>; source?: InputSource }
  | { type: 'cartesian_target'; frame: 'world'; position: Vec3; quaternion: QuatWXYZ | null; approach_pitch?: number; source?: InputSource; arm?: string }
  | { type: 'gripper'; opening: number; source?: InputSource; arm?: string }
  | { type: 'record_start'; task: string; notes: string; control_mode: string | null }
  | { type: 'record_stop'; outcome: Outcome }
  | { type: 'playback_start'; episode_id: string; mode: PlaybackMode }
  | { type: 'playback_control'; action: 'pause' | 'resume' | 'stop' | 'seek'; t?: number }
  | { type: 'task_start'; task_id: string; seed?: number | null }
  | { type: 'task_abort' }
  | { type: 'reset' }
  | { type: 'stop' }
  | { type: 'take_control' }
  | { type: 'trajectory_run'; arm?: string; speed: number; waypoints: TrajectoryWaypoint[] }
  | { type: 'trajectory_cancel' }

export interface RobotSummary {
  id: string
  display_name: string
  description: string
  topology: string
  control_modes: string[]
  backends: string[]
  license: string
  source: string
}
