// OpenTeleop wire protocol v0.1 — mirrors backend/openteleop/api/protocol.py.
// SI units. World frame: +Z up, right-handed. Quaternions are (w, x, y, z).
export const PROTOCOL_VERSION = '0.1'

export type Vec3 = [number, number, number]
export type QuatWXYZ = [number, number, number, number]

export interface JointInfo {
  name: string
  type: 'revolute' | 'prismatic'
  lower: number
  upper: number
  max_velocity: number
}

export interface Capabilities {
  robot_id: string
  display_name: string
  description: string
  source: string
  license: string
  backend: string
  simulated: boolean
  scene: string
  topology: string
  control_modes: string[]
  ik_mode: 'position' | 'pose'
  ee_site: string
  ee_body: string
  home: number[]
  joints: JointInfo[]
  gripper: { joints: string[]; home: number } | null
  workspace: { min: Vec3; max: Vec3 }
  sensors: string[]
  optional: string[]
  notes: string[]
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
  target_pos: Vec3
  target_quat: QuatWXYZ | null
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
  gripper: { q: number[]; cmd: number; goal: number }
  ee: { pos: Vec3; quat: QuatWXYZ }
  ik: IkInfo | null
  contacts: number
  bodies: number[] // nbody * 7: px py pz qw qx qy qz
}

export type ServerMsg =
  | { type: 'welcome'; protocol: string; client_id: number; capabilities: Capabilities }
  | { type: 'robot_loaded'; capabilities: Capabilities }
  | { type: 'reset_done'; seq: number }
  | { type: 'pong'; seq: number; client_time: number; server_time: number }
  | { type: 'error'; code: string; message: string; seq?: number }
  | { type: 'warning'; code: string; seq?: number }
  | StateMsg

export type ClientCommand =
  | { type: 'hello'; protocol: string }
  | { type: 'ping'; client_time: number }
  | { type: 'select_robot'; robot_id: string; scene: string }
  | { type: 'set_armed'; armed: boolean }
  | { type: 'joint_targets'; targets: Record<string, number> }
  | { type: 'cartesian_target'; frame: 'world'; position: Vec3; quaternion: QuatWXYZ | null }
  | { type: 'gripper'; opening: number }
  | { type: 'reset' }
  | { type: 'stop' }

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
