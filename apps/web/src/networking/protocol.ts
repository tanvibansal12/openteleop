// Wire protocol types. The WebSocket messages (both directions) are GENERATED from the Python
// models into ./protocol.gen.ts (backend/openteleop/api/codegen.py; CI fails if it is stale);
// this file re-exports them and adds frontend-only types (REST payloads, input-source names).
// SI units. World frame: +Z up, right-handed. Quaternions are (w, x, y, z).
import type { ClientMessage, PlaybackStart, RecordStop, ServerMessage, TrajectoryWaypointMsg } from './protocol.gen'

export { PROTOCOL_VERSION } from './protocol.gen'
export type {
  ArmCaps,
  Capabilities,
  ControlCaps,
  EePose,
  EpisodeSummary,
  GripperCaps,
  GripperState,
  HardwareCaps,
  IkInfo,
  JointInfo,
  PlaybackStatus,
  RecordingStatus,
  StateMsg,
  TaskState,
  Timing,
  TrajectoryStatus,
  Workspace,
  ClientMessage,
  ServerMessage,
} from './protocol.gen'

export type Vec3 = [number, number, number]
export type QuatWXYZ = [number, number, number, number]

export type Outcome = NonNullable<RecordStop['outcome']>
export type PlaybackMode = PlaybackStart['mode']
export type TrajectoryWaypoint = TrajectoryWaypointMsg
export type ServerMsg = ServerMessage

/** A client message without `seq`: the connection numbers each command it sends. */
export type ClientCommand = ClientMessage extends infer M ? (M extends unknown ? Omit<M, 'seq'> : never) : never

export interface TaskSummary {
  id: string
  title: string
  description: string
  scene: string
  time_limit_s: number
  robots: string[]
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

export type InputSource = 'gizmo' | 'ee_drag' | 'keyboard' | 'jog' | 'joint_slider' | 'joint_home' | 'gripper_ui' | 'webcam' | 'gamepad'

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

