import { create } from 'zustand'
import type { ConnStatus } from '../networking/connection'
import { followYaw } from '../controls/yawFollow'
import type { Capabilities, ClientCommand, EpisodeSummary, RobotSummary, StateMsg, TaskSummary, Trajectory, Vec3, QuatWXYZ } from '../networking/protocol'

export interface Target {
  pos: Vec3
  quat: QuatWXYZ
  /** Position-only arms with an approach axis: commanded gripper pitch [rad], held by the IK. */
  pitch?: number
}

export type ControlMode = 'direct' | 'joint' | 'cartesian' | 'webcam' | 'gamepad' | 'trajectory'

export type GripperAction = 'none' | 'open' | 'close'

export interface WaypointDraft {
  id: number
  arm: string
  pos: Vec3
  quat: QuatWXYZ
  pitch?: number
  gripper: GripperAction
}

export interface LogEntry {
  t: number
  level: 'info' | 'warn' | 'error'
  text: string
}

/** Smoothed measurement (EWMA) so the readout is legible without hiding spikes entirely. */
const ewma = (prev: number | null, x: number, a = 0.2) => (prev === null ? x : prev + a * (x - prev))

interface TeleopState {
  status: ConnStatus
  rttMs: number | null
  cmdLatencyMs: number | null
  robots: RobotSummary[]
  caps: Capabilities | null
  /** This window's connection id (from welcome); compared with state.owner. */
  clientId: number | null
  state: StateMsg | null
  mode: ControlMode
  showCollision: boolean
  /** True while the operator drags the EE directly (orbit camera is suspended). */
  eeDragging: boolean
  /** Operator's Cartesian target per arm (world frame); absent until initialised from the EE pose. */
  targets: Record<string, Target>
  targetVersion: number // bumped when a target is set programmatically (gizmos re-sync)
  /** Arm that keyboard, jog, webcam, gamepad and the side panels act on. */
  selectedArm: string
  log: LogEntry[]
  episodes: EpisodeSummary[]
  tasks: TaskSummary[]
  /** Episode whose trajectory is shown (path in 3D, joint plot). */
  selectedEpisode: string | null
  trajectory: Trajectory | null
  /** Waypoint trajectory mode: the drafted waypoints, speed [m/s] and the last validation error. */
  waypoints: WaypointDraft[]
  trajSpeed: number
  trajError: string | null
  send: (cmd: ClientCommand) => number | null
  set: (p: Partial<TeleopState>) => void
  pushLog: (level: LogEntry['level'], text: string) => void
  addRtt: (ms: number) => void
  addCmdLatency: (ms: number) => void
  setTarget: (arm: string, pos: Vec3, quat: QuatWXYZ, programmatic: boolean) => void
  /** Translate an operator target: like setTarget, but the orientation turns with the arm's
   *  azimuth (followYaw). Returns the orientation actually set. */
  moveTarget: (arm: string, pos: Vec3, quat: QuatWXYZ, programmatic: boolean) => QuatWXYZ
}

export const useTeleop = create<TeleopState>((set, get) => ({
  status: 'connecting',
  rttMs: null,
  cmdLatencyMs: null,
  robots: [],
  caps: null,
  clientId: null,
  state: null,
  mode: 'direct',
  showCollision: false,
  eeDragging: false,
  targets: {},
  targetVersion: 0,
  selectedArm: 'arm',
  log: [],
  episodes: [],
  tasks: [],
  selectedEpisode: null,
  trajectory: null,
  waypoints: [],
  trajSpeed: 0.05,
  trajError: null,
  send: () => null,
  set: (p) => set(p),
  pushLog: (level, text) => {
    // Collapse bursts of the same message (e.g. a slider dragged into a refused collision).
    const log = get().log
    const last = log[log.length - 1]
    if (last && last.level === level && (last.text === text || last.text.startsWith(text + ' ×'))) {
      const n = last.text === text ? 2 : Number(last.text.slice(text.length + 2)) + 1
      set({ log: [...log.slice(0, -1), { t: Date.now(), level, text: `${text} ×${n}` }] })
      return
    }
    set({ log: [...log.slice(-199), { t: Date.now(), level, text }] })
  },
  addRtt: (ms) => set({ rttMs: ewma(get().rttMs, ms) }),
  addCmdLatency: (ms) => set({ cmdLatencyMs: ewma(get().cmdLatencyMs, ms) }),
  setTarget: (arm, pos, quat, programmatic) =>
    set({
      targets: { ...get().targets, [arm]: { ...get().targets[arm], pos, quat } },
      targetVersion: programmatic ? get().targetVersion + 1 : get().targetVersion,
    }),
  moveTarget: (arm, pos, quat, programmatic) => {
    const s = get()
    const prev = s.targets[arm]
    const pivot = s.caps?.arms.find((a) => a.id === arm)?.yaw_pivot ?? null
    const q = prev ? followYaw(pivot, prev.pos, pos, quat) : quat
    s.setTarget(arm, pos, q, programmatic)
    return q
  },
}))

// Dev-only handle for debugging and browser-driven verification.
if (import.meta.env.DEV) (window as unknown as { __teleop: typeof useTeleop }).__teleop = useTeleop

/** True unless another window holds control (owner null = first command claims it). */
export function hasControl(s: { state: StateMsg | null; clientId: number | null }): boolean {
  const owner = s.state?.owner ?? null
  return owner === null || owner === s.clientId
}
