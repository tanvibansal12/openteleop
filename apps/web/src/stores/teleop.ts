import { create } from 'zustand'
import type { ConnStatus } from '../networking/connection'
import type { Capabilities, ClientCommand, EpisodeSummary, RobotSummary, StateMsg, TaskSummary, Trajectory, Vec3, QuatWXYZ } from '../networking/protocol'

export type ControlMode = 'direct' | 'joint' | 'cartesian' | 'webcam'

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
  state: StateMsg | null
  mode: ControlMode
  showCollision: boolean
  /** True while the operator drags the EE directly (orbit camera is suspended). */
  eeDragging: boolean
  /** Operator's Cartesian target (world frame). Null until initialised from the EE pose. */
  target: { pos: Vec3; quat: QuatWXYZ } | null
  targetVersion: number // bumped when the target is set programmatically (gizmo re-syncs)
  log: LogEntry[]
  episodes: EpisodeSummary[]
  tasks: TaskSummary[]
  /** Episode whose trajectory is shown (path in 3D, joint plot). */
  selectedEpisode: string | null
  trajectory: Trajectory | null
  send: (cmd: ClientCommand) => number | null
  set: (p: Partial<TeleopState>) => void
  pushLog: (level: LogEntry['level'], text: string) => void
  addRtt: (ms: number) => void
  addCmdLatency: (ms: number) => void
  setTarget: (pos: Vec3, quat: QuatWXYZ, programmatic: boolean) => void
}

export const useTeleop = create<TeleopState>((set, get) => ({
  status: 'connecting',
  rttMs: null,
  cmdLatencyMs: null,
  robots: [],
  caps: null,
  state: null,
  mode: 'direct',
  showCollision: false,
  eeDragging: false,
  target: null,
  targetVersion: 0,
  log: [],
  episodes: [],
  tasks: [],
  selectedEpisode: null,
  trajectory: null,
  send: () => null,
  set: (p) => set(p),
  pushLog: (level, text) => set({ log: [...get().log.slice(-199), { t: Date.now(), level, text }] }),
  addRtt: (ms) => set({ rttMs: ewma(get().rttMs, ms) }),
  addCmdLatency: (ms) => set({ cmdLatencyMs: ewma(get().cmdLatencyMs, ms) }),
  setTarget: (pos, quat, programmatic) =>
    set({ target: { pos, quat }, targetVersion: programmatic ? get().targetVersion + 1 : get().targetVersion }),
}))

// Dev-only handle for debugging and browser-driven verification.
if (import.meta.env.DEV) (window as unknown as { __teleop: typeof useTeleop }).__teleop = useTeleop
