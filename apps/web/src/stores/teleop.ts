import { create } from 'zustand'
import type { ConnStatus } from '../networking/connection'
import type { Capabilities, ClientCommand, EpisodeSummary, RobotSummary, StateMsg, TaskSummary, Trajectory, Vec3, QuatWXYZ } from '../networking/protocol'

export interface Target {
  pos: Vec3
  quat: QuatWXYZ
}

export type ControlMode = 'direct' | 'joint' | 'cartesian' | 'webcam' | 'gamepad'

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
  send: (cmd: ClientCommand) => number | null
  set: (p: Partial<TeleopState>) => void
  pushLog: (level: LogEntry['level'], text: string) => void
  addRtt: (ms: number) => void
  addCmdLatency: (ms: number) => void
  setTarget: (arm: string, pos: Vec3, quat: QuatWXYZ, programmatic: boolean) => void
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
  targets: {},
  targetVersion: 0,
  selectedArm: 'arm',
  log: [],
  episodes: [],
  tasks: [],
  selectedEpisode: null,
  trajectory: null,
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
      targets: { ...get().targets, [arm]: { pos, quat } },
      targetVersion: programmatic ? get().targetVersion + 1 : get().targetVersion,
    }),
}))

// Dev-only handle for debugging and browser-driven verification.
if (import.meta.env.DEV) (window as unknown as { __teleop: typeof useTeleop }).__teleop = useTeleop
