// Saved waypoint lists: a small versioned JSON format, parsed strictly. Positions are in the
// robot's world frame, so a list only loads on the robot it was made for. Loading never moves the
// robot: Run re-checks the whole path (IK + collisions) on the server like any other run.
import type { GripperAction, WaypointDraft } from '../stores/teleop'
import type { QuatWXYZ, Vec3 } from '../networking/protocol'

export const WAYPOINT_FORMAT = 'openteleop.waypoints/1'
export const MAX_PER_ARM = 50 // as the protocol
export const MAX_SPEED = 0.2 // m/s, as the panel slider

export interface WaypointFile {
  format: typeof WAYPOINT_FORMAT
  robot_id: string
  saved: string // ISO time
  speed: number
  waypoints: { arm: string; position: Vec3; quaternion: QuatWXYZ; approach_pitch?: number; gripper: GripperAction }[]
}

export type LoadedWaypoint = Omit<WaypointDraft, 'id'>

export function toWaypointFile(robotId: string, speed: number, waypoints: WaypointDraft[], now = new Date()): WaypointFile {
  return {
    format: WAYPOINT_FORMAT,
    robot_id: robotId,
    saved: now.toISOString(),
    speed,
    waypoints: waypoints.map((w) => ({
      arm: w.arm,
      position: [...w.pos],
      quaternion: [...w.quat],
      ...(w.pitch !== undefined ? { approach_pitch: w.pitch } : {}),
      gripper: w.gripper,
    })),
  }
}

const finiteVec = (v: unknown, n: number): v is number[] =>
  Array.isArray(v) && v.length === n && v.every((x) => typeof x === 'number' && Number.isFinite(x))

/** Validate a parsed file for this robot. Throws an Error naming the first problem. */
export function parseWaypointFile(data: unknown, robotId: string, arms: string[]): { speed: number; waypoints: LoadedWaypoint[] } {
  if (typeof data !== 'object' || data === null) throw new Error('not a waypoint file')
  const f = data as Partial<WaypointFile>
  if (f.format !== WAYPOINT_FORMAT) throw new Error(`unsupported format ${JSON.stringify(f.format)} (expected ${WAYPOINT_FORMAT})`)
  if (f.robot_id !== robotId) throw new Error(`made for ${String(f.robot_id)}, not ${robotId}: positions are robot-specific`)
  if (!Array.isArray(f.waypoints) || f.waypoints.length === 0) throw new Error('no waypoints')
  const perArm: Record<string, number> = {}
  const waypoints = f.waypoints.map((w, i): LoadedWaypoint => {
    const n = i + 1
    if (typeof w !== 'object' || w === null) throw new Error(`waypoint ${n} is not an object`)
    if (!arms.includes(w.arm)) throw new Error(`waypoint ${n}: unknown arm ${JSON.stringify(w.arm)}`)
    if ((perArm[w.arm] = (perArm[w.arm] ?? 0) + 1) > MAX_PER_ARM) throw new Error(`more than ${MAX_PER_ARM} waypoints for arm ${w.arm}`)
    if (!finiteVec(w.position, 3)) throw new Error(`waypoint ${n}: position must be 3 finite numbers`)
    if (!finiteVec(w.quaternion, 4)) throw new Error(`waypoint ${n}: quaternion must be 4 finite numbers`)
    const norm = Math.hypot(...w.quaternion)
    if (norm < 1e-6) throw new Error(`waypoint ${n}: zero quaternion`)
    if (!['none', 'open', 'close'].includes(w.gripper)) throw new Error(`waypoint ${n}: gripper must be none, open or close`)
    const p = w.approach_pitch
    if (p !== undefined && !(typeof p === 'number' && Number.isFinite(p) && Math.abs(p) <= Math.PI / 2 + 1e-9)) {
      throw new Error(`waypoint ${n}: approach_pitch must be within ±90°`)
    }
    return {
      arm: w.arm,
      pos: [...w.position] as Vec3,
      quat: w.quaternion.map((x) => x / norm) as QuatWXYZ,
      gripper: w.gripper,
      ...(p !== undefined ? { pitch: p } : {}),
    }
  })
  const s = f.speed
  const speed = typeof s === 'number' && Number.isFinite(s) && s > 0 && s <= MAX_SPEED ? s : 0.05
  return { speed, waypoints }
}

// ---- named saves in browser storage, per robot --------------------------------------------

const key = (robotId: string) => `openteleop.waypoints.${robotId}`

export function savedLists(robotId: string, store: Storage = localStorage): Record<string, WaypointFile> {
  try {
    const v: unknown = JSON.parse(store.getItem(key(robotId)) ?? '{}')
    return typeof v === 'object' && v !== null && !Array.isArray(v) ? (v as Record<string, WaypointFile>) : {}
  } catch {
    return {} // corrupt entry: treat as empty rather than break the panel
  }
}

export function saveList(robotId: string, name: string, file: WaypointFile, store: Storage = localStorage): void {
  store.setItem(key(robotId), JSON.stringify({ ...savedLists(robotId, store), [name]: file }))
}

export function deleteList(robotId: string, name: string, store: Storage = localStorage): void {
  const all = savedLists(robotId, store)
  delete all[name]
  store.setItem(key(robotId), JSON.stringify(all))
}
