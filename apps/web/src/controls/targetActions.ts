import { useTeleop, type WaypointDraft } from '../stores/teleop'
import { streamTarget } from '../workspace/targetSender'
import type { InputSource, QuatWXYZ, Vec3 } from '../networking/protocol'
import { pitchOf } from './pitch'

/** Re-initialise operator targets at the *measured* end-effector poses (one arm, or all). */
export function snapTargetToEe(arm?: string): void {
  const s = useTeleop.getState()
  if (!s.state) return
  for (const ee of s.state.ee) {
    if (arm !== undefined && ee.arm !== arm) continue
    const axis = s.caps?.arms.find((a) => a.id === ee.arm)?.approach_axis ?? null
    s.set({
      targets: {
        ...useTeleop.getState().targets,
        [ee.arm]: { pos: [...ee.pos] as Vec3, quat: [...ee.quat] as QuatWXYZ, ...(axis !== null ? { pitch: pitchOf(ee.quat, axis) } : {}) },
      },
      targetVersion: useTeleop.getState().targetVersion + 1,
    })
  }
}

/** Set (absolute) or change (relative) the selected arm's commanded gripper pitch and stream it. */
export function setPitch(value: number, relative: boolean, source: InputSource = 'jog'): void {
  const s = useTeleop.getState()
  const arm = s.selectedArm
  const t = s.targets[arm]
  const armCaps = s.caps?.arms.find((a) => a.id === arm)
  if (!t || !s.state?.armed || !armCaps || armCaps.approach_axis === null) return
  const base = t.pitch ?? 0
  const p = Math.max(-Math.PI / 2, Math.min(Math.PI / 2, relative ? base + value : value))
  s.set({ targets: { ...s.targets, [arm]: { ...t, pitch: p } } })
  streamTarget(source, arm)
}

/** Measured EE pose of one arm, if known. */
export function eeOf(arm: string): { pos: Vec3; quat: QuatWXYZ } | undefined {
  return useTeleop.getState().state?.ee.find((e) => e.arm === arm)
}

/** Translate the selected arm's target by `delta` metres along world `axis` and stream it. */
export function jog(axis: number, delta: number, source: InputSource = 'jog'): void {
  const s = useTeleop.getState()
  const arm = s.selectedArm
  const t = s.targets[arm]
  if (!t || !s.state?.armed) return
  const p = [...t.pos] as Vec3
  p[axis] += delta
  s.moveTarget(arm, p, t.quat, true)
  streamTarget(source, arm)
}

/** Step a joint that Cartesian IK leaves alone (e.g. SO-101 wrist roll) by `delta` rad. */
export function stepLockedJoint(delta: number, source: InputSource = 'jog'): void {
  const s = useTeleop.getState()
  const armCaps = s.caps?.arms.find((a) => a.id === s.selectedArm)
  const name = armCaps?.ik_locked_joints[0]
  if (!name || !s.state?.armed || !s.caps) return
  const i = s.caps.joints.findIndex((j) => j.name === name)
  if (i < 0) return
  const lim = s.caps.joints[i]
  // Repeated presses arrive faster than telemetry: accumulate on the last value sent.
  const now = performance.now()
  const prev = lastLocked[name]
  const base = prev && now - prev.t < 500 ? prev.v : s.state.q_goal[i]
  const v = Math.max(lim.lower, Math.min(lim.upper, base + delta))
  lastLocked[name] = { v, t: now }
  s.send({ type: 'joint_targets', targets: { [name]: v }, source })
  // The gripper point is off the roll axis: re-solve the target so it stays where it was.
  if (s.targets[s.selectedArm]) streamTarget(source, s.selectedArm)
}

const lastLocked: Record<string, { v: number; t: number }> = {}

let nextWaypointId = 1

/** Fresh id for a waypoint draft (React key; never sent). */
export function newWaypointId(): number {
  return nextWaypointId++
}

/** Append the selected arm's cursor (its current target) as a waypoint. */
export function addWaypointFromCursor(): void {
  const s = useTeleop.getState()
  const arm = s.selectedArm
  const t = s.targets[arm]
  if (!t) return
  const wp: WaypointDraft = { id: newWaypointId(), arm, pos: [...t.pos], quat: [...t.quat], gripper: 'none', ...(t.pitch !== undefined ? { pitch: t.pitch } : {}) }
  s.set({ waypoints: [...s.waypoints, wp], trajError: null })
}
