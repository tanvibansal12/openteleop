import { useTeleop } from '../stores/teleop'
import { streamTarget } from '../workspace/targetSender'
import type { InputSource, QuatWXYZ, Vec3 } from '../networking/protocol'

/** Re-initialise operator targets at the *measured* end-effector poses (one arm, or all). */
export function snapTargetToEe(arm?: string): void {
  const s = useTeleop.getState()
  if (!s.state) return
  for (const ee of s.state.ee) {
    if (arm === undefined || ee.arm === arm) s.setTarget(ee.arm, [...ee.pos] as Vec3, [...ee.quat] as QuatWXYZ, true)
  }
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
  s.setTarget(arm, p, t.quat, true)
  streamTarget(source, arm)
}
