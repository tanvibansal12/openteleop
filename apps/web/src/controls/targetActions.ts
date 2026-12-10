import { useTeleop } from '../stores/teleop'
import { streamTarget } from '../workspace/targetSender'
import type { InputSource, QuatWXYZ, Vec3 } from '../networking/protocol'

/** Re-initialise the operator target at the *measured* end-effector pose. */
export function snapTargetToEe(): void {
  const s = useTeleop.getState()
  if (s.state) s.setTarget([...s.state.ee.pos] as Vec3, [...s.state.ee.quat] as QuatWXYZ, true)
}

/** Translate the target by `delta` metres along world `axis` and stream it. */
export function jog(axis: number, delta: number, source: InputSource = 'jog'): void {
  const s = useTeleop.getState()
  if (!s.target || !s.state?.armed) return
  const p = [...s.target.pos] as Vec3
  p[axis] += delta
  s.setTarget(p, s.target.quat, true)
  streamTarget(source)
}
