import type { JointInfo } from '../networking/protocol'

export const RAD2DEG = 180 / Math.PI

/** Display value for a joint: degrees for revolute, millimetres for prismatic. */
export function fmtJoint(j: Pick<JointInfo, 'type'>, v: number, digits = 1): string {
  return j.type === 'revolute' ? `${(v * RAD2DEG).toFixed(digits)}°` : `${(v * 1000).toFixed(digits)} mm`
}

export const fmtMm = (m: number, d = 1) => `${(m * 1000).toFixed(d)}`

/** (w,x,y,z) -> intrinsic ZYX roll/pitch/yaw [rad]. */
export function quatToRpy([w, x, y, z]: number[]): [number, number, number] {
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
  const sp = Math.max(-1, Math.min(1, 2 * (w * y - z * x)))
  const pitch = Math.asin(sp)
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
  return [roll, pitch, yaw]
}

export function throttle<A extends unknown[]>(fn: (...a: A) => void, ms: number): (...a: A) => void {
  let last = 0
  let t: number | undefined
  let pending: A | null = null
  return (...a: A) => {
    const now = performance.now()
    pending = a
    window.clearTimeout(t)
    if (now - last >= ms) {
      last = now
      fn(...a)
      pending = null
    } else {
      t = window.setTimeout(() => {
        last = performance.now()
        if (pending) fn(...pending)
        pending = null
      }, ms - (now - last))
    }
  }
}
