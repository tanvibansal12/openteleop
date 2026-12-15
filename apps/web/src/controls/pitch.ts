import type { QuatWXYZ } from '../networking/protocol'

/** Elevation [rad] of EE-frame column `axis` (quaternion w,x,y,z): asin of its world-z component. */
export function pitchOf(q: QuatWXYZ, axis: number): number {
  const [w, x, y, z] = q
  // Third row of the rotation matrix: R[2][axis].
  const row = [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]
  return Math.asin(Math.max(-1, Math.min(1, row[axis])))
}
