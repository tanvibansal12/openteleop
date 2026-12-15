import type { QuatWXYZ, Vec3 } from '../networking/protocol'

/** Below this horizontal distance from the base axis [m] the azimuth is ill-conditioned: no turn. */
export const MIN_RADIUS = 0.03

/**
 * Turn a target orientation with the arm's azimuth when the target is translated.
 *
 * A pose target that keeps a fixed *world* orientation while it moves sideways makes the waist
 * rotate and the wrist counter-rotate by the same angle (measured on ALOHA: 238 deg of joint
 * travel for a 10 cm sideways drag). Operators expect the gripper to swing with the arm, i.e.
 * the orientation held fixed in the frame that turns about the vertical base axis. So:
 *   dpsi = azimuth(next) - azimuth(prev)   (about the vertical through `pivot`, wrapped to +-pi)
 *   q'   = Rz(dpsi) * q                     (world-frame pre-multiplication)
 */
export function followYaw(pivot: Vec3 | null, prev: Vec3, next: Vec3, quat: QuatWXYZ): QuatWXYZ {
  if (!pivot) return quat
  const px = prev[0] - pivot[0], py = prev[1] - pivot[1]
  const nx = next[0] - pivot[0], ny = next[1] - pivot[1]
  if (Math.hypot(px, py) < MIN_RADIUS || Math.hypot(nx, ny) < MIN_RADIUS) return quat
  let d = Math.atan2(ny, nx) - Math.atan2(py, px)
  if (d > Math.PI) d -= 2 * Math.PI
  else if (d < -Math.PI) d += 2 * Math.PI
  if (d === 0) return quat
  const c = Math.cos(d / 2), s = Math.sin(d / 2) // Rz(d) = (c, 0, 0, s)
  const [w, x, y, z] = quat
  const out: QuatWXYZ = [c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w]
  const n = Math.hypot(...out)
  return [out[0] / n, out[1] / n, out[2] / n, out[3] / n]
}
