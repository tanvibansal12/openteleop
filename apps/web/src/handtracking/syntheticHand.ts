// Synthetic 21-landmark hand for tests (MediaPipe topology, normalised image coords).
// Geometry is a plausible 2D caricature, not an anatomical model.
import type { Landmark } from './gestures'

export interface HandPose {
  cx: number // palm centre, normalised image x
  cy: number // palm centre, normalised image y
  size: number // scale (image-height units)
  aspect?: number
  pinch?: boolean // thumb tip on index tip
  fist?: boolean // fingertips curled onto the palm
}

// Offsets in palm units, y down. Index order = MediaPipe landmark ids.
const OPEN: [number, number][] = [
  [0, 0.9], // 0 wrist
  [-0.35, 0.7], [-0.6, 0.5], [-0.8, 0.35], [-0.95, 0.2], // 1-4 thumb
  [-0.4, 0], [-0.43, -0.4], [-0.45, -0.7], [-0.46, -0.95], // 5-8 index
  [-0.13, -0.05], [-0.14, -0.5], [-0.15, -0.8], [-0.15, -1.05], // 9-12 middle
  [0.13, 0], [0.14, -0.4], [0.15, -0.7], [0.15, -0.95], // 13-16 ring
  [0.4, 0.05], [0.42, -0.25], [0.44, -0.5], [0.45, -0.7], // 17-20 pinky
]

export function syntheticHand(p: HandPose): Landmark[] {
  const aspect = p.aspect ?? 4 / 3
  const pts = OPEN.map(([x, y]) => [x, y] as [number, number])
  if (p.fist) {
    for (const tip of [8, 12, 16, 20]) pts[tip] = [pts[tip - 3][0], pts[tip - 3][1] + 0.25]
    for (const mid of [6, 7, 10, 11, 14, 15, 18, 19]) pts[mid] = [pts[mid][0], -0.15]
  }
  if (p.pinch) pts[4] = [pts[8][0] + 0.05, pts[8][1] + 0.05]
  // Palm centre of the template (mean of 0,5,9,13,17) so (cx, cy) is the true palm centre.
  const ids = [0, 5, 9, 13, 17]
  const mx = ids.reduce((a, i) => a + pts[i][0], 0) / ids.length
  const my = ids.reduce((a, i) => a + pts[i][1], 0) / ids.length
  return pts.map(([x, y]) => ({ x: p.cx + ((x - mx) * p.size) / aspect, y: p.cy + (y - my) * p.size, z: 0 }))
}
