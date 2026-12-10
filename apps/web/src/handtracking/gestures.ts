// Hand geometry from MediaPipe's 21 landmarks (normalised image coordinates, x right,
// y down, both in [0, 1]). All ratios are scale-free: divided by the palm size.
// Image x is multiplied by the aspect ratio so distances are isotropic (units of image height).

export interface Landmark {
  x: number
  y: number
  z: number
}

export const WRIST = 0
export const THUMB_TIP = 4
export const INDEX_MCP = 5
export const INDEX_TIP = 8
export const MIDDLE_MCP = 9
export const MIDDLE_TIP = 12
export const RING_MCP = 13
export const RING_TIP = 16
export const PINKY_MCP = 17
export const PINKY_TIP = 20

const dist = (a: Landmark, b: Landmark, aspect: number) => Math.hypot((a.x - b.x) * aspect, a.y - b.y)

/** Palm centre in (x * aspect, y) image-height units. */
export function palmCenter(lm: Landmark[], aspect: number): [number, number] {
  const ids = [WRIST, INDEX_MCP, MIDDLE_MCP, RING_MCP, PINKY_MCP]
  let x = 0
  let y = 0
  for (const i of ids) {
    x += lm[i].x * aspect
    y += lm[i].y
  }
  return [x / ids.length, y / ids.length]
}

/** Palm size: mean side of the wrist / index-MCP / pinky-MCP triangle (insensitive to finger flexion). */
export function palmSize(lm: Landmark[], aspect: number): number {
  return (dist(lm[WRIST], lm[INDEX_MCP], aspect) + dist(lm[WRIST], lm[PINKY_MCP], aspect) + dist(lm[INDEX_MCP], lm[PINKY_MCP], aspect)) / 3
}

/** Thumb-tip to index-tip distance / palm size (~0.1–0.2 touching, >0.6 open). */
export function pinchRatio(lm: Landmark[], aspect: number): number {
  return dist(lm[THUMB_TIP], lm[INDEX_TIP], aspect) / palmSize(lm, aspect)
}

/** Mean fingertip-to-wrist distance / palm size (index..pinky); drops sharply in a fist. */
export function extensionRatio(lm: Landmark[], aspect: number): number {
  const s = palmSize(lm, aspect)
  const tips = [INDEX_TIP, MIDDLE_TIP, RING_TIP, PINKY_TIP]
  return tips.reduce((acc, i) => acc + dist(lm[i], lm[WRIST], aspect), 0) / (tips.length * s)
}

/** Two-threshold switch: turns on below `on`, off above `off` (on < off). */
export class Hysteresis {
  state: boolean
  private readonly on: number
  private readonly off: number
  constructor(on: number, off: number, initial = false) {
    if (!(on < off)) throw new Error('hysteresis requires on < off')
    this.on = on
    this.off = off
    this.state = initial
  }
  update(v: number): boolean {
    if (this.state && v > this.off) this.state = false
    else if (!this.state && v < this.on) this.state = true
    return this.state
  }
}
