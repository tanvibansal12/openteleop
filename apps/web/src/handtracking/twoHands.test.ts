import { describe, expect, it } from 'vitest'
import { HandAssigner, FRESH_S, type Detection } from './twoHands'
import { syntheticHand } from './syntheticHand'

const ASPECT = 4 / 3
const DT = 1 / 30
// Raw camera frame: the operator's LEFT hand is at LARGER raw x (shown on the left when mirrored).
const det = (cx: number, cy = 0.5, score = 0.95): Detection => ({ landmarks: syntheticHand({ cx, cy, size: 0.15, aspect: ASPECT }), score })
const cxOf = (d: Detection | null) => (d ? d.landmarks.reduce((a, p) => a + p.x, 0) / d.landmarks.length : null)

describe('HandAssigner', () => {
  it('assigns by side without history: larger raw x is the operator\'s left hand', () => {
    const a = new HandAssigner()
    const out = a.assign([det(0.25), det(0.75)], 0, ASPECT)
    expect(cxOf(out.left)!).toBeGreaterThan(0.6)
    expect(cxOf(out.right)!).toBeLessThan(0.4)
  })

  it('keeps identities when the hands cross the midline gradually', () => {
    const a = new HandAssigner()
    let t = 0
    // Left hand starts at raw x 0.7 and moves to 0.3; right hand moves the other way, in 2 % steps,
    // and passes ~0.05 below so their palms never coincide.
    for (let k = 0; k <= 20; k++) {
      const xl = 0.7 - 0.02 * k
      const xr = 0.3 + 0.02 * k
      const out = a.assign([det(xr, 0.55), det(xl, 0.45)], (t += DT), ASPECT) // order shuffled on purpose
      expect(cxOf(out.left)!).toBeCloseTo(xl, 1)
      expect(cxOf(out.right)!).toBeCloseTo(xr, 1)
    }
  })

  it('a lone hand keeps its identity on the other side of the frame while its track is fresh', () => {
    const a = new HandAssigner()
    let t = 0
    a.assign([det(0.75), det(0.25)], (t += DT), ASPECT)
    // The right hand disappears; the left hand drifts just past the midline.
    for (const x of [0.6, 0.52, 0.47]) {
      const out = a.assign([det(x)], (t += DT), ASPECT)
      expect(out.left).not.toBeNull()
      expect(out.right).toBeNull()
    }
  })

  it('a hand reappearing after its track went stale is sided by position again', () => {
    const a = new HandAssigner()
    let t = 0
    a.assign([det(0.75)], (t += DT), ASPECT) // left
    t += FRESH_S + 0.1 // nothing seen for a while
    const out = a.assign([det(0.25)], t, ASPECT)
    expect(out.right).not.toBeNull()
    expect(out.left).toBeNull()
  })

  it('a far-away lone detection is not glued to a fresh track', () => {
    const a = new HandAssigner()
    let t = 0
    a.assign([det(0.8)], (t += DT), ASPECT) // left hand only
    const out = a.assign([det(0.15)], (t += DT), ASPECT) // left vanished, right appeared far away
    expect(out.right).not.toBeNull()
    expect(out.left).toBeNull()
  })

  it('uses the two most confident detections and ignores invalid ones', () => {
    const a = new HandAssigner()
    const bad: Detection = { landmarks: det(0.5).landmarks.map((p, i) => (i === 3 ? { ...p, x: NaN } : p)), score: 0.99 }
    const out = a.assign([det(0.75, 0.5, 0.9), bad, det(0.5, 0.5, 0.2), det(0.25, 0.5, 0.8)], 0, ASPECT)
    expect(cxOf(out.left)!).toBeCloseTo(0.75, 1)
    expect(cxOf(out.right)!).toBeCloseTo(0.25, 1)
  })
})
