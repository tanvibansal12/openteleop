import { describe, expect, it } from 'vitest'
import { OneEuroFilter } from './oneEuro'
import { Hysteresis, extensionRatio, palmCenter, palmSize, pinchRatio } from './gestures'
import { HandTeleop, type HandEvent, type HandOutput } from './handTeleop'
import { syntheticHand, type HandPose } from './syntheticHand'

const ASPECT = 4 / 3
const DT = 1 / 30
const BASE: HandPose = { cx: 0.5, cy: 0.5, size: 0.2, aspect: ASPECT }

function rng(seed: number) {
  let s = seed
  return () => ((s = (s * 1664525 + 1013904223) % 4294967296) / 4294967296) - 0.5
}

/** Feed `n` frames of a (possibly time-varying) pose; returns all outputs. */
function feed(ht: HandTeleop, clock: { t: number }, n: number, pose: (k: number) => HandPose | null, active = true, score = 0.95): HandOutput[] {
  const outs: HandOutput[] = []
  for (let k = 0; k < n; k++) {
    clock.t += DT
    const p = pose(k)
    outs.push(ht.step({ t: clock.t, landmarks: p ? syntheticHand(p) : null, score, aspect: ASPECT }, active))
  }
  return outs
}
const events = (outs: HandOutput[]) => outs.flatMap((o) => o.events) as HandEvent[]

function calibrated(): { ht: HandTeleop; clock: { t: number } } {
  const ht = new HandTeleop({ scale: 0.5, depthGain: 0.15 })
  const clock = { t: 0 }
  ht.startCalibration()
  const outs = feed(ht, clock, ht.cfg.calibrationFrames, () => BASE)
  expect(events(outs)).toEqual(['calibrated'])
  return { ht, clock }
}

describe('OneEuroFilter', () => {
  it('reduces jitter at rest and converges to a step', () => {
    const f = new OneEuroFilter(1.0, 2.0)
    const r = rng(1)
    const raw: number[] = []
    const out: number[] = []
    for (let k = 0; k < 300; k++) {
      const v = 0.5 + 0.01 * r()
      raw.push(v)
      out.push(f.filter(v, k * DT))
    }
    const std = (a: number[]) => {
      const m = a.reduce((x, y) => x + y, 0) / a.length
      return Math.sqrt(a.reduce((x, y) => x + (y - m) ** 2, 0) / a.length)
    }
    expect(std(out.slice(50))).toBeLessThan(0.5 * std(raw.slice(50)))
    let y = 0
    for (let k = 300; k < 360; k++) y = f.filter(0.7, k * DT) // 2 s after a step
    expect(Math.abs(y - 0.7)).toBeLessThan(1e-3)
  })
})

describe('gestures', () => {
  it('pinch and extension separate the poses and are scale/position invariant', () => {
    for (const size of [0.1, 0.3]) {
      const open = syntheticHand({ ...BASE, size, cx: 0.3 })
      const pinch = syntheticHand({ ...BASE, size, pinch: true })
      const fist = syntheticHand({ ...BASE, size, fist: true })
      expect(pinchRatio(open, ASPECT)).toBeGreaterThan(0.8)
      expect(pinchRatio(pinch, ASPECT)).toBeLessThan(0.2)
      expect(extensionRatio(fist, ASPECT)).toBeLessThan(0.6 * extensionRatio(open, ASPECT))
    }
    const a = syntheticHand(BASE)
    const b = syntheticHand({ ...BASE, size: 0.4 })
    expect(palmSize(b, ASPECT) / palmSize(a, ASPECT)).toBeCloseTo(2, 6)
    const [cx, cy] = palmCenter(a, ASPECT)
    expect(cx).toBeCloseTo(0.5 * ASPECT, 9)
    expect(cy).toBeCloseTo(0.5, 9)
  })

  it('hysteresis switches once per crossing', () => {
    const h = new Hysteresis(0.3, 0.5)
    const seq = [0.6, 0.29, 0.35, 0.45, 0.31, 0.51, 0.4, 0.2]
    expect(seq.map((v) => h.update(v))).toEqual([false, true, true, true, true, false, false, true])
  })
})

describe('HandTeleop', () => {
  it('does nothing until calibrated, and nothing while inactive', () => {
    const ht = new HandTeleop()
    const clock = { t: 0 }
    const outs = feed(ht, clock, 20, () => BASE)
    expect(outs.every((o) => o.status === 'uncalibrated' && o.offset === null && o.events.length === 0)).toBe(true)
    const c = calibrated()
    const idle = feed(c.ht, c.clock, 30, (k) => ({ ...BASE, cx: 0.5 - 0.005 * k }), false)
    expect(idle.every((o) => o.status === 'inactive' && o.offset === null && o.events.length === 0)).toBe(true)
    expect(c.ht.calibration!.jitter).toBeLessThan(1e-9) // synthetic hand is perfectly still
  })

  it('anchors once after acquisition and maps relative motion with the configured scale', () => {
    const { ht, clock } = calibrated()
    const acq = feed(ht, clock, ht.cfg.acquireFrames, () => BASE)
    expect(events(acq)).toEqual(['anchor'])
    for (const v of acq.at(-1)!.offset!) expect(v).toBeCloseTo(0, 12)
    // Move the hand to its right by 0.1 image-height units (image x decreases: camera is not mirrored),
    // up by 0.05, and closer to the camera (palm 20 % larger). Hold until the filter settles.
    const moved: HandPose = { ...BASE, cx: 0.5 - 0.1 / ASPECT, cy: 0.45, size: 0.24 }
    const outs = feed(ht, clock, 90, () => moved)
    expect(events(outs)).toEqual([])
    const [right, up, into] = outs.at(-1)!.offset!
    expect(right).toBeCloseTo(0.1 * 0.5, 3) // metres
    expect(up).toBeCloseTo(0.05 * 0.5, 3)
    expect(into).toBeCloseTo(0.15 * Math.log(1.2), 3)
  })

  it('depth can be disabled', () => {
    const { ht, clock } = calibrated()
    ht.cfg.depthEnabled = false
    feed(ht, clock, ht.cfg.acquireFrames, () => BASE)
    const outs = feed(ht, clock, 60, () => ({ ...BASE, size: 0.3 }))
    expect(outs.at(-1)!.offset![2]).toBe(0)
  })

  it('fist clutches: the hand can move freely and re-engagement does not jump', () => {
    const { ht, clock } = calibrated()
    feed(ht, clock, ht.cfg.acquireFrames, () => BASE)
    feed(ht, clock, 30, () => ({ ...BASE, cy: 0.4 }))
    // Hand moves 0.12 (= 60 mm at scale 0.5) while clutched, then rests before opening.
    const clutch = feed(ht, clock, 60, (k) => ({ ...BASE, cy: 0.4 + 0.004 * Math.min(k, 30), fist: true }))
    expect(clutch.every((o) => o.status === 'clutched' && o.offset === null)).toBe(true)
    const re = feed(ht, clock, 30, () => ({ ...BASE, cy: 0.52 }))
    expect(events(re)).toEqual(['anchor'])
    // The clutched displacement is never applied: offset stays ~0, not ~-0.06 m.
    for (const o of re) for (const v of o.offset!) expect(Math.abs(v)).toBeLessThan(1e-3)
  })

  it('pinch toggles the gripper once per gesture despite jitter', () => {
    const { ht, clock } = calibrated()
    feed(ht, clock, ht.cfg.acquireFrames, () => BASE)
    const r = rng(7)
    const outs = feed(ht, clock, 60, (k) => ({ ...BASE, cx: 0.5 + 0.001 * r(), pinch: k >= 10 && k < 40 }))
    expect(events(outs)).toEqual(['grip_close', 'grip_open'])
  })

  it('tracking loss while engaged emits exactly one hold, then requires re-acquisition', () => {
    const { ht, clock } = calibrated()
    feed(ht, clock, ht.cfg.acquireFrames + 5, () => BASE)
    const lost = feed(ht, clock, 10, () => null)
    expect(events(lost)).toEqual(['hold'])
    expect(lost.every((o) => o.status === 'lost' && o.offset === null)).toBe(true)
    const back = feed(ht, clock, ht.cfg.acquireFrames, () => ({ ...BASE, cx: 0.3 }))
    expect(back.slice(0, -1).every((o) => o.status === 'acquiring')).toBe(true)
    expect(events(back)).toEqual(['anchor'])
  })

  it('low confidence, implausible jumps and non-finite landmarks count as loss', () => {
    for (const glitch of ['score', 'jump', 'nan'] as const) {
      const { ht, clock } = calibrated()
      feed(ht, clock, ht.cfg.acquireFrames + 3, () => BASE)
      clock.t += DT
      const lm = syntheticHand(glitch === 'jump' ? { ...BASE, cx: 0.9 } : BASE)
      if (glitch === 'nan') lm[3] = { x: NaN, y: 0, z: 0 }
      const o = ht.step({ t: clock.t, landmarks: lm, score: glitch === 'score' ? 0.3 : 0.95, aspect: ASPECT }, true)
      expect(o.events).toEqual(['hold'])
      expect(o.status).toBe('lost')
    }
  })
})
