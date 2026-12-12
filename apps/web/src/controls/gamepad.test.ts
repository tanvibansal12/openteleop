import { describe, expect, it } from 'vitest'
import { AXIS, BUTTON, GamepadTeleop, advanceTarget, shapeStick, toWorld, type PadSnapshot } from './gamepad'
import type { Vec3 } from '../networking/protocol'

/** Synthetic standard-mapping pad: 4 axes, 17 buttons. */
function pad(p: { axes?: Partial<Record<keyof typeof AXIS, number>>; held?: (keyof typeof BUTTON)[]; lt?: number; mapping?: string } = {}): PadSnapshot {
  const axes = [0, 0, 0, 0]
  for (const [k, v] of Object.entries(p.axes ?? {})) axes[AXIS[k as keyof typeof AXIS]] = v
  const buttons = Array.from({ length: 17 }, () => ({ pressed: false, value: 0 }))
  for (const b of p.held ?? []) buttons[BUTTON[b]] = { pressed: true, value: 1 }
  if (p.lt !== undefined) buttons[BUTTON.LT] = { pressed: p.lt > 0.1, value: p.lt }
  return { id: 'test pad', mapping: p.mapping ?? 'standard', axes, buttons }
}

describe('shapeStick', () => {
  it('is zero inside the deadzone, continuous at its edge, and saturates at 1', () => {
    expect(shapeStick(0.1, 0.1, 0.15)).toEqual([0, 0])
    const [x] = shapeStick(0.1501, 0, 0.15)
    expect(x).toBeGreaterThan(0)
    expect(x).toBeLessThan(1e-6)
    const [fx, fy] = shapeStick(0.8, 0.8, 0.15) // corner of a square-gated stick: |v| > 1
    expect(Math.hypot(fx, fy)).toBeCloseTo(1, 12)
    expect(fx).toBeCloseTo(fy, 12) // direction preserved
    expect(shapeStick(NaN, 0, 0.15)).toEqual([0, 0])
  })
})

describe('GamepadTeleop', () => {
  it('moves only while the deadman is held, and maps axes to [right, into, up]', () => {
    const g = new GamepadTeleop({ speed: 0.1, zSpeed: 0.05 })
    const stick = { LX: 1, LY: -1, RY: -1 } // full right, full forward (up = -1), right stick up
    expect(g.step(pad({ axes: stick }), true).velocity).toEqual([0, 0, 0])
    const out = g.step(pad({ axes: stick, lt: 1 }), true)
    expect(out.engaged).toBe(true)
    expect(out.events).toEqual(['engage'])
    const s = Math.SQRT1_2 * 0.1 // diagonal saturates at |v| = 1
    expect(out.velocity[0]).toBeCloseTo(s, 12)
    expect(out.velocity[1]).toBeCloseTo(s, 12)
    expect(out.velocity[2]).toBeCloseTo(0.05, 12)
    expect(g.step(pad({ axes: stick, lt: 0.2 }), true)).toEqual({ engaged: false, velocity: [0, 0, 0], events: ['release'] })
  })

  it('does not engage while inactive (disarmed / other mode / replay)', () => {
    const g = new GamepadTeleop()
    const out = g.step(pad({ axes: { LX: 1 }, lt: 1, held: ['A'] }), false)
    expect(out).toEqual({ engaged: false, velocity: [0, 0, 0], events: [] })
  })

  it('reports button edges once per press', () => {
    const g = new GamepadTeleop()
    const evs = [
      g.step(pad({ held: ['A'] }), true),
      g.step(pad({ held: ['A'] }), true),
      g.step(pad(), true),
      g.step(pad({ held: ['A', 'RB'] }), true),
      g.step(pad({ held: ['LB'] }), true),
    ].map((o) => o.events)
    expect(evs).toEqual([['grip_toggle'], [], [], ['grip_toggle', 'next_arm'], ['prev_arm']])
  })

  it('STOP fires even when inactive and overrides the deadman', () => {
    const g = new GamepadTeleop()
    expect(g.step(pad({ held: ['B'] }), false).events).toEqual(['stop'])
    const h = new GamepadTeleop()
    h.step(pad({ lt: 1 }), true)
    const out = h.step(pad({ lt: 1, axes: { LX: 1 }, held: ['B'] }), true)
    expect(out.engaged).toBe(false)
    expect(out.events).toEqual(['stop', 'release'])
  })

  it('disconnect or a non-standard layout while engaged releases', () => {
    const g = new GamepadTeleop()
    g.step(pad({ lt: 1 }), true)
    expect(g.step(null, true).events).toEqual(['release'])
    g.step(pad({ lt: 1 }), true)
    expect(g.step(pad({ lt: 1, mapping: '' }), true).events).toEqual(['release'])
    expect(g.step(pad({ lt: 1, mapping: '' }), true).events).toEqual([]) // ignored, not re-engaged
  })
})

describe('target integration', () => {
  const basis = { right: [0, -1, 0] as Vec3, into: [1, 0, 0] as Vec3 } // default view: looking along +x

  it('maps the operator frame through the view basis', () => {
    expect(toWorld([1, 0, 0], basis)).toEqual([0, -1, 0])
    expect(toWorld([0, 1, 0], basis)).toEqual([1, 0, 0])
    expect(toWorld([0, 0, 1], basis)).toEqual([0, 0, 1])
  })

  it('integrates velocity and never leads the measured EE by more than maxLead', () => {
    const ee: Vec3 = [0.3, 0, 0.2]
    let t: Vec3 = [...ee]
    t = advanceTarget(t, [0.1, 0, 0], 0.1, ee, 0.03)
    expect(t[0]).toBeCloseTo(0.31, 12)
    for (let k = 0; k < 100; k++) t = advanceTarget(t, [0.1, 0, 0], 0.1, ee, 0.03) // robot stuck: target saturates
    expect(Math.hypot(t[0] - ee[0], t[1] - ee[1], t[2] - ee[2])).toBeCloseTo(0.03, 12)
    expect(t[1]).toBe(0)
  })
})
