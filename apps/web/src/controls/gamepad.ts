// Gamepad teleop core: pure mapping from Gamepad API snapshots to Cartesian velocity + events.
// No DOM, no store: the controller (gamepadController.ts) feeds it and applies the output, so the
// mapping is unit-tested on synthetic snapshots.
//
// Layout (browser "standard" mapping, Xbox names; PlayStation: LT = L2, A = ✕, B = ◯):
//   LT (hold)        deadman: motion only while held; release => hold at the measured pose
//   left stick       horizontal motion in the operator's view frame (up = away from you)
//   right stick ↕    vertical motion (world Z)
//   A                gripper toggle
//   B                STOP (disarm + hold), works whether or not the deadman is held
//   LB / RB          previous / next arm
import type { Vec3 } from '../networking/protocol'

/** The parts of the browser `Gamepad` object we read (structurally compatible with it). */
export interface PadSnapshot {
  id: string
  mapping: string // 'standard' when the browser knows the layout
  axes: readonly number[]
  buttons: readonly { pressed: boolean; value: number }[]
}

export interface GamepadConfig {
  deadzone: number // radial, on stick magnitude in [0, 1]
  speed: number // m/s at full horizontal deflection
  zSpeed: number // m/s at full vertical deflection
  deadmanThreshold: number // LT value that counts as held
  maxLead: number // m: the target never runs further than this ahead of the measured EE
}

export const DEFAULT_GAMEPAD: GamepadConfig = { deadzone: 0.15, speed: 0.1, zSpeed: 0.08, deadmanThreshold: 0.5, maxLead: 0.03 }

export const BUTTON = { A: 0, B: 1, X: 2, Y: 3, LB: 4, RB: 5, LT: 6, RT: 7 } as const
export const AXIS = { LX: 0, LY: 1, RX: 2, RY: 3 } as const

export type PadEvent = 'engage' | 'release' | 'grip_toggle' | 'stop' | 'prev_arm' | 'next_arm'

export interface PadOutput {
  /** Deadman held and motion allowed this frame. */
  engaged: boolean
  /** Operator-frame velocity [right, into, up] in m/s (zero unless engaged). */
  velocity: Vec3
  events: PadEvent[]
}

/**
 * Radial deadzone with rescaling and a squared response curve: zero inside the deadzone, then
 * continuous from 0 to 1, fine control near the centre. Returns the shaped 2D vector.
 */
export function shapeStick(x: number, y: number, deadzone: number): [number, number] {
  const m = Math.hypot(x, y)
  if (!Number.isFinite(m) || m <= deadzone) return [0, 0]
  const r = Math.min(1, (m - deadzone) / (1 - deadzone))
  const k = (r * r) / m
  return [x * k, y * k]
}

/** 1D version (same curve) for a single axis. */
export function shapeAxis(v: number, deadzone: number): number {
  return shapeStick(v, 0, deadzone)[0]
}

const pressed = (p: PadSnapshot, i: number) => p.buttons[i]?.pressed ?? false
const value = (p: PadSnapshot, i: number) => p.buttons[i]?.value ?? 0

export class GamepadTeleop {
  readonly cfg: GamepadConfig
  private prev: boolean[] = []
  private wasEngaged = false

  constructor(cfg: Partial<GamepadConfig> = {}) {
    this.cfg = { ...DEFAULT_GAMEPAD, ...cfg }
  }

  /**
   * One poll. `pad` null = disconnected. `active` = motion allowed (gamepad mode, armed, not
   * replaying). STOP is reported even when inactive: stopping is always safe.
   */
  step(pad: PadSnapshot | null, active: boolean): PadOutput {
    const events: PadEvent[] = []
    const zero: Vec3 = [0, 0, 0]
    if (!pad || pad.mapping !== 'standard') {
      if (this.wasEngaged) events.push('release')
      this.wasEngaged = false
      this.prev = []
      return { engaged: false, velocity: zero, events }
    }
    const edge = (i: number) => pressed(pad, i) && !this.prev[i]
    if (edge(BUTTON.B)) events.push('stop')
    const stopping = pressed(pad, BUTTON.B)
    const engaged = active && !stopping && value(pad, BUTTON.LT) >= this.cfg.deadmanThreshold
    if (engaged && !this.wasEngaged) events.push('engage')
    if (!engaged && this.wasEngaged) events.push('release')
    if (active && !stopping) {
      if (edge(BUTTON.A)) events.push('grip_toggle')
      if (edge(BUTTON.LB)) events.push('prev_arm')
      if (edge(BUTTON.RB)) events.push('next_arm')
    }
    this.wasEngaged = engaged
    this.prev = pad.buttons.map((b) => b.pressed)
    if (!engaged) return { engaged, velocity: zero, events }
    const [sx, sy] = shapeStick(pad.axes[AXIS.LX] ?? 0, pad.axes[AXIS.LY] ?? 0, this.cfg.deadzone)
    const sz = shapeAxis(pad.axes[AXIS.RY] ?? 0, this.cfg.deadzone)
    // Gamepad Y axes are +1 when pushed down/towards you.
    return { engaged, velocity: [sx * this.cfg.speed, -sy * this.cfg.speed, -sz * this.cfg.zSpeed], events }
  }
}

/** Operator-frame velocity [right, into, up] -> world velocity, given the horizontal view basis. */
export function toWorld(v: Vec3, basis: { right: Vec3; into: Vec3 }): Vec3 {
  const [r, f, u] = v
  return [0, 1, 2].map((i) => r * basis.right[i] + f * basis.into[i] + (i === 2 ? u : 0)) as Vec3
}

/**
 * Advance the target by `vWorld * dt`, then keep it within `maxLead` of the measured EE so the
 * target cannot run away from a velocity-limited (or blocked) arm: releasing the stick stops the
 * robot within `maxLead`, not wherever the integrator got to.
 */
export function advanceTarget(target: Vec3, vWorld: Vec3, dt: number, ee: Vec3, maxLead: number): Vec3 {
  const p = target.map((x, i) => x + vWorld[i] * dt) as Vec3
  const d = p.map((x, i) => x - ee[i]) as Vec3
  const n = Math.hypot(...d)
  if (n <= maxLead) return p
  return ee.map((x, i) => x + (d[i] * maxLead) / n) as Vec3
}
