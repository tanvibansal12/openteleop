// Webcam hand-teleop state machine. Pure: no DOM, no MediaPipe, no network, so it can be
// tested with synthetic landmark streams. The caller turns its outputs into commands.
//
// Mapping is RELATIVE and clutched: on (re-)engagement the current hand pose becomes the
// anchor, and the output is the scaled displacement from that anchor, in the operator frame
//   [right, up, into-screen]  (metres)
// Right/up come from image x/y (mirrored like a selfie view). "Into screen" comes from the
// log change of apparent palm size: a monocular, uncalibrated RELATIVE depth cue, not metric
// depth. It can be disabled.
//
// Gestures: open hand = engaged (robot follows); fist = clutch released (robot holds the last
// target, hand can be repositioned); thumb-index pinch while engaged = close gripper.
// Tracking loss (no hand, low confidence, implausible jump, stale frames) => HOLD event: the
// caller must stop the robot at its measured pose. Re-engagement then re-anchors.

import { OneEuroFilter } from './oneEuro'
import { Hysteresis, extensionRatio, palmCenter, palmSize, pinchRatio, type Landmark } from './gestures'

export type HandStatus = 'inactive' | 'uncalibrated' | 'calibrating' | 'no_hand' | 'acquiring' | 'clutched' | 'engaged' | 'lost'

export interface HandFrame {
  t: number // [s], monotonic
  landmarks: Landmark[] | null
  score: number // handedness/detection confidence in [0, 1]
  aspect: number // image width / height
}

export interface HandTeleopConfig {
  scale: number // [m per image-height unit] of hand displacement
  depthEnabled: boolean
  depthGain: number // [m per unit of ln(palm size ratio)]
  minScore: number
  maxJump: number // [image-height units per frame] palm jump treated as a tracking glitch
  acquireFrames: number // consecutive good frames before engaging
  calibrationFrames: number
  pinchOn: number // pinch ratio thresholds (hysteresis)
  pinchOff: number
  fistFraction: number // fist when extension < fraction * calibrated open-hand extension
  fistRelease: number // ... and released above this fraction
  minCutoff: number // One Euro parameters for position
  beta: number
}

export const DEFAULT_CONFIG: HandTeleopConfig = {
  scale: 0.5,
  depthEnabled: true,
  depthGain: 0.15,
  minScore: 0.6,
  maxJump: 0.12,
  acquireFrames: 6,
  calibrationFrames: 30,
  pinchOn: 0.3,
  pinchOff: 0.5,
  fistFraction: 0.6,
  fistRelease: 0.75,
  minCutoff: 1.0,
  beta: 2.0,
}

export interface Calibration {
  palmSize: number // reference apparent palm size (image-height units)
  extension: number // open-hand extension ratio
  jitter: number // [image-height units] std of raw palm centre while holding still
}

export type HandEvent = 'anchor' | 'hold' | 'grip_close' | 'grip_open' | 'calibrated'

export interface HandOutput {
  status: HandStatus
  events: HandEvent[]
  offset: [number, number, number] | null // operator frame [right, up, into], metres; only when engaged
  pinch: number | null
  extension: number | null
}

const median = (v: number[]) => {
  const s = [...v].sort((a, b) => a - b)
  return s[Math.floor(s.length / 2)]
}

export class HandTeleop {
  cfg: HandTeleopConfig
  calibration: Calibration | null = null
  status: HandStatus = 'uncalibrated'
  private calib: { size: number[]; ext: number[]; cx: number[]; cy: number[] } | null = null
  private fx: OneEuroFilter
  private fy: OneEuroFilter
  private fs: OneEuroFilter
  private good = 0
  private last: [number, number] | null = null
  private anchor: [number, number, number] | null = null // filtered x, y, ln(size)
  private pinch: Hysteresis
  private fist: Hysteresis | null = null

  constructor(cfg: Partial<HandTeleopConfig> = {}) {
    this.cfg = { ...DEFAULT_CONFIG, ...cfg }
    this.fx = new OneEuroFilter(this.cfg.minCutoff, this.cfg.beta)
    this.fy = new OneEuroFilter(this.cfg.minCutoff, this.cfg.beta)
    this.fs = new OneEuroFilter(this.cfg.minCutoff, this.cfg.beta)
    this.pinch = new Hysteresis(this.cfg.pinchOn, this.cfg.pinchOff)
  }

  /** Begin calibration: hold an open hand still, facing the camera, at a comfortable spot. */
  startCalibration(): void {
    this.calib = { size: [], ext: [], cx: [], cy: [] }
    this.calibration = null
    this.status = 'calibrating'
    this.anchor = null
  }

  private resetTracking(): void {
    this.fx.reset()
    this.fy.reset()
    this.fs.reset()
    this.good = 0
    this.last = null
    this.anchor = null
  }

  /** `active`: operator enabled webcam control AND the robot is armed. */
  step(f: HandFrame, active: boolean): HandOutput {
    const events: HandEvent[] = []
    const out = (status: HandStatus, offset: HandOutput['offset'] = null, pinch: number | null = null, ext: number | null = null): HandOutput => {
      this.status = status
      return { status, events, offset, pinch, extension: ext }
    }
    const wasEngaged = this.status === 'engaged'
    const lm = f.landmarks
    const valid = lm !== null && lm.length === 21 && f.score >= this.cfg.minScore && lm.every((p) => Number.isFinite(p.x) && Number.isFinite(p.y))

    // ---- calibration --------------------------------------------------------
    if (this.calib) {
      if (!valid || lm === null) return out('calibrating')
      const [cx, cy] = palmCenter(lm, f.aspect)
      this.calib.size.push(palmSize(lm, f.aspect))
      this.calib.ext.push(extensionRatio(lm, f.aspect))
      this.calib.cx.push(cx)
      this.calib.cy.push(cy)
      if (this.calib.size.length < this.cfg.calibrationFrames) return out('calibrating')
      const mx = this.calib.cx.reduce((a, b) => a + b, 0) / this.calib.cx.length
      const my = this.calib.cy.reduce((a, b) => a + b, 0) / this.calib.cy.length
      const jitter = Math.sqrt(this.calib.cx.reduce((a, x, i) => a + (x - mx) ** 2 + (this.calib!.cy[i] - my) ** 2, 0) / this.calib.cx.length)
      this.calibration = { palmSize: median(this.calib.size), extension: median(this.calib.ext), jitter }
      const e = this.calibration.extension
      this.fist = new Hysteresis(this.cfg.fistFraction * e, this.cfg.fistRelease * e)
      this.calib = null
      this.resetTracking()
      events.push('calibrated')
      return out('no_hand')
    }
    if (!this.calibration || !this.fist) return out('uncalibrated')

    // ---- tracking loss ------------------------------------------------------
    if (!valid || lm === null) {
      this.resetTracking()
      if (wasEngaged) events.push('hold')
      const lostish = wasEngaged || this.status === 'lost'
      return out(lostish && active ? 'lost' : active ? 'no_hand' : 'inactive')
    }
    const [rx, ry] = palmCenter(lm, f.aspect)
    if (this.last && Math.hypot(rx - this.last[0], ry - this.last[1]) > this.cfg.maxJump) {
      // Implausible jump between consecutive frames (mis-detection / identity swap).
      this.resetTracking()
      if (wasEngaged) events.push('hold')
      return out(active ? 'lost' : 'inactive')
    }
    this.last = [rx, ry]
    const x = this.fx.filter(rx, f.t)
    const y = this.fy.filter(ry, f.t)
    const s = this.fs.filter(Math.log(palmSize(lm, f.aspect)), f.t)
    const pinch = pinchRatio(lm, f.aspect)
    const ext = extensionRatio(lm, f.aspect)
    const isFist = this.fist.update(ext)

    if (!active) {
      this.anchor = null
      this.good = 0
      return out('inactive', null, pinch, ext)
    }
    this.good += 1
    if (this.good < this.cfg.acquireFrames) {
      this.pinch.state = pinch < this.cfg.pinchOn // initialise without emitting
      return out('acquiring', null, pinch, ext)
    }
    if (isFist) {
      this.anchor = null // re-anchor on release
      return out('clutched', null, pinch, ext)
    }
    if (!wasEngaged || this.anchor === null) {
      this.anchor = [x, y, s]
      this.pinch.state = pinch < this.cfg.pinchOn
      events.push('anchor')
    }
    const before = this.pinch.state
    const now = this.pinch.update(pinch)
    if (now !== before) events.push(now ? 'grip_close' : 'grip_open')
    const [ax, ay, as] = this.anchor
    const k = this.cfg.scale
    const offset: [number, number, number] = [
      -(x - ax) * k, // mirrored: hand moves to its right = image x decreases
      -(y - ay) * k, // image y grows downward
      this.cfg.depthEnabled ? (s - as) * this.cfg.depthGain : 0, // larger palm = closer to camera = into screen
    ]
    return out('engaged', offset, pinch, ext)
  }
}
