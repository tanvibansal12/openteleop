// Polls the browser Gamepad API every animation frame and drives the shared command pipeline
// (same targets, streamTarget and gripper/stop commands as keyboard and webcam).
import { useEffect } from 'react'
import { useTeleop } from '../stores/teleop'
import { eeOf, snapTargetToEe } from './targetActions'
import { streamTarget } from '../workspace/targetSender'
import { viewBasis } from '../workspace/viewBasis'
import type { Vec3 } from '../networking/protocol'
import { GamepadTeleop, advanceTarget, toWorld, type PadOutput, type PadSnapshot } from './gamepad'

export interface GamepadStatus {
  connected: boolean
  id: string | null
  standard: boolean // browser knows the button layout; non-standard pads are ignored
  axes: number[]
  deadman: number
  out: PadOutput | null
}

const MAX_DT = 0.05 // s: a stalled tab must not turn into one big jump

export class GamepadController {
  readonly teleop = new GamepadTeleop()
  status: GamepadStatus = { connected: false, id: null, standard: false, axes: [], deadman: 0, out: null }
  private handle = 0
  private last = 0
  private arm: string | null = null // arm being driven; fixed per engagement
  private basis: { right: Vec3; into: Vec3 } | null = null

  start(): void {
    this.last = performance.now()
    const loop = () => {
      this.handle = window.requestAnimationFrame(loop)
      this.poll()
    }
    loop()
  }

  stop(): void {
    window.cancelAnimationFrame(this.handle)
    this.apply(this.teleop.step(null, false), 0) // engaged -> hold
  }

  private pad(): PadSnapshot | null {
    const pads = navigator.getGamepads?.() ?? []
    return pads.find((p) => p?.connected && p.mapping === 'standard') ?? pads.find((p) => p?.connected) ?? null
  }

  private active(): boolean {
    const s = useTeleop.getState()
    return s.mode === 'gamepad' && !!s.state?.armed && !s.state.playback
  }

  private poll(): void {
    const now = performance.now()
    const dt = Math.min(MAX_DT, Math.max(0, (now - this.last) / 1000))
    this.last = now
    const pad = this.pad()
    const out = this.teleop.step(pad, this.active())
    this.status = {
      connected: !!pad,
      id: pad?.id ?? null,
      standard: pad?.mapping === 'standard',
      axes: pad ? [...pad.axes] : [],
      deadman: pad?.buttons[6]?.value ?? 0,
      out,
    }
    this.apply(out, dt)
  }

  private apply(out: PadOutput, dt: number): void {
    const s = useTeleop.getState()
    const arms = s.caps?.arms ?? []
    for (const ev of out.events) {
      if (ev === 'stop') {
        s.send({ type: 'stop' })
      } else if (ev === 'engage') {
        this.arm = s.selectedArm
        snapTargetToEe(this.arm) // start from the measured pose, never a stale target
        this.basis = { right: [...viewBasis.right] as Vec3, into: [...viewBasis.into] as Vec3 } // frozen per engagement
      } else if (ev === 'release') {
        // Hold at the MEASURED pose: the target may be up to maxLead ahead of the robot.
        if (this.arm && s.state?.armed) {
          snapTargetToEe(this.arm)
          streamTarget('gamepad', this.arm)
        }
        this.arm = null
        this.basis = null
      } else if (ev === 'grip_toggle') {
        const i = Math.max(0, arms.findIndex((a) => a.id === (this.arm ?? s.selectedArm)))
        if (arms[i]?.gripper && s.state) {
          s.send({ type: 'gripper', opening: (s.state.gripper.goal[i] ?? 0) > 0.5 ? 0 : 1, source: 'gamepad', arm: arms[i].id })
        }
      } else if ((ev === 'next_arm' || ev === 'prev_arm') && !out.engaged && arms.length > 1) {
        const i = Math.max(0, arms.findIndex((a) => a.id === s.selectedArm))
        const j = (i + (ev === 'next_arm' ? 1 : arms.length - 1)) % arms.length
        s.set({ selectedArm: arms[j].id })
      }
    }
    const arm = this.arm
    if (!out.engaged || !arm || !this.basis || dt === 0) return
    const [vx, vy, vz] = out.velocity
    if (vx === 0 && vy === 0 && vz === 0) return
    const target = useTeleop.getState().targets[arm]
    const ee = eeOf(arm)
    if (!target || !ee) return
    const p = advanceTarget(target.pos, toWorld(out.velocity, this.basis), dt, ee.pos, this.teleop.cfg.maxLead)
    s.moveTarget(arm, p, target.quat, true)
    streamTarget('gamepad', arm)
  }
}

export const gamepad = new GamepadController()

/** Mount once (App): polling runs in every control mode so B = STOP always works. */
export function useGamepad(): void {
  useEffect(() => {
    gamepad.start()
    return () => gamepad.stop()
  }, [])
}
