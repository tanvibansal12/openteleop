// Throttled Cartesian target streaming per arm (leading + trailing edge) so the final pose
// of a drag is always delivered, without flooding the server's rate limiter.
import { useTeleop } from '../stores/teleop'
import type { InputSource } from '../networking/protocol'

const PERIOD_MS = 20 // 50 Hz per arm
const last: Record<string, number> = {}
const trailing: Record<string, number | undefined> = {}
const source: Record<string, InputSource> = {}

function sendNow(arm: string): void {
  const { targets, caps, send, mode } = useTeleop.getState()
  // Trajectory mode: the target is a cursor for placing waypoints; it never drives the robot.
  if (mode === 'trajectory') return
  const target = targets[arm]
  const armCaps = caps?.arms.find((a) => a.id === arm)
  if (!target || !armCaps) return
  last[arm] = performance.now()
  send({
    type: 'cartesian_target',
    frame: 'world',
    position: target.pos,
    quaternion: armCaps.ik_mode === 'pose' ? target.quat : null,
    ...(armCaps.approach_axis !== null && target.pitch !== undefined ? { approach_pitch: target.pitch } : {}),
    source: source[arm],
    arm,
  })
}

export function streamTarget(src: InputSource, arm: string): void {
  source[arm] = src
  const now = performance.now()
  window.clearTimeout(trailing[arm])
  if (now - (last[arm] ?? 0) >= PERIOD_MS) sendNow(arm)
  else trailing[arm] = window.setTimeout(() => sendNow(arm), PERIOD_MS - (now - (last[arm] ?? 0)))
}
