// Throttled Cartesian target streaming (leading + trailing edge) so the final pose
// of a drag is always delivered, without flooding the server's rate limiter.
import { useTeleop } from '../stores/teleop'
import type { InputSource } from '../networking/protocol'

const PERIOD_MS = 20 // 50 Hz
let last = 0
let trailing: number | undefined
let source: InputSource = 'gizmo'

function sendNow(): void {
  const { target, caps, send } = useTeleop.getState()
  if (!target || !caps) return
  last = performance.now()
  send({
    type: 'cartesian_target',
    frame: 'world',
    position: target.pos,
    quaternion: caps.ik_mode === 'pose' ? target.quat : null,
    source,
  })
}

export function streamTarget(src: InputSource): void {
  source = src
  const now = performance.now()
  window.clearTimeout(trailing)
  if (now - last >= PERIOD_MS) sendNow()
  else trailing = window.setTimeout(sendNow, PERIOD_MS - (now - last))
}
