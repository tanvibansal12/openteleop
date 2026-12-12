// Gamepad panel: connection, live stick/deadman readout and the button map. Reads a 10 Hz
// snapshot of the polling controller (gamepadController.ts).
import { useEffect, useState } from 'react'
import { useTeleop } from '../stores/teleop'
import { gamepad, type GamepadStatus } from './gamepadController'

const fmt = (v: number | undefined) => (v ?? 0).toFixed(2).padStart(5)

export function GamepadPanel() {
  const [st, setSt] = useState<GamepadStatus>(gamepad.status)
  const armed = useTeleop((s) => s.state?.armed ?? false)
  const selectedArm = useTeleop((s) => s.selectedArm)
  const nArms = useTeleop((s) => s.caps?.arms.length ?? 1)
  useEffect(() => {
    const h = window.setInterval(() => setSt({ ...gamepad.status }), 100)
    return () => window.clearInterval(h)
  }, [])
  const engaged = st.out?.engaged ?? false
  const status = !st.connected
    ? 'no gamepad — press any button on it'
    : !st.standard
      ? 'unsupported layout (browser reports no standard mapping)'
      : !armed
        ? 'connected — arm the robot to move'
        : engaged
          ? 'engaged — robot follows the sticks'
          : 'connected — hold LT to move'
  return (
    <section className="panel">
      <header>Gamepad</header>
      <div className="kv"><span>status</span><span className="mono" style={{ color: engaged ? '#57ab5a' : undefined }}>{status}</span></div>
      {st.id && <div className="hint mono">{st.id}</div>}
      {st.connected && (
        <>
          <div className="kv mono dim"><span>L {fmt(st.axes[0])} {fmt(st.axes[1])}</span><span>R {fmt(st.axes[2])} {fmt(st.axes[3])}</span></div>
          <div className="kv"><span>deadman (LT)</span><span className="mono">{fmt(st.deadman)}</span></div>
          <div className="meter"><div style={{ width: `${Math.min(100, st.deadman * 100)}%` }} /></div>
        </>
      )}
      {nArms > 1 && <div className="kv"><span>arm</span><span className="mono">{selectedArm}</span></div>}
      <div className="hint">
        Hold <b>LT</b> (deadman) to move; releasing it holds the robot where it is. Left stick: horizontal, relative to the
        3D view. Right stick ↕: up/down. <b>A</b>: gripper. <b>B</b>: STOP (works in every mode). {nArms > 1 && <><b>LB/RB</b>: switch arm. </>}
        Position only; orientation is kept.
      </div>
    </section>
  )
}
