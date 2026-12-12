// Simulation vs (UNTESTED) SO-101 hardware. The server decides availability (env-gated) and
// reports why it is unavailable; the hardware path has never been run on a physical arm.
import { useEffect, useState } from 'react'
import { useTeleop } from '../stores/teleop'

interface HardwareStatus {
  robot_id: string
  available: boolean
  reason: string | null
  bus: string | null
  untested: boolean
}

export function BackendPanel() {
  const caps = useTeleop((s) => s.caps)
  const send = useTeleop((s) => s.send)
  const [hw, setHw] = useState<HardwareStatus | null>(null)
  useEffect(() => {
    fetch('/api/backends')
      .then((r) => r.json() as Promise<{ hardware: HardwareStatus }>)
      .then((b) => setHw(b.hardware))
      .catch(() => setHw(null))
  }, [caps?.robot_id])
  const simulated = caps?.simulated ?? true
  const canHw = !!hw?.available && caps?.robot_id === hw.robot_id
  const select = (backend: 'mujoco' | 'hardware') =>
    caps && send({ type: 'select_robot', robot_id: caps.robot_id, scene: caps.scene, backend })
  return (
    <section className="panel">
      <header>Backend</header>
      <label className="radio">
        <input type="radio" checked={simulated} onChange={() => select('mujoco')} /> MuJoCo simulation
      </label>
      <label className={`radio ${canHw || !simulated ? '' : 'disabled'}`} title={hw?.reason ?? undefined}>
        <input
          type="radio"
          checked={!simulated}
          disabled={!canHw && simulated}
          onChange={() => {
            if (window.confirm('Connect the SO-101 hardware adapter?\n\nIt is UNTESTED on a physical arm and uses a placeholder calibration. Keep an independent physical e-stop in reach. The software STOP is not an e-stop.')) select('hardware')
          }}
        />{' '}
        Hardware ({hw?.robot_id ?? 'so101'}) <span className="warn">untested</span>
      </label>
      {hw && !hw.available && <div className="hint">{hw.reason}</div>}
      {hw?.available && caps?.robot_id !== hw.robot_id && <div className="hint">Select {hw.robot_id} to use the hardware backend.</div>}
      {!simulated && <div className="hint warn">Driving hardware via {hw?.bus ?? 'bus'}. Reset, tasks, replay and cameras are simulation-only.</div>}
    </section>
  )
}
