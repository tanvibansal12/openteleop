// End-effector readout + incremental Cartesian jog. Jogging moves the *target*;
// the robot follows through the same IK pipeline as direct manipulation.
import { useState } from 'react'
import { useTeleop } from '../stores/teleop'
import { jog, snapTargetToEe } from './targetActions'
import { fmtMm, quatToRpy, RAD2DEG } from './format'

const AXES = ['x', 'y', 'z'] as const

export function CartesianPanel() {
  const ee = useTeleop((s) => s.state?.ee)
  const target = useTeleop((s) => s.target)
  const caps = useTeleop((s) => s.caps)
  const armed = useTeleop((s) => s.state?.armed ?? false)
  const [stepMm, setStepMm] = useState(5)
  if (!ee || !caps) return null
  const rpy = quatToRpy(ee.quat)
  return (
    <section className="panel">
      <header>
        End effector <span className="dim mono">{caps.ee_site}</span>
        <button className="btn-xs" onClick={snapTargetToEe}>Snap target</button>
      </header>
      <table className="cart mono">
        <thead><tr><th /><th>actual mm</th><th>target mm</th><th>jog</th></tr></thead>
        <tbody>
          {AXES.map((a, i) => (
            <tr key={a}>
              <td className={`ax ax-${a}`}>{a}</td>
              <td>{fmtMm(ee.pos[i])}</td>
              <td className="dim">{target ? fmtMm(target.pos[i]) : '—'}</td>
              <td>
                <button className="btn-xs" disabled={!armed} onClick={() => jog(i, -stepMm / 1000)}>−</button>
                <button className="btn-xs" disabled={!armed} onClick={() => jog(i, stepMm / 1000)}>+</button>
              </td>
            </tr>
          ))}
        </tbody>
      </table>
      <div className="kv">
        <span>step</span>
        <select value={stepMm} onChange={(e) => setStepMm(Number(e.target.value))}>
          {[1, 5, 10, 25].map((v) => <option key={v} value={v}>{v} mm</option>)}
        </select>
      </div>
      <div className="kv"><span>rpy (ZYX, deg)</span><span className="mono">{rpy.map((v) => (v * RAD2DEG).toFixed(1)).join('  ')}</span></div>
      {caps.ik_mode === 'position' && <div className="hint">Orientation follows from position (5-DoF arm); not independently commanded.</div>}
      <div className="hint">Keys: <kbd>W</kbd><kbd>S</kbd> ±x · <kbd>A</kbd><kbd>D</kbd> ±y · <kbd>Q</kbd><kbd>E</kbd> ±z</div>
    </section>
  )
}
