import { useTeleop } from '../stores/teleop'
import { ikColor } from '../workspace/ikColor'

export function IkPanel() {
  const ik = useTeleop((s) => s.state?.ik)
  const caps = useTeleop((s) => s.caps)
  if (!caps) return null
  const color = ikColor(ik, true)
  return (
    <section className="panel">
      <header>IK solver <span className="dim">DLS · {caps.ik_mode}</span></header>
      <div className="kv"><span>status</span><span className="mono" style={{ color }}>{ik ? ik.status : 'idle'}{ik?.workspace_clamped ? ' · ws-clamped' : ''}{ik?.at_joint_limit ? ' · at limit' : ''}</span></div>
      <div className="kv"><span>position residual</span><span className="mono">{ik ? `${(ik.position_error * 1000).toFixed(2)} mm` : '—'}</span></div>
      {caps.ik_mode === 'pose' && (
        <div className="kv"><span>orientation residual</span><span className="mono">{ik ? `${((ik.orientation_error * 180) / Math.PI).toFixed(2)}°` : '—'}</span></div>
      )}
      <div className="kv"><span>iterations</span><span className="mono">{ik?.iterations ?? '—'}</span></div>
    </section>
  )
}
