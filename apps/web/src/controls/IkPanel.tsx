import { useTeleop } from '../stores/teleop'
import { ikColor } from '../workspace/ikColor'
import { useSelectedArm } from './arms'
import { ArmTabs } from './ArmTabs'

export function IkPanel() {
  const { arm } = useSelectedArm()
  const ik = useTeleop((s) => (arm ? s.state?.ik[arm.id] : undefined))
  if (!arm) return null
  const color = ikColor(ik, true)
  return (
    <section className="panel">
      <header>IK solver <span className="dim">DLS · {arm.ik_mode}</span><ArmTabs /></header>
      <div className="kv"><span>status</span><span className="mono" style={{ color }}>{ik ? ik.status : 'idle'}{ik?.collision ? ' · refused (collision)' : ''}{ik?.workspace_clamped ? ' · ws-clamped' : ''}{ik?.at_joint_limit ? ' · at limit' : ''}</span></div>
      <div className="kv"><span>position residual</span><span className="mono">{ik ? `${(ik.position_error * 1000).toFixed(2)} mm` : '—'}</span></div>
      {arm.ik_mode === 'pose' && (
        <div className="kv"><span>orientation residual</span><span className="mono">{ik ? `${((ik.orientation_error * 180) / Math.PI).toFixed(2)}°` : '—'}</span></div>
      )}
      <div className="kv"><span>iterations</span><span className="mono">{ik?.iterations ?? '—'}</span></div>
      {ik?.collision && <div className="hint warn">Move refused: collision {ik.collision}. Holding the last safe target.</div>}
    </section>
  )
}
