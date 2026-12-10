import { useMemo, useState } from 'react'
import { useTeleop } from '../stores/teleop'
import { throttle } from './format'
import { gripperOffset, useSelectedArm } from './arms'

export function GripperPanel() {
  const caps = useTeleop((s) => s.caps)
  const { arm, index } = useSelectedArm()
  const goal = useTeleop((s) => s.state?.gripper.goal[index] ?? 0)
  const cmd = useTeleop((s) => s.state?.gripper.cmd[index] ?? 0)
  const gq = useTeleop((s) => s.state?.gripper.q)
  const armed = useTeleop((s) => s.state?.armed ?? false)
  const [drag, setDrag] = useState<number | null>(null)
  const armId = arm?.id
  const send = useMemo(
    () => throttle((v: number) => useTeleop.getState().send({ type: 'gripper', opening: v, source: 'gripper_ui', arm: armId }), 25),
    [armId],
  )
  if (!caps || !arm?.gripper) return null
  const set = (v: number) => useTeleop.getState().send({ type: 'gripper', opening: v, source: 'gripper_ui', arm: arm.id })
  const off = gripperOffset(caps, index)
  return (
    <section className="panel">
      <header>
        Gripper {caps.arms.length > 1 && <span className="dim">{arm.id}</span>}
        <span className="btn-group">
          <button className="btn-xs" disabled={!armed} onClick={() => set(1)}>Open</button>
          <button className="btn-xs" disabled={!armed} onClick={() => set(0)}>Close</button>
        </span>
      </header>
      <div className="kv"><span>opening goal</span><span className="mono">{((drag ?? goal) * 100).toFixed(0)}%</span></div>
      <input
        type="range" min={0} max={1} step={0.01} value={drag ?? goal} disabled={!armed}
        onChange={(e) => { const v = Number(e.target.value); setDrag(v); send(v) }}
        onPointerUp={() => setDrag(null)}
      />
      <div className="kv"><span>commanded (rate-limited)</span><span className="mono">{(cmd * 100).toFixed(0)}%</span></div>
      {arm.gripper.joints.map((n, i) => (
        <div className="kv" key={n}><span className="mono">{n}</span><span className="mono">{gq ? gq[off + i].toFixed(4) : '—'}</span></div>
      ))}
      <div className="hint">Keys: <kbd>G</kbd> toggle open/close{caps.arms.length > 1 ? ' (selected arm)' : ''}</div>
    </section>
  )
}
