// Joint controls generated from robot capabilities (no fixed DoF assumptions).
import { useMemo, useState } from 'react'
import { useTeleop } from '../stores/teleop'
import type { JointInfo } from '../networking/protocol'
import { fmtJoint, RAD2DEG, throttle } from './format'

function JointRow({ j, idx }: { j: JointInfo; idx: number }) {
  const q = useTeleop((s) => s.state?.q[idx] ?? 0)
  const qd = useTeleop((s) => s.state?.qd[idx] ?? 0)
  const goal = useTeleop((s) => s.state?.q_goal[idx] ?? 0)
  const armed = useTeleop((s) => s.state?.armed ?? false)
  const [drag, setDrag] = useState<number | null>(null)
  const send = useMemo(
    () => throttle((v: number) => useTeleop.getState().send({ type: 'joint_targets', targets: { [j.name]: v }, source: 'joint_slider' }), 25),
    [j.name],
  )
  const span = j.upper - j.lower
  const pct = (v: number) => `${(100 * (v - j.lower)) / span}%`
  const value = drag ?? goal
  const nearLimit = Math.min(q - j.lower, j.upper - q) < 0.02 * span
  return (
    <div className="joint">
      <div className="joint-head">
        <span className="mono joint-name">{j.name}</span>
        <span className={`mono ${nearLimit ? 'warn' : ''}`} title={`${q.toFixed(4)} rad`}>
          {fmtJoint(j, q)}
        </span>
      </div>
      <div className="joint-track">
        <input
          type="range"
          min={j.lower}
          max={j.upper}
          step={span / 1000}
          value={value}
          disabled={!armed}
          onChange={(e) => {
            const v = Number(e.target.value)
            setDrag(v)
            send(v)
          }}
          onPointerUp={() => setDrag(null)}
          onKeyUp={() => setDrag(null)}
        />
        <div className="joint-actual" style={{ left: pct(q) }} title="actual" />
      </div>
      <div className="joint-meta mono">
        <span>{fmtJoint(j, j.lower, 0)}</span>
        <span title="commanded goal">cmd {fmtJoint(j, value)}</span>
        <span title="measured velocity">{j.type === 'revolute' ? `${(qd * RAD2DEG).toFixed(0)}°/s` : `${(qd * 1000).toFixed(0)} mm/s`}</span>
        <span>{fmtJoint(j, j.upper, 0)}</span>
      </div>
    </div>
  )
}

export function JointPanel() {
  const caps = useTeleop((s) => s.caps)
  if (!caps) return null
  return (
    <section className="panel">
      <header>
        Joints <span className="dim">{caps.joints.length} DoF</span>
        <button
          className="btn-xs"
          disabled={!useTeleop.getState().state?.armed}
          onClick={() =>
            useTeleop.getState().send({
              type: 'joint_targets',
              targets: Object.fromEntries(caps.joints.map((j, i) => [j.name, caps.home[i]])),
              source: 'joint_home',
            })
          }
        >
          Home
        </button>
      </header>
      {caps.arms.map((arm) => (
        <div key={arm.id}>
          {caps.arms.length > 1 && <div className="arm-label mono">{arm.id}</div>}
          {caps.joints.map((j, i) =>
            arm.joints.includes(j.name) ? <JointRow key={`${caps.robot_id}-${j.name}`} j={j} idx={i} /> : null,
          )}
        </div>
      ))}
    </section>
  )
}
