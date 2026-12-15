// Local task runner. Success is decided by the backend from simulator state; this panel
// only displays the live checks and the verdict.
import { useState } from 'react'
import { useTeleop } from '../stores/teleop'

const CHECK_LABELS: Record<string, string> = {
  in_zone: 'Cube centre inside zone',
  resting: 'Resting on the surface',
  released: 'Released by the gripper',
  lifted: 'Picked up at least one cube width (no pushing)',
  all_arms: 'Touched by every arm (handover)',
  in_container: 'Cube centre inside the box, below the rim',
  aligned: 'Blue centred over red',
  on_top: 'Blue resting on red (one cube up)',
}

/** Seed for a random start, from the browser's CSPRNG; recorded with the episode. */
const newSeed = () => crypto.getRandomValues(new Uint32Array(1))[0] & 0x7fffffff

const REASONS: Record<string, string> = {
  task_success: 'goal held for the required dwell time',
  task_timeout: 'time limit reached',
  aborted: 'aborted by operator',
  reset: 'scene reset',
  robot_switch: 'robot switched',
  max_length: 'episode length cap',
}

export function TaskPanel() {
  const tasks = useTeleop((s) => s.tasks)
  const robotId = useTeleop((s) => s.caps?.robot_id)
  const task = useTeleop((s) => s.state?.task ?? null)
  const busy = useTeleop((s) => s.state?.recording != null || s.state?.playback != null)
  const send = useTeleop((s) => s.send)
  const [random, setRandom] = useState(true)
  const simulated = useTeleop((s) => s.caps?.simulated ?? true)
  const available = simulated ? tasks.filter((t) => robotId && t.robots.includes(robotId)) : []

  if (task) {
    const running = task.status === 'running'
    return (
      <section className="panel">
        <header>
          Task
          <button className="btn-xs" onClick={() => send({ type: 'task_abort' })}>{running ? 'Abort' : 'Dismiss'}</button>
        </header>
        <div className="task-title">{task.title}</div>
        <div className="hint">{task.description}</div>
        {!running && (
          <div className={`task-result ${task.status}`}>
            {task.status === 'success' ? 'Success' : 'Failure'}
            <span className="dim"> · {REASONS[task.end_reason ?? ''] ?? task.end_reason}</span>
          </div>
        )}
        <ul className="task-checks">
          {Object.entries(task.checks).map(([key, ok]) => (
            <li key={key} className={ok ? 'ok' : ''}><i />{CHECK_LABELS[key] ?? key}</li>
          ))}
        </ul>
        {task.checks.all_arms !== undefined && (
          <div className="kv"><span>arms that touched it</span><span className="mono">{task.arms_contacted.join(', ') || '—'}</span></div>
        )}
        <div className="kv"><span>hold</span><span className="mono">{task.dwell.toFixed(1)} / {task.dwell_required.toFixed(1)} s</span></div>
        <div className="meter"><div style={{ width: `${Math.min(100, (100 * task.dwell) / task.dwell_required)}%` }} /></div>
        <div className="kv"><span>time</span><span className="mono">{task.elapsed.toFixed(1)} / {task.time_limit.toFixed(0)} s</span></div>
        <div className="kv"><span>start layout</span><span className="mono">{task.seed === null ? 'default' : `seed ${task.seed}`}</span></div>
        {task.episode_id && <div className="hint mono">episode {task.episode_id}{running ? ' (recording)' : ''}</div>}
      </section>
    )
  }
  return (
    <section className="panel">
      <header>Tasks</header>
      {available.length === 0 && <div className="hint">{simulated ? 'No tasks for this robot.' : 'Tasks run in simulation only.'}</div>}
      {available.length > 0 && (
        <label className="check" title="Random cube positions and yaw from a seed recorded with the episode">
          <input type="checkbox" checked={random} onChange={(e) => setRandom(e.target.checked)} /> Random start (seeded)
        </label>
      )}
      {available.map((t) => (
        <div key={t.id} className="task-item">
          <div className="task-title">{t.title}</div>
          <div className="hint">{t.description} Limit {t.time_limit_s.toFixed(0)} s. Resets the scene and records the attempt.</div>
          <button
            className="btn"
            style={{ marginTop: 6, width: '100%' }}
            disabled={busy}
            title={busy ? 'Stop recording / replay first' : undefined}
            onClick={() => send({ type: 'task_start', task_id: t.id, seed: random ? newSeed() : null })}
          >
            Start task
          </button>
        </div>
      ))}
    </section>
  )
}
