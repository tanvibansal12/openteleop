// Local task runner. Success is decided by the backend from simulator state; this panel
// only displays the live checks and the verdict.
import { useTeleop } from '../stores/teleop'

const CHECK_LABELS: Record<string, string> = {
  in_zone: 'Cube centre inside zone',
  resting: 'Resting on the surface',
  released: 'Released by the gripper',
  all_arms: 'Touched by every arm (handover)',
}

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
  const available = tasks.filter((t) => robotId && t.robots.includes(robotId))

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
        {task.episode_id && <div className="hint mono">episode {task.episode_id}{running ? ' (recording)' : ''}</div>}
      </section>
    )
  }
  return (
    <section className="panel">
      <header>Tasks</header>
      {available.length === 0 && <div className="hint">No tasks for this robot.</div>}
      {available.map((t) => (
        <div key={t.id} className="task-item">
          <div className="task-title">{t.title}</div>
          <div className="hint">{t.description} Limit {t.time_limit_s.toFixed(0)} s. Resets the scene and records the attempt.</div>
          <button
            className="btn"
            style={{ marginTop: 6, width: '100%' }}
            disabled={busy}
            title={busy ? 'Stop recording / replay first' : undefined}
            onClick={() => send({ type: 'task_start', task_id: t.id })}
          >
            Start task
          </button>
        </div>
      ))}
    </section>
  )
}
