import { useState } from 'react'
import { useTeleop } from '../stores/teleop'
import type { Outcome } from '../networking/protocol'

export function RecordingControls() {
  const rec = useTeleop((s) => s.state?.recording ?? null)
  const playing = useTeleop((s) => s.state?.playback != null)
  const connected = useTeleop((s) => s.status === 'open')
  const mode = useTeleop((s) => s.mode)
  const taskRunning = useTeleop((s) => s.state?.task?.status === 'running')
  const send = useTeleop((s) => s.send)
  const [task, setTask] = useState('')
  const stop = (outcome: Outcome) => send({ type: 'record_stop', outcome })
  return (
    <div className="rec-controls">
      <div className="section-label">Recording</div>
      {rec ? (
        <>
          <div className="rec-live mono">
            <i className="rec-dot" /> REC {rec.duration.toFixed(1)} s
          </div>
          <div className="dim mono rec-id">{rec.episode_id}</div>
          {taskRunning ? (
            <div className="hint">Task attempt: the outcome is set by the task's success check. Abort the task to stop.</div>
          ) : (
            <>
              <div className="hint">Stop and label:</div>
              <div className="btn-row">
                <button className="btn-xs ok" onClick={() => stop('success')}>Success</button>
                <button className="btn-xs bad" onClick={() => stop('failure')}>Failure</button>
                <button className="btn-xs" onClick={() => stop('unlabeled')}>Unlabeled</button>
              </div>
            </>
          )}
        </>
      ) : (
        <>
          <input
            className="text"
            placeholder="Task description (optional)"
            value={task}
            maxLength={500}
            onChange={(e) => setTask(e.target.value)}
          />
          <button
            className="btn rec-btn"
            disabled={!connected || playing}
            onClick={() => send({ type: 'record_start', task, notes: '', control_mode: mode })}
            title={playing ? 'Exit replay first' : 'Record observations and actions at control rate (100 Hz)'}
          >
            <i className="rec-dot" /> Record
          </button>
          <div className="hint">Reset or robot switch ends the episode (unlabeled). Failures are worth keeping.</div>
        </>
      )}
    </div>
  )
}
