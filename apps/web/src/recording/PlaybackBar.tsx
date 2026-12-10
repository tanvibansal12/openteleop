import { useTeleop } from '../stores/teleop'

export function PlaybackBar() {
  const pb = useTeleop((s) => s.state?.playback ?? null)
  const send = useTeleop((s) => s.send)
  if (!pb) return null
  const ctl = (action: 'pause' | 'resume' | 'stop' | 'seek', t?: number) => send({ type: 'playback_control', action, t })
  const div = pb.max_q_divergence
  return (
    <div className="playback mono">
      <span className={`chip ${pb.mode}`}>{pb.mode === 'state' ? 'STATE REPLAY · kinematic' : 'COMMAND REPLAY · physics'}</span>
      <button className="btn-xs" onClick={() => ctl(pb.paused ? 'resume' : 'pause')} disabled={pb.done}>{pb.paused ? '▶' : '❚❚'}</button>
      <input
        type="range"
        min={0}
        max={pb.duration}
        step={0.01}
        value={pb.t}
        disabled={pb.mode !== 'state'}
        title={pb.mode === 'state' ? 'Seek' : 'Command replay re-executes physics from t = 0 and cannot seek'}
        onChange={(e) => ctl('seek', Number(e.target.value))}
      />
      <span>{pb.t.toFixed(2)} / {pb.duration.toFixed(2)} s{pb.done ? ' · done' : ''}</span>
      {div !== null && (
        <span title="Max deviation of the re-executed trajectory from the recorded one so far">
          Δq {div === 0 ? '0 (exact)' : `${(div * 180 / Math.PI).toExponential(2)}°`} · Δobj {((pb.max_object_divergence ?? 0) * 1000).toFixed(2)} mm
        </span>
      )}
      <button className="btn-xs" onClick={() => ctl('stop')}>Exit replay</button>
    </div>
  )
}
