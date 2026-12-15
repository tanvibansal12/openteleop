import { useTeleop } from '../stores/teleop'
import type { Outcome, PlaybackMode } from '../networking/protocol'
import { deleteEpisode, selectEpisode, setOutcome } from './api'

const time = (iso: string) => new Date(iso).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' })

export function EpisodeList() {
  const episodes = useTeleop((s) => s.episodes)
  const selected = useTeleop((s) => s.selectedEpisode)
  const busy = useTeleop((s) => s.state?.recording != null || s.state?.playback != null)
  const robots = useTeleop((s) => s.robots)
  const send = useTeleop((s) => s.send)
  const play = (id: string, mode: PlaybackMode) => send({ type: 'playback_start', episode_id: id, mode })
  const name = (id: string) => robots.find((r) => r.id === id)?.display_name ?? id
  return (
    <div className="episodes">
      <div className="section-label">Episodes <span className="dim">{episodes.length}</span></div>
      {episodes.length === 0 && <div className="hint">No episodes yet. Record one, then replay or export it.</div>}
      <table className="ep-table mono">
        <tbody>
          {episodes.map((e) => (
            <tr key={e.id} className={e.id === selected ? 'sel' : ''} onClick={() => selectEpisode(e.id)} title={e.id}>
              <td>{time(e.created)}</td>
              <td className="ep-robot">{name(e.robot_id)}</td>
              <td className="num">{e.duration_s.toFixed(1)} s</td>
              <td className="ep-task" title={e.task}>
                {e.autonomous && (
                  <span className="tag-auto" title="The waypoint planner, not a person, commanded part of this episode. LeRobot export leaves it out unless --autonomous include / only.">
                    planner
                  </span>
                )}
                {e.task || <span className="dim">—</span>}
              </td>
              <td onClick={(ev) => ev.stopPropagation()}>
                <select className={`outcome ${e.outcome}`} value={e.outcome} onChange={(ev) => setOutcome(e.id, ev.target.value as Outcome)}>
                  <option value="success">success</option>
                  <option value="failure">failure</option>
                  <option value="unlabeled">unlabeled</option>
                </select>
              </td>
              <td className="ep-actions" onClick={(ev) => ev.stopPropagation()}>
                <button className="btn-xs" disabled={busy} onClick={() => play(e.id, 'state')} title="Kinematic replay of recorded states (no physics)">▶ state</button>
                <button className="btn-xs" disabled={busy} onClick={() => play(e.id, 'command')} title="Re-execute recorded actuator commands through the physics from the recorded initial state">▶ cmd</button>
                <a className="btn-xs" href={`/api/episodes/${e.id}/export.json`} download>JSON</a>
                <a className="btn-xs" href={`/api/episodes/${e.id}/export.npz`} download>NPZ</a>
                <button
                  className="btn-xs"
                  disabled={busy}
                  title="Delete permanently"
                  onClick={() => window.confirm(`Permanently delete episode ${e.id}? This cannot be undone.`) && deleteEpisode(e.id)}
                >
                  ✕
                </button>
              </td>
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  )
}
