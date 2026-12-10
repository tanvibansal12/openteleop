import { useTeleop } from '../stores/teleop'
import { RecordingControls } from '../recording/RecordingControls'
import { EpisodeList } from '../recording/EpisodeList'
import { PlaybackBar } from '../recording/PlaybackBar'
import { TrajectoryPlot } from '../recording/TrajectoryPlot'

export function BottomBar() {
  const log = useTeleop((s) => s.log)
  const st = useTeleop((s) => s.state)
  const caps = useTeleop((s) => s.caps)
  return (
    <footer className="bottombar">
      <div className="status mono">
        <span>physics {caps ? `${(1 / caps.timing.physics_dt).toFixed(0)} Hz` : '—'}</span>
        <span>control {caps ? `${(1 / caps.timing.control_dt).toFixed(0)} Hz` : '—'}</span>
        <span>telemetry 30 Hz</span>
        <span>contacts {st?.contacts ?? '—'}</span>
        <span>overruns {st?.control_overruns ?? '—'}</span>
        <span>owner {st?.owner ?? '—'}</span>
      </div>
      <PlaybackBar />
      <div className="bottom-grid">
        <RecordingControls />
        <EpisodeList />
        <div className="bottom-right">
          <TrajectoryPlot />
          <div className="log mono">
            {log.slice(-40).reverse().map((l, i) => (
              <div key={`${l.t}-${i}`} className={l.level}>
                <span className="dim">{new Date(l.t).toLocaleTimeString()}</span> {l.text}
              </div>
            ))}
          </div>
        </div>
      </div>
    </footer>
  )
}
