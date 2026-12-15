import { hasControl, useTeleop } from '../stores/teleop'
import { snapTargetToEe } from '../controls/targetActions'

export function TopBar() {
  const status = useTeleop((s) => s.status)
  const caps = useTeleop((s) => s.caps)
  const armed = useTeleop((s) => s.state?.armed ?? false)
  const simTime = useTeleop((s) => s.state?.sim_time ?? 0)
  const rtf = useTeleop((s) => s.state?.rtf ?? 0)
  const rtt = useTeleop((s) => s.rttMs)
  const lat = useTeleop((s) => s.cmdLatencyMs)
  const send = useTeleop((s) => s.send)
  const rec = useTeleop((s) => s.state?.recording ?? null)
  const replay = useTeleop((s) => s.state?.playback ?? null)
  const control = useTeleop(hasControl)
  const owner = useTeleop((s) => s.state?.owner ?? null)
  return (
    <div className="topbar">
      <span className="brand">OpenTeleop</span>
      <span className="sep" />
      <span className="mono">{caps?.display_name ?? '—'}</span>
      <span className={`pill ${status}`}><i />{status === 'open' ? 'connected' : status}</span>
      {caps && !caps.simulated ? (
        <span className="pill hw" title="Hardware backend: untested on a physical arm"><i />HARDWARE · untested</span>
      ) : (
        <span className="pill"><i className={caps ? 'sim' : ''} />{caps ? 'MuJoCo sim' : '—'}</span>
      )}
      <span className="metric mono" title="Simulated time / real-time factor (measured over 1 s)">t {simTime.toFixed(1)} s · RTF {rtf.toFixed(2)}</span>
      <span className="metric mono" title="WebSocket ping round-trip, EWMA">RTT {rtt === null ? '—' : `${rtt.toFixed(1)} ms`}</span>
      <span className="metric mono" title="Command sent → first state reflecting it (includes ≤33 ms telemetry period + 10 ms control tick), EWMA">
        cmd→state {lat === null ? '—' : `${lat.toFixed(0)} ms`}
      </span>
      {rec && <span className="pill rec"><i />REC {rec.duration.toFixed(0)} s</span>}
      {replay && <span className="pill replay"><i />REPLAY · {replay.mode}</span>}
      <span className="grow" />
      {!control && (
        <span className="pill viewonly" title="Only one window can drive the robot. Taking control stops the robot first.">
          <i />view only · window {owner} has control
        </span>
      )}
      {!control ? (
        <button className="btn" disabled={status !== 'open'} onClick={() => send({ type: 'take_control' })}>
          Take control
        </button>
      ) : (
        <button
          className={`btn ${armed ? 'armed' : ''}`}
          disabled={status !== 'open' || replay !== null}
          onClick={() => {
            send({ type: 'set_armed', armed: !armed })
            if (!armed) snapTargetToEe()
          }}
        >
          {armed ? 'Armed' : 'Arm'}
        </button>
      )}
      <button className="btn" disabled={status !== 'open' || caps?.simulated === false} title={caps?.simulated === false ? 'Not available on hardware' : undefined} onClick={() => send({ type: 'reset' })}>Reset</button>
      <button className="btn stop" disabled={status !== 'open'} onClick={() => send({ type: 'stop' })} title="Space">STOP</button>
    </div>
  )
}
