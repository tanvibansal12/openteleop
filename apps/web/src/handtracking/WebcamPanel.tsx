// Webcam teleop panel. The controller (camera, MediaPipe, state machine) lives in a ref and is
// only touched from effects and event handlers; render reads an immutable 10 Hz snapshot.
import { useEffect, useRef, useState } from 'react'
import { useTeleop } from '../stores/teleop'
import { WebcamController, type DriveId, type WebcamStats } from './webcamController'
import { HAND_CONNECTIONS } from './mediapipe'
import type { HandStatus } from './handTeleop'

const STATUS_TEXT: Record<HandStatus, string> = {
  inactive: 'inactive — enable control and arm the robot',
  uncalibrated: 'not calibrated',
  calibrating: 'calibrating — hold an open hand still',
  no_hand: 'no hand in view',
  acquiring: 'acquiring…',
  clutched: 'clutch (fist) — robot holds, reposition your hand',
  engaged: 'engaged — robot follows your hand',
  lost: 'tracking lost — robot holding',
}
const STATUS_COLOR: Partial<Record<HandStatus, string>> = { engaged: '#57ab5a', clutched: '#e0a33a', lost: '#ff5a4f', calibrating: '#539bf5' }
// Hand outline colour in both-hands mode (matches the per-arm episode path colours).
const DRIVE_COLOR: Record<DriveId, string | null> = { single: null, left: '#b083f0', right: '#39c5cf' }

interface Snapshot {
  stats: WebcamStats
  calibrated: boolean
  bimanual: boolean
}

function drawOverlay(cv: HTMLCanvasElement, v: HTMLVideoElement, ctl: WebcamController): void {
  const g = cv.getContext('2d')
  if (!g) return
  const w = cv.clientWidth * devicePixelRatio
  const h = cv.clientHeight * devicePixelRatio
  if (cv.width !== w || cv.height !== h) {
    cv.width = w
    cv.height = h
  }
  g.setTransform(-1, 0, 0, 1, w, 0) // mirrored, like a selfie view
  g.clearRect(0, 0, w, h)
  if (v.readyState >= 2) g.drawImage(v, 0, 0, w, h)
  g.lineWidth = 2 * devicePixelRatio
  for (const { landmarks: lm, drive } of ctl.stats.hands) {
    const status = drive ? ctl.stats.drives[drive]?.out?.status : undefined
    g.strokeStyle = drive === null ? '#555555' : (DRIVE_COLOR[drive] ?? STATUS_COLOR[status ?? 'no_hand'] ?? '#bbbbbb')
    for (const { start, end } of HAND_CONNECTIONS) {
      g.beginPath()
      g.moveTo(lm[start].x * w, lm[start].y * h)
      g.lineTo(lm[end].x * w, lm[end].y * h)
      g.stroke()
    }
  }
}

export function WebcamPanel() {
  const ctl = useRef<WebcamController | null>(null)
  const video = useRef<HTMLVideoElement>(null)
  const canvas = useRef<HTMLCanvasElement>(null)
  const [snap, setSnap] = useState<Snapshot | null>(null)
  const caps = useTeleop((s) => s.caps)
  const armed = useTeleop((s) => s.state?.armed ?? false)

  // UI-owned settings, synced into the controller.
  const [enabled, setEnabled] = useState(false)
  const multiArm = (caps?.arms.length ?? 1) > 1
  const [bothHands, setBothHands] = useState(false)
  const bimanual = multiArm && bothHands
  const [depthEnabled, setDepthEnabled] = useState(true)
  const [scaleByRobot, setScaleByRobot] = useState<Record<string, number>>({})
  const robotId = caps?.robot_id ?? ''
  const scale = scaleByRobot[robotId] ?? +(1.1 * (caps?.workspace.max[0] ?? 0.45)).toFixed(2) // default follows reach

  useEffect(() => {
    const c = new WebcamController()
    ctl.current = c
    let last = 0
    const publish = () => setSnap({ stats: { ...c.stats }, calibrated: c.calibrated(), bimanual: c.isBimanual() })
    c.onUpdate = () => {
      if (canvas.current && video.current) drawOverlay(canvas.current, video.current, c)
      const now = performance.now()
      if (now - last > 100) {
        last = now
        publish()
      }
    }
    publish()
    return () => {
      c.dispose()
      ctl.current = null
    }
  }, [])

  useEffect(() => {
    const c = ctl.current
    if (!c) return
    c.enabled = enabled
    c.configure({ depthEnabled, scale })
    c.setBimanual(bimanual)
  }, [enabled, depthEnabled, scale, bimanual]) // runs after the mount effect above (declaration order)

  const st = snap?.stats
  const running = st?.running ?? false
  const driveIds: DriveId[] = snap?.bimanual ? ['left', 'right'] : ['single']
  const statusOf = (id: DriveId): HandStatus => st?.drives[id]?.out?.status ?? (st?.drives[id]?.calibrated ? 'no_hand' : 'uncalibrated')
  return (
    <section className="panel">
      <header>
        Webcam hand tracking
        {running ? (
          <button className="btn-xs" onClick={() => ctl.current?.stop()}>Stop camera</button>
        ) : (
          <button className="btn-xs" disabled={st?.loading} onClick={() => video.current && void ctl.current?.start(video.current)}>
            {st?.loading ? 'Loading…' : 'Start camera'}
          </button>
        )}
      </header>
      <div className="webcam-view">
        <video ref={video} playsInline muted />
        <canvas ref={canvas} />
        {!running && <div className="webcam-off">{st?.loading ? 'loading hand model…' : 'camera off'}</div>}
      </div>
      {st?.error && <div className="hint warn">{st.error}</div>}
      {multiArm && (
        <label className="check" title="Left hand drives the left arm, right hand the right arm (as seen in the mirrored view)">
          <input type="checkbox" checked={bothHands} onChange={(e) => setBothHands(e.target.checked)} /> Both hands (one per arm)
        </label>
      )}
      {driveIds.map((id) => {
        const status = statusOf(id)
        const fixedArm = id === 'left' ? caps?.arms[0]?.id : id === 'right' ? caps?.arms[1]?.id : undefined
        const label = id === 'single' ? 'status' : `${id} hand → ${st?.drives[id]?.arm ?? fixedArm ?? '—'}`
        return (
          <div className="kv" key={id}>
            <span style={{ color: DRIVE_COLOR[id] ?? undefined }}>{label}</span>
            <span className="mono" style={{ color: STATUS_COLOR[status] }}>{STATUS_TEXT[status]}</span>
          </div>
        )
      })}
      <div className="btn-row" style={{ margin: '4px 0' }}>
        <button className="btn-xs" disabled={!running} onClick={() => ctl.current?.startCalibration()}>
          {snap?.calibrated ? 'Recalibrate' : 'Calibrate'}
        </button>
        <label className="check" style={{ marginLeft: 8 }}>
          <input type="checkbox" checked={enabled} disabled={!snap?.calibrated} onChange={(e) => setEnabled(e.target.checked)} />
          Control active
        </label>
      </div>
      {!armed && enabled && <div className="hint warn">Robot is disarmed: arm it to move.</div>}
      <div className="kv"><span>scale</span><span className="mono">{scale.toFixed(2)} m / frame height</span></div>
      <input
        type="range"
        min={0.1}
        max={2}
        step={0.05}
        value={scale}
        onChange={(e) => setScaleByRobot((m) => ({ ...m, [robotId]: Number(e.target.value) }))}
      />
      <label className="check">
        <input type="checkbox" checked={depthEnabled} onChange={(e) => setDepthEnabled(e.target.checked)} />
        Depth from hand size (relative, noisy)
      </label>
      <div className="kv mono dim">
        <span>{(st?.fps ?? 0).toFixed(0)} fps · {(st?.inferMs ?? 0).toFixed(1)} ms · {st?.delegate ?? '—'}</span>
        <span>
          {driveIds
            .map((id) => `${id === 'single' ? '' : id[0].toUpperCase() + ' '}conf ${(st?.drives[id]?.score ?? 0).toFixed(2)} · pinch ${st?.drives[id]?.out?.pinch?.toFixed(2) ?? '—'}`)
            .join(' | ')}
        </span>
      </div>
      <div className="hint">
        Open hand: robot follows, relative to where you engaged. Fist: clutch — robot holds while you reposition.
        Pinch thumb + index: close gripper; release: open. Losing the hand stops the robot. Left/right and up/down
        follow the 3D view; depth uses apparent hand size and is not metric.
        {multiArm && ' Both hands: each hand has its own clutch, grip and stop; calibrate with both hands open and still.'}
      </div>
      <div className="hint">Video is processed locally in this tab; only target poses are sent to the backend.</div>
    </section>
  )
}
