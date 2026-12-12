// Live camera views rendered by the backend from the current simulation state (during replay:
// the replayed state). Rendering happens on a backend worker thread, never in the control loop.
import { useEffect, useRef, useState } from 'react'
import { useTeleop } from '../stores/teleop'

const PERIOD_MS = 200 // ~5 Hz per camera; at most one request in flight per camera
// Stable fallback: a fresh [] per call makes the store snapshot change every render (infinite loop).
const NO_CAMERAS: string[] = []

function CameraView({ name }: { name: string }) {
  const img = useRef<HTMLImageElement>(null)
  const [error, setError] = useState<string | null>(null)
  useEffect(() => {
    let alive = true
    let url: string | null = null
    let timer: number | undefined
    const tick = async () => {
      const t0 = performance.now()
      try {
        const r = await fetch(`/api/cameras/${encodeURIComponent(name)}.png?t=${Date.now()}`, { cache: 'no-store' })
        if (!r.ok) throw new Error(`${r.status}`)
        const next = URL.createObjectURL(await r.blob())
        if (!alive) return URL.revokeObjectURL(next)
        if (img.current) img.current.src = next
        if (url) URL.revokeObjectURL(url)
        url = next
        setError(null)
      } catch (e) {
        if (alive) setError(String(e))
      }
      if (alive) timer = window.setTimeout(tick, Math.max(0, PERIOD_MS - (performance.now() - t0)))
    }
    void tick()
    return () => {
      alive = false
      window.clearTimeout(timer)
      if (url) URL.revokeObjectURL(url)
    }
  }, [name])
  return (
    <figure className="cam">
      <img ref={img} alt={`${name} camera`} />
      <figcaption className="mono">{name}{error ? <span className="warn"> · {error}</span> : null}</figcaption>
    </figure>
  )
}

export function CameraPanel() {
  const cameras = useTeleop((s) => s.caps?.cameras ?? NO_CAMERAS)
  const robotId = useTeleop((s) => s.caps?.robot_id)
  const scene = useTeleop((s) => s.caps?.scene)
  const [on, setOn] = useState(false)
  return (
    <section className="panel">
      <header>
        Cameras <span className="dim">{cameras.length}</span>
        <label className="check" style={{ marginLeft: 'auto' }}>
          <input type="checkbox" checked={on} onChange={(e) => setOn(e.target.checked)} /> live
        </label>
      </header>
      {on ? (
        cameras.map((c) => <CameraView key={`${robotId}/${scene}/${c}`} name={c} />)
      ) : (
        <div className="hint">Rendered from the simulation state (synthetic images). Recordings store state only; images are rendered on export.</div>
      )}
    </section>
  )
}
