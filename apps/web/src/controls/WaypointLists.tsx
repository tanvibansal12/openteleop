// Save / load waypoint lists (all arms together): named saves in this browser, per robot, and
// download / upload as a JSON file to share. Loading replaces the current list and never moves
// the robot; Run checks the loaded path like any other.
import { useRef, useState } from 'react'
import { useTeleop } from '../stores/teleop'
import { newWaypointId } from './targetActions'
import { deleteList, parseWaypointFile, saveList, savedLists, toWaypointFile } from './waypointFile'

const count = (n: number) => `${n} waypoint${n === 1 ? '' : 's'}`

export function WaypointLists({ disabled }: { disabled: boolean }) {
  const caps = useTeleop((s) => s.caps)
  const robotId = caps?.robot_id ?? ''
  const arms = caps?.arms.map((a) => a.id) ?? [] // derived here: a selector returning a new array would re-render forever
  const waypoints = useTeleop((s) => s.waypoints)
  const speed = useTeleop((s) => s.trajSpeed)
  const set = useTeleop((s) => s.set)
  const [name, setName] = useState('')
  const [pick, setPick] = useState('')
  const [msg, setMsg] = useState<{ ok: boolean; text: string } | null>(null)
  const [, bump] = useState(0) // re-read storage after save / delete
  const file = useRef<HTMLInputElement>(null)
  if (!robotId) return null
  const lists = savedLists(robotId)
  const names = Object.keys(lists).sort()

  const load = (data: unknown, label: string) => {
    try {
      const r = parseWaypointFile(data, robotId, arms)
      set({ waypoints: r.waypoints.map((w) => ({ ...w, id: newWaypointId() })), trajSpeed: r.speed, trajError: null })
      setMsg({ ok: true, text: `loaded ${label}: ${count(r.waypoints.length)} (Run checks the path)` })
    } catch (e) {
      setMsg({ ok: false, text: `${label}: ${(e as Error).message}` })
    }
  }
  const save = () => {
    const n = name.trim()
    if (!n) return
    saveList(robotId, n, toWaypointFile(robotId, speed, waypoints))
    setName('')
    setPick(n)
    bump((x) => x + 1)
    setMsg({ ok: true, text: `saved "${n}" (${count(waypoints.length)}, this browser)` })
  }
  const download = () => {
    const blob = new Blob([JSON.stringify(toWaypointFile(robotId, speed, waypoints), null, 1)], { type: 'application/json' })
    const a = document.createElement('a')
    a.href = URL.createObjectURL(blob)
    a.download = `waypoints_${robotId}.json`
    a.click()
    URL.revokeObjectURL(a.href)
  }
  const upload = async (f: File | undefined) => {
    if (!f) return
    try {
      load(JSON.parse(await f.text()), f.name)
    } catch {
      setMsg({ ok: false, text: `${f.name}: not valid JSON` })
    }
  }

  return (
    <div className="wp-lists">
      <div className="section-label">Saved lists <span className="dim">all arms</span></div>
      <div className="row">
        <input className="mono" placeholder="name" value={name} maxLength={40} disabled={disabled} onChange={(e) => setName(e.target.value)} onKeyDown={(e) => e.key === 'Enter' && save()} />
        <button className="btn-xs" disabled={disabled || !name.trim() || waypoints.length === 0} onClick={save}>Save</button>
      </div>
      <div className="row">
        <select value={pick} disabled={disabled || names.length === 0} onChange={(e) => setPick(e.target.value)} aria-label="Saved waypoint list">
          <option value="">{names.length ? 'choose…' : 'none saved'}</option>
          {names.map((n) => <option key={n} value={n}>{n} ({lists[n].waypoints?.length ?? 0})</option>)}
        </select>
        <button className="btn-xs" disabled={disabled || !pick} onClick={() => load(lists[pick], `"${pick}"`)} title="Replaces the current waypoints">Load</button>
        <button className="btn-xs" disabled={disabled || !pick} onClick={() => { deleteList(robotId, pick); setPick(''); bump((x) => x + 1) }}>Delete</button>
      </div>
      <div className="row">
        <button className="btn-xs" disabled={waypoints.length === 0} onClick={download}>Download JSON</button>
        <button className="btn-xs" disabled={disabled} onClick={() => file.current?.click()}>Load file…</button>
        <input ref={file} type="file" accept="application/json,.json" hidden onChange={(e) => { void upload(e.target.files?.[0]); e.target.value = '' }} />
      </div>
      {msg && <div className={`hint ${msg.ok ? '' : 'err'}`}>{msg.text}</div>}
    </div>
  )
}
