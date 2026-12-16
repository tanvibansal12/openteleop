// Waypoint trajectory: place waypoints with the target cursor (drag, gizmo or keys), then the
// backend checks the whole path (IK + collision) and the robot follows it at the chosen speed.
// Nothing moves if any part of the path is rejected.
import { useTeleop, type GripperAction, type WaypointDraft } from '../stores/teleop'
import { addWaypointFromCursor } from './targetActions'
import { trajectoryCommand } from './trajectoryCommand'
import { fmtMm } from './format'
import { useSelectedArm } from './arms'
import { ArmTabs } from './ArmTabs'
import { WaypointLists } from './WaypointLists'

export function TrajectoryPanel() {
  const { arm } = useSelectedArm()
  const all = useTeleop((s) => s.waypoints)
  const speed = useTeleop((s) => s.trajSpeed)
  const err = useTeleop((s) => s.trajError)
  const run = useTeleop((s) => s.state?.trajectory ?? null)
  const armed = useTeleop((s) => s.state?.armed ?? false)
  const set = useTeleop((s) => s.set)
  const send = useTeleop((s) => s.send)
  if (!arm) return null
  const wps = all.filter((w) => w.arm === arm.id)
  const running = run?.status === 'running'
  // Run sends every arm's waypoints at once (bimanual: both arms move together, checked together).
  const runArms = new Set(all.map((w) => w.arm)).size
  const total = (d: Record<string, number>) => Object.values(d).reduce((x, y) => x + y, 0)
  const update = (id: number, patch: Partial<WaypointDraft>) => set({ waypoints: all.map((w) => (w.id === id ? { ...w, ...patch } : w)), trajError: null })
  const move = (id: number, d: -1 | 1) => {
    const i = all.findIndex((w) => w.id === id)
    // Swap with the neighbouring waypoint of the same arm.
    let j = i + d
    while (j >= 0 && j < all.length && all[j].arm !== arm.id) j += d
    if (j < 0 || j >= all.length) return
    const next = [...all]
    ;[next[i], next[j]] = [next[j], next[i]]
    set({ waypoints: next, trajError: null })
  }
  return (
    <section className="panel">
      <header>
        Waypoint trajectory
        <ArmTabs />
      </header>
      <div className="hint">
        Move the target (drag the gripper, the gizmo, or <kbd>W</kbd><kbd>S</kbd><kbd>A</kbd><kbd>D</kbd><kbd>Q</kbd><kbd>E</kbd>
        {arm.approach_axis !== null ? <>, <kbd>Z</kbd><kbd>X</kbd><kbd>T</kbd> pitch</> : null}): it is a cursor here and does not move the robot. Press <kbd>P</kbd> or Add to drop a waypoint.
      </div>
      <div className="row">
        <button className="btn-xs" disabled={!armed || running} onClick={addWaypointFromCursor}>+ Add waypoint (P)</button>
        <button className="btn-xs" disabled={running || wps.length === 0} onClick={() => set({ waypoints: all.filter((w) => w.arm !== arm.id), trajError: null })}>Clear</button>
      </div>
      {wps.length === 0 ? (
        <div className="dim">No waypoints yet.</div>
      ) : (
        <table className="cart mono">
          <thead><tr><th>#</th><th>x</th><th>y</th><th>z mm</th><th>gripper</th><th /></tr></thead>
          <tbody>
            {wps.map((w, i) => (
              <tr key={w.id} className={run && i < (run.reached[arm.id] ?? 0) ? 'dim' : undefined}>
                <td>{i + 1}</td>
                <td>{fmtMm(w.pos[0])}</td>
                <td>{fmtMm(w.pos[1])}</td>
                <td>{fmtMm(w.pos[2])}</td>
                <td>
                  <select value={w.gripper} disabled={running} onChange={(e) => update(w.id, { gripper: e.target.value as GripperAction })} title="Gripper command on arrival">
                    <option value="none">—</option>
                    <option value="open">open</option>
                    <option value="close">close</option>
                  </select>
                </td>
                <td>
                  <button className="btn-xs" disabled={running || i === 0} onClick={() => move(w.id, -1)} title="Earlier">↑</button>
                  <button className="btn-xs" disabled={running || i === wps.length - 1} onClick={() => move(w.id, 1)} title="Later">↓</button>
                  <button className="btn-xs" disabled={running} onClick={() => set({ waypoints: all.filter((x) => x.id !== w.id), trajError: null })} title="Remove">✕</button>
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      <div className="kv">
        <span>speed</span>
        <span className="mono">
          <input type="range" min={0.01} max={0.2} step={0.01} value={speed} disabled={running} onChange={(e) => set({ trajSpeed: Number(e.target.value) })} />{' '}
          {(speed * 100).toFixed(0)} cm/s
        </span>
      </div>
      <div className="row">
        {running ? (
          <button className="btn stop" onClick={() => send({ type: 'trajectory_cancel' })}>Cancel</button>
        ) : (
          <button className="btn" disabled={!armed || all.length === 0} title={armed ? (runArms > 1 ? 'Check every arm\'s path, together, then follow them at the same time' : 'Check the whole path, then follow it') : 'Arm the robot first'} onClick={() => {
            // Read the store at click time: a waypoint added since the last render must not be dropped.
            const cur = useTeleop.getState()
            const arms = (cur.caps?.arms ?? []).map((a) => ({ id: a.id, poseIk: a.ik_mode === 'pose' }))
            send(trajectoryCommand(cur.waypoints, arms, cur.trajSpeed))
          }}>
            {runArms > 1 ? `Run ${runArms} arms (${all.length})` : `Run (${all.length})`}
          </button>
        )}
      </div>
      {err && <div className="hint err">Rejected, nothing moved: {err}</div>}
      {run && (
        <div className="kv">
          <span>status</span>
          <span className="mono">
            {run.status === 'running' && `running ${run.t.toFixed(1)} / ${run.duration.toFixed(1)} s · reached ${total(run.reached)}/${total(run.waypoints)}`}
            {run.status === 'done' && `done (${total(run.waypoints)} waypoints, ${run.duration.toFixed(1)} s)`}
            {run.status === 'cancelled' && `cancelled: ${run.reason ?? ''} · reached ${total(run.reached)}/${total(run.waypoints)}`}
          </span>
        </div>
      )}
      <WaypointLists disabled={running} />
      <div className="hint">The robot leaves from where it is now, moves in straight lines through the waypoints and stops at the last. STOP, any manual command, disarming or a reset cancel it.</div>
    </section>
  )
}
