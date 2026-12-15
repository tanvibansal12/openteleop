import { snapTargetToEe } from '../controls/targetActions'
import { useTeleop, type ControlMode } from '../stores/teleop'
import { TaskPanel } from '../tasks/TaskPanel'
import { CameraPanel } from './CameraPanel'
import { BackendPanel } from './BackendPanel'

const MODES: { id: ControlMode; label: string; hint: string }[] = [
  { id: 'direct', label: 'Direct manipulation', hint: 'Drag the end effector; IK in the loop' },
  { id: 'joint', label: 'Joint control', hint: 'Per-joint position targets' },
  { id: 'cartesian', label: 'Cartesian jog', hint: 'Incremental moves + keyboard' },
  { id: 'webcam', label: 'Webcam hand tracking', hint: 'MediaPipe, runs locally in the browser' },
  { id: 'gamepad', label: 'Gamepad', hint: 'Browser Gamepad API; hold LT to move' },
  { id: 'trajectory', label: 'Waypoint trajectory', hint: 'Place waypoints, then the robot follows the checked path' },
]

export function LeftSidebar() {
  const robots = useTeleop((s) => s.robots)
  const caps = useTeleop((s) => s.caps)
  const mode = useTeleop((s) => s.mode)
  const showCollision = useTeleop((s) => s.showCollision)
  const { send, set } = useTeleop.getState()
  const select = (robot_id: string, scene: string) => send({ type: 'select_robot', robot_id, scene })
  return (
    <aside className="sidebar left">
      <section className="panel">
        <header>Robots</header>
        {robots.map((r) => (
          <button
            key={r.id}
            className={`list-item ${caps?.robot_id === r.id ? 'active' : ''}`}
            onClick={() => select(r.id, caps?.scene ?? 'cubes')}
          >
            <span>{r.display_name}</span>
            <span className="dim">{r.topology.replace('_', '-')}</span>
          </button>
        ))}
      </section>
      <TaskPanel />
      <section className="panel">
        <header>Control mode</header>
        {MODES.map((m) => (
          <button key={m.id} className={`list-item ${mode === m.id ? 'active' : ''}`} onClick={() => {
            // The target is a free cursor in trajectory mode: re-anchor it on the real gripper when
            // entering or leaving, so nothing jumps to a cursor position.
            if ((m.id === 'trajectory') !== (mode === 'trajectory')) snapTargetToEe()
            set({ mode: m.id })
          }} title={m.hint}>
            <span>{m.label}</span>
          </button>
        ))}
      </section>
      <BackendPanel />
      <section className="panel">
        <header>Scene</header>
        <select value={caps?.scene ?? 'cubes'} onChange={(e) => caps && select(caps.robot_id, e.target.value)}>
          <option value="cubes">Cubes on ground plane</option>
          <option value="pick_place">Cubes + target zone</option>
          <option value="container">Cubes + open box</option>
          <option value="empty">Empty</option>
        </select>
        <label className="check"><input type="checkbox" checked={showCollision} onChange={(e) => set({ showCollision: e.target.checked })} /> Collision geometry</label>
      </section>
      <CameraPanel />
      {caps && (
        <section className="panel small">
          <header>Model</header>
          <div className="dim">{caps.source}</div>
          <div className="dim">License: {caps.license}</div>
          {caps.notes.map((n) => <div key={n} className="hint">{n}</div>)}
        </section>
      )}
    </aside>
  )
}
