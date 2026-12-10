import { useTeleop, type ControlMode } from '../stores/teleop'
import { TaskPanel } from '../tasks/TaskPanel'

const MODES: { id: ControlMode; label: string; hint: string }[] = [
  { id: 'direct', label: 'Direct manipulation', hint: 'Drag the end effector; IK in the loop' },
  { id: 'joint', label: 'Joint control', hint: 'Per-joint position targets' },
  { id: 'cartesian', label: 'Cartesian jog', hint: 'Incremental moves + keyboard' },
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
        <div className="list-item disabled" title="Planned: bimanual ALOHA-style embodiment">
          <span>ALOHA bimanual</span><span className="dim">planned</span>
        </div>
      </section>
      <TaskPanel />
      <section className="panel">
        <header>Control mode</header>
        {MODES.map((m) => (
          <button key={m.id} className={`list-item ${mode === m.id ? 'active' : ''}`} onClick={() => set({ mode: m.id })} title={m.hint}>
            <span>{m.label}</span>
          </button>
        ))}
        <div className="list-item disabled" title="Planned (MediaPipe, local)"><span>Webcam hand tracking</span><span className="dim">planned</span></div>
      </section>
      <section className="panel">
        <header>Backend</header>
        <label className="radio"><input type="radio" checked readOnly /> MuJoCo simulation</label>
        <label className="radio disabled" title="Hardware adapters are not implemented. Real hardware will require explicit activation and an independent physical e-stop.">
          <input type="radio" disabled /> Hardware <span className="dim">not implemented</span>
        </label>
      </section>
      <section className="panel">
        <header>Scene</header>
        <select value={caps?.scene ?? 'cubes'} onChange={(e) => caps && select(caps.robot_id, e.target.value)}>
          <option value="cubes">Cubes on ground plane</option>
          <option value="pick_place">Cubes + target zone</option>
          <option value="empty">Empty</option>
        </select>
        <label className="check"><input type="checkbox" checked={showCollision} onChange={(e) => set({ showCollision: e.target.checked })} /> Collision geometry</label>
      </section>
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
