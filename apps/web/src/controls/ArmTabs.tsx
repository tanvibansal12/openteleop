// Arm selector tabs; renders nothing for single-arm robots.
import { useTeleop } from '../stores/teleop'

export function ArmTabs() {
  const caps = useTeleop((s) => s.caps)
  const selected = useTeleop((s) => s.selectedArm)
  if (!caps || caps.arms.length < 2) return null
  return (
    <span className="arm-tabs">
      {caps.arms.map((a, i) => (
        <button
          key={a.id}
          className={`btn-xs ${a.id === selected ? 'on' : ''}`}
          title={`Select ${a.id} arm (key ${i + 1})`}
          onClick={() => useTeleop.getState().set({ selectedArm: a.id })}
        >
          {a.id}
        </button>
      ))}
    </span>
  )
}
