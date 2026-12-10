import { useTeleop } from '../stores/teleop'

/** Declared Cartesian workspace limit (targets are clamped to this box server-side). */
export function WorkspaceBox() {
  const ws = useTeleop((s) => s.caps?.workspace)
  if (!ws) return null
  const c = ws.min.map((v, i) => (v + ws.max[i]) / 2) as [number, number, number]
  const d = ws.min.map((v, i) => ws.max[i] - v) as [number, number, number]
  return (
    <mesh position={c}>
      <boxGeometry args={d} />
      <meshBasicMaterial color="#5aa0ff" wireframe transparent opacity={0.12} />
    </mesh>
  )
}
