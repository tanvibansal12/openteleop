// Drafted waypoints and the straight-line path the robot will follow (exactly the path the
// backend validates: from the arm's current target through each waypoint in order).
import { Line } from '@react-three/drei'
import { useTeleop } from '../stores/teleop'
import type { Vec3 } from '../networking/protocol'

const COLOR = { none: '#d0d0d0', open: '#57ab5a', close: '#e5534b' } as const

export function TrajectoryPath() {
  const mode = useTeleop((s) => s.mode)
  const waypoints = useTeleop((s) => s.waypoints)
  const ee = useTeleop((s) => s.state?.ee)
  const run = useTeleop((s) => s.state?.trajectory ?? null)
  const reach = useTeleop((s) => s.caps?.workspace.max[0] ?? 0.5)
  if (mode !== 'trajectory' || waypoints.length === 0) return null
  const arms = [...new Set(waypoints.map((w) => w.arm))]
  const r = 0.018 * reach
  return (
    <group>
      {arms.map((arm) => {
        const wps = waypoints.filter((w) => w.arm === arm)
        const start = ee?.find((e) => e.arm === arm)?.pos
        const pts: Vec3[] = [...(start && !(run?.status === 'running' && run.arm === arm) ? [start] : []), ...wps.map((w) => w.pos)]
        const reached = run && run.arm === arm ? run.reached : 0
        return (
          <group key={arm}>
            {pts.length > 1 && <Line points={pts} color="#f0c674" lineWidth={1.5} dashed dashSize={0.01} gapSize={0.006} />}
            {wps.map((w, i) => (
              <mesh key={w.id} position={w.pos}>
                <sphereGeometry args={[w.gripper === 'none' ? r * 0.6 : r, 16, 10]} />
                <meshBasicMaterial color={COLOR[w.gripper]} transparent opacity={i < reached ? 0.3 : 0.9} depthTest={false} />
              </mesh>
            ))}
          </group>
        )
      })}
    </group>
  )
}
