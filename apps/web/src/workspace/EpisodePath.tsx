// Recorded end-effector paths of the selected episode, one per arm (world frame, measured state).
import { Line } from '@react-three/drei'
import { useTeleop } from '../stores/teleop'
import type { Vec3 } from '../networking/protocol'

const COLORS = ['#b083f0', '#39c5cf', '#e0a33a']

export function EpisodePath() {
  const traj = useTeleop((s) => s.trajectory)
  const robotId = useTeleop((s) => s.caps?.robot_id)
  if (!traj || traj.robot_id !== robotId || traj.ee_pos.length < 2) return null
  const nArms = traj.ee_pos[0].length
  return (
    <group>
      {Array.from({ length: nArms }, (_, a) => {
        const pts: Vec3[] = traj.ee_pos.map((row) => row[a])
        return (
          <group key={a}>
            <Line points={pts} color={COLORS[a % COLORS.length]} lineWidth={1.5} transparent opacity={0.85} />
            <mesh position={pts[0]}><sphereGeometry args={[0.004, 12, 8]} /><meshBasicMaterial color="#57ab5a" /></mesh>
            <mesh position={pts[pts.length - 1]}><sphereGeometry args={[0.004, 12, 8]} /><meshBasicMaterial color="#e5534b" /></mesh>
          </group>
        )
      })}
    </group>
  )
}
