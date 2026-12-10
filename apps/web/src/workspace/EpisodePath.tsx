// Recorded end-effector path of the selected episode (world frame, from measured state).
import { Line } from '@react-three/drei'
import { useTeleop } from '../stores/teleop'

export function EpisodePath() {
  const traj = useTeleop((s) => s.trajectory)
  const robotId = useTeleop((s) => s.caps?.robot_id)
  if (!traj || traj.robot_id !== robotId || traj.ee_pos.length < 2) return null
  const first = traj.ee_pos[0]
  const last = traj.ee_pos[traj.ee_pos.length - 1]
  return (
    <group>
      <Line points={traj.ee_pos} color="#b083f0" lineWidth={1.5} transparent opacity={0.85} />
      <mesh position={first}><sphereGeometry args={[0.004, 12, 8]} /><meshBasicMaterial color="#57ab5a" /></mesh>
      <mesh position={last}><sphereGeometry args={[0.004, 12, 8]} /><meshBasicMaterial color="#e5534b" /></mesh>
    </group>
  )
}
