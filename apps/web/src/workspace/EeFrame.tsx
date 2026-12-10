// Actual end-effector frame from simulation state (not from the commanded target).
import { useRef } from 'react'
import * as THREE from 'three'
import { useFrame } from '@react-three/fiber'
import { useTeleop } from '../stores/teleop'

export function EeFrame({ size }: { size: number }) {
  const g = useRef<THREE.Group>(null)
  useFrame(() => {
    const st = useTeleop.getState().state
    if (!st || !g.current) return
    const [w, x, y, z] = st.ee.quat
    g.current.position.set(...st.ee.pos)
    g.current.quaternion.set(x, y, z, w)
  })
  return (
    <group ref={g}>
      <axesHelper args={[size]} />
    </group>
  )
}
