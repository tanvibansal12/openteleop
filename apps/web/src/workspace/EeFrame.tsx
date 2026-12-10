// Actual end-effector frame of one arm, from simulation state (not from the commanded target).
import { useRef } from 'react'
import * as THREE from 'three'
import { useFrame } from '@react-three/fiber'
import { useTeleop } from '../stores/teleop'

export function EeFrame({ arm, size }: { arm: string; size: number }) {
  const g = useRef<THREE.Group>(null)
  useFrame(() => {
    const ee = useTeleop.getState().state?.ee.find((e) => e.arm === arm)
    if (!ee || !g.current) return
    const [w, x, y, z] = ee.quat
    g.current.position.set(...ee.pos)
    g.current.quaternion.set(x, y, z, w)
  })
  return (
    <group ref={g}>
      <axesHelper args={[size]} />
    </group>
  )
}
