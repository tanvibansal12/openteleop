// Horizontal operator frame derived from the 3D view (world +Z up). Written every rendered
// frame by <ViewBasisTracker/>; read (and frozen) by input devices that map "screen" motion.
import { useFrame } from '@react-three/fiber'
import * as THREE from 'three'
import type { Vec3 } from '../networking/protocol'

export const viewBasis: { right: Vec3; into: Vec3 } = { right: [0, -1, 0], into: [1, 0, 0] }

const fwd = new THREE.Vector3()
export function ViewBasisTracker(): null {
  useFrame(({ camera }) => {
    camera.getWorldDirection(fwd)
    fwd.z = 0
    if (fwd.lengthSq() < 1e-9) return // looking straight down: keep the last basis
    fwd.normalize()
    viewBasis.into = [fwd.x, fwd.y, 0]
    viewBasis.right = [fwd.y, -fwd.x, 0] // into × up(+Z)
  })
  return null
}
