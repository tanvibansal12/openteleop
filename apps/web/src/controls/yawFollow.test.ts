import { describe, expect, it } from 'vitest'
import * as THREE from 'three'
import { followYaw } from './yawFollow'
import type { QuatWXYZ, Vec3 } from '../networking/protocol'

const toThree = (q: QuatWXYZ) => new THREE.Quaternion(q[1], q[2], q[3], q[0])

describe('followYaw', () => {
  const pivot: Vec3 = [0.1, -0.2, 0.3]
  const q0: QuatWXYZ = (() => {
    const t = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.4, -0.7, 0.2))
    return [t.w, t.x, t.y, t.z]
  })()

  it('rotates by exactly the azimuth change about world z', () => {
    const prev: Vec3 = [0.4, -0.2, 0.25] // azimuth 0 around the pivot
    const next: Vec3 = [0.1, 0.1, 0.1] // azimuth +90 deg (height is irrelevant)
    const q = toThree(followYaw(pivot, prev, next, q0))
    const expected = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2).multiply(toThree(q0))
    expect(q.angleTo(expected)).toBeLessThan(1e-6) // angleTo = 2 acos|dot|: ~1e-8 rad resolution
  })

  it('leaves orientation unchanged for radial or vertical moves, near the axis, or without a pivot', () => {
    const prev: Vec3 = [0.4, -0.2, 0.25]
    expect(followYaw(pivot, prev, [0.6, -0.2, 0.1], q0)).toEqual(q0)
    expect(followYaw(pivot, prev, [0.4, -0.2, 0.5], q0)).toEqual(q0)
    expect(followYaw(pivot, [0.11, -0.2, 0.3], [0.1, -0.19, 0.3], q0)).toEqual(q0)
    expect(followYaw(null, prev, [0.1, 0.1, 0.1], q0)).toEqual(q0)
  })

  it('composes: many small moves sum to the total azimuth change, across the +-180 deg cut', () => {
    // Rotations by d and d - 2 pi are equal, but the unwrapped one flips q -> -q: the commanded
    // quaternion must stay sign-continuous from step to step (checked below).
    const at = (a: number): Vec3 => [pivot[0] + 0.3 * Math.cos(a), pivot[1] + 0.3 * Math.sin(a), 0.3]
    const a0 = Math.PI - 0.1 // the path crosses +pi, where atan2 jumps by 2 pi
    let q = q0
    let p = at(a0)
    for (let i = 1; i <= 40; i++) {
      const n = at(a0 + (0.3 * i) / 40)
      const prevQ = q
      q = followYaw(pivot, p, n, q)
      expect(q[0] * prevQ[0] + q[1] * prevQ[1] + q[2] * prevQ[2] + q[3] * prevQ[3]).toBeGreaterThan(0.99)
      p = n
    }
    const expected = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), 0.3).multiply(toThree(q0))
    expect(toThree(q).angleTo(expected)).toBeLessThan(1e-6) // angleTo = 2 acos|dot|: ~1e-8 rad resolution
  })
})

