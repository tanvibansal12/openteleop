import { describe, expect, it } from 'vitest'
import * as THREE from 'three'
import { pitchOf } from './pitch'

describe('pitchOf', () => {
  it('equals asin of the world-z component of the chosen EE axis', () => {
    for (const [a, b, c] of [[0.3, -1.1, 0.4], [1.2, 0.2, -2.0], [-0.5, 1.4, 0.9]]) {
      const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(a, b, c))
      const m = new THREE.Matrix4().makeRotationFromQuaternion(q).elements // column-major
      for (let axis = 0; axis < 3; axis++) {
        expect(pitchOf([q.w, q.x, q.y, q.z], axis)).toBeCloseTo(Math.asin(m[axis * 4 + 2]), 12)
      }
    }
  })
})
