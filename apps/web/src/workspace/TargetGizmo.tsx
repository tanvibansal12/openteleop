// Operator target: translation/rotation gizmo + direct drag of the end effector.
// The target is an *intent*; the robot is drawn from actual state and may lag or
// fail to reach it. Unreachable targets are coloured, never silently accepted.
import { useEffect, useMemo, useRef } from 'react'
import * as THREE from 'three'
import { TransformControls, Line } from '@react-three/drei'
import { useFrame } from '@react-three/fiber'
import { useTeleop } from '../stores/teleop'
import { streamTarget } from './targetSender'
import type { QuatWXYZ, Vec3 } from '../networking/protocol'
import { IK_COLORS, ikColor } from './ikColor'

export function TargetGizmo({ rotate }: { rotate: boolean }) {
  const obj = useRef<THREE.Group>(null)
  const sphere = useRef<THREE.MeshBasicMaterial>(null)
  const lineRef = useRef<{ geometry: { setPositions(p: number[]): void } } | null>(null)
  const caps = useTeleop((s) => s.caps)
  const targetVersion = useTeleop((s) => s.targetVersion)
  const armed = useTeleop((s) => s.state?.armed ?? false)
  const hasTarget = useTeleop((s) => s.target !== null)
  const size = 0.08 * (caps?.workspace.max[0] ?? 0.5) // scale with robot reach
  const markerR = size * 0.18

  // Programmatic target changes (init, reset, snap, nudge) -> gizmo object.
  useEffect(() => {
    const t = useTeleop.getState().target
    if (!t || !obj.current) return
    obj.current.position.set(...t.pos)
    obj.current.quaternion.set(t.quat[1], t.quat[2], t.quat[3], t.quat[0])
  }, [targetVersion, hasTarget])

  const onChange = () => {
    const o = obj.current
    if (!o) return
    const pos: Vec3 = [o.position.x, o.position.y, o.position.z]
    const quat: QuatWXYZ = [o.quaternion.w, o.quaternion.x, o.quaternion.y, o.quaternion.z]
    useTeleop.getState().setTarget(pos, quat, false)
    streamTarget('gizmo')
  }

  const tmp = useMemo(() => [0, 0, 0, 0, 0, 0], [])
  useFrame(() => {
    const { state, target } = useTeleop.getState()
    if (sphere.current) sphere.current.color.set(ikColor(state?.ik, state?.armed ?? false))
    if (state && target && lineRef.current) {
      tmp.splice(0, 6, ...state.ee.pos, ...target.pos)
      lineRef.current.geometry.setPositions(tmp)
    }
  })

  if (!caps || !hasTarget) return null
  return (
    <>
      <group ref={obj}>
        <mesh>
          <sphereGeometry args={[markerR, 20, 12]} />
          <meshBasicMaterial ref={sphere} color={IK_COLORS.idle} depthTest={false} transparent opacity={0.9} />
        </mesh>
        {caps.ik_mode === 'pose' && <axesHelper args={[size * 0.8]} />}
      </group>
      {armed && (
        <TransformControls
          object={obj as React.RefObject<THREE.Object3D>}
          mode={rotate && caps.ik_mode === 'pose' ? 'rotate' : 'translate'}
          space={rotate ? 'local' : 'world'}
          size={0.7}
          onObjectChange={onChange}
        />
      )}
      <Line
        ref={lineRef as never}
        points={[[0, 0, 0], [0, 0, 0]]}
        color="#9a9a9a"
        lineWidth={1}
        dashed
        dashSize={0.005}
        gapSize={0.004}
        depthTest={false}
      />
    </>
  )
}
