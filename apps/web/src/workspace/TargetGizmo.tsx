// Operator target for one arm: marker + (for the selected arm) translate/rotate gizmo.
// The target is an *intent*; the robot is drawn from actual state and may lag or
// fail to reach it. Unreachable targets are coloured, never silently accepted.
import { useEffect, useMemo, useRef } from 'react'
import * as THREE from 'three'
import { TransformControls, Line } from '@react-three/drei'
import { useFrame } from '@react-three/fiber'
import { hasControl, useTeleop } from '../stores/teleop'
import { streamTarget } from './targetSender'
import type { QuatWXYZ, Vec3 } from '../networking/protocol'
import { IK_COLORS, ikColor } from './ikColor'

export function TargetGizmo({ arm, rotate }: { arm: string; rotate: boolean }) {
  const obj = useRef<THREE.Group>(null)
  const sphere = useRef<THREE.MeshBasicMaterial>(null)
  const lineRef = useRef<{ geometry: { setPositions(p: number[]): void } } | null>(null)
  const caps = useTeleop((s) => s.caps)
  const armCaps = caps?.arms.find((a) => a.id === arm)
  const targetVersion = useTeleop((s) => s.targetVersion)
  const armed = useTeleop((s) => (s.state?.armed ?? false) && hasControl(s))
  const selected = useTeleop((s) => s.selectedArm === arm)
  const hasTarget = useTeleop((s) => arm in s.targets)
  const size = 0.08 * (caps?.workspace.max[0] ?? 0.5) // scale with robot reach
  const markerR = size * 0.18

  // Programmatic target changes (init, reset, snap, jog, webcam) -> gizmo object.
  useEffect(() => {
    const t = useTeleop.getState().targets[arm]
    if (!t || !obj.current) return
    obj.current.position.set(...t.pos)
    obj.current.quaternion.set(t.quat[1], t.quat[2], t.quat[3], t.quat[0])
  }, [targetVersion, hasTarget, arm])

  const onChange = () => {
    const o = obj.current
    if (!o) return
    const pos: Vec3 = [o.position.x, o.position.y, o.position.z]
    const quat: QuatWXYZ = [o.quaternion.w, o.quaternion.x, o.quaternion.y, o.quaternion.z]
    const q = useTeleop.getState().moveTarget(arm, pos, quat, false)
    if (q !== quat) o.quaternion.set(q[1], q[2], q[3], q[0]) // translate turned it with the base
    streamTarget('gizmo', arm)
  }

  const tmp = useMemo(() => [0, 0, 0, 0, 0, 0], [])
  useFrame(() => {
    const { state, targets } = useTeleop.getState()
    if (sphere.current) sphere.current.color.set(ikColor(state?.ik[arm], state?.armed ?? false))
    const ee = state?.ee.find((e) => e.arm === arm)
    const t = targets[arm]
    if (ee && t && lineRef.current) {
      tmp.splice(0, 6, ...ee.pos, ...t.pos)
      lineRef.current.geometry.setPositions(tmp)
    }
  })

  if (!armCaps || !hasTarget) return null
  const pose = armCaps.ik_mode === 'pose'
  return (
    <>
      <group ref={obj}>
        <mesh onPointerDown={(e) => {
          e.stopPropagation()
          useTeleop.getState().set({ selectedArm: arm })
        }}>
          <sphereGeometry args={[markerR, 20, 12]} />
          <meshBasicMaterial ref={sphere} color={IK_COLORS.idle} depthTest={false} transparent opacity={selected ? 0.9 : 0.5} />
        </mesh>
        {pose && <axesHelper args={[size * (selected ? 0.8 : 0.5)]} />}
      </group>
      {armed && selected && (
        <TransformControls
          object={obj as React.RefObject<THREE.Object3D>}
          mode={rotate && pose ? 'rotate' : 'translate'}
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
