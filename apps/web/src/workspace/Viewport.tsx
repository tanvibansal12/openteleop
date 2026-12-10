import { useCallback, useEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { Canvas, useThree, type ThreeEvent } from '@react-three/fiber'
import { OrbitControls, GizmoHelper, GizmoViewport } from '@react-three/drei'
import type { OrbitControls as OrbitControlsImpl } from 'three-stdlib'
import { RobotModel } from './RobotModel'
import { TargetGizmo } from './TargetGizmo'
import { EeFrame } from './EeFrame'
import { WorkspaceBox } from './WorkspaceBox'
import { streamTarget } from './targetSender'
import { EpisodePath } from './EpisodePath'
import { ViewBasisTracker } from './viewBasis'
import { useTeleop } from '../stores/teleop'

// MuJoCo convention: +Z up. Must be set before any camera/control is created.
THREE.Object3D.DEFAULT_UP.set(0, 0, 1)

function Ground() {
  return (
    <group>
      <gridHelper args={[2, 40, '#3a3a3a', '#262626']} rotation={[Math.PI / 2, 0, 0]} />
      <gridHelper args={[2, 8, '#4a4a4a', '#4a4a4a']} rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 0.0002]} />
      <mesh receiveShadow position={[0, 0, -0.0005]}>
        <planeGeometry args={[4, 4]} />
        <meshStandardMaterial color="#161616" roughness={1} />
      </mesh>
      <axesHelper args={[0.1]} />
    </group>
  )
}

/** Free drag of the end effector in the camera-facing plane through the grab point. */
function useEeDrag() {
  const { camera, gl, raycaster } = useThree()
  return useCallback(
    (e: ThreeEvent<PointerEvent>) => {
      const st = useTeleop.getState()
      if (!st.state?.armed || st.mode !== 'direct' || !st.target || e.button !== 0) return
      e.stopPropagation()
      const n = new THREE.Vector3()
      camera.getWorldDirection(n)
      const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(n, e.point)
      const offset = new THREE.Vector3(...st.target.pos).sub(e.point)
      const ndc = new THREE.Vector2()
      const hit = new THREE.Vector3()
      useTeleop.getState().set({ eeDragging: true })
      document.body.style.cursor = 'grabbing'
      const move = (ev: PointerEvent) => {
        const r = gl.domElement.getBoundingClientRect()
        ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1)
        raycaster.setFromCamera(ndc, camera)
        if (!raycaster.ray.intersectPlane(plane, hit)) return
        const p = hit.add(offset)
        const s = useTeleop.getState()
        if (!s.target) return
        s.setTarget([p.x, p.y, p.z], s.target.quat, true)
        streamTarget('ee_drag')
      }
      const up = () => {
        window.removeEventListener('pointermove', move)
        window.removeEventListener('pointerup', up)
        useTeleop.getState().set({ eeDragging: false })
        document.body.style.cursor = ''
      }
      window.addEventListener('pointermove', move)
      window.addEventListener('pointerup', up)
    },
    [camera, gl, raycaster],
  )
}

function Scene({ rotate }: { rotate: boolean }) {
  const orbit = useRef<OrbitControlsImpl | null>(null)
  const caps = useTeleop((s) => s.caps)
  const mode = useTeleop((s) => s.mode)
  const onEeDown = useEeDrag()
  const eeDragging = useTeleop((s) => s.eeDragging)
  const replaying = useTeleop((s) => s.state?.playback != null)
  const { camera } = useThree()
  // Frame the camera from the robot's declared workspace (no per-robot constants).
  const reach = caps ? caps.workspace.max[0] : 0.5
  const scale = reach

  useEffect(() => {
    if (!caps) return
    camera.position.set(1.5 * reach, -1.5 * reach, 1.1 * reach)
    orbit.current?.target.set(0.35 * reach, 0, 0.3 * reach)
    orbit.current?.update()
  }, [caps, camera, reach])

  return (
    <>
      <color attach="background" args={['#111111']} />
      <hemisphereLight args={['#ffffff', '#202020', 0.9]} />
      <directionalLight position={[1, -1, 2]} intensity={1.6} castShadow shadow-mapSize={[2048, 2048]}>
        <orthographicCamera attach="shadow-camera" args={[-1, 1, 1, -1, 0.1, 5]} />
      </directionalLight>
      <Ground />
      <RobotModel onEePointerDown={onEeDown} />
      <EeFrame size={0.12 * scale} />
      <EpisodePath />
      <ViewBasisTracker />
      {mode !== 'joint' && !replaying && <TargetGizmo rotate={rotate} />}
      {mode !== 'joint' && <WorkspaceBox />}
      <OrbitControls ref={orbit} makeDefault enableDamping={false} enabled={!eeDragging} />
      <GizmoHelper alignment="bottom-right" margin={[56, 56]}>
        <GizmoViewport axisColors={['#e5534b', '#57ab5a', '#539bf5']} labelColor="#111" />
      </GizmoHelper>
    </>
  )
}

export function Viewport() {
  const [rotate, setRotate] = useState(false)
  const caps = useTeleop((s) => s.caps)
  const armed = useTeleop((s) => s.state?.armed ?? false)
  const mode = useTeleop((s) => s.mode)
  const playback = useTeleop((s) => s.state?.playback ?? null)
  const task = useTeleop((s) => (s.state?.task?.status === 'running' ? s.state.task : null))
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.target instanceof HTMLInputElement) return
      if (e.key === 'r' || e.key === 'R') setRotate((r) => !r)
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [])
  return (
    <div className="viewport">
      <Canvas shadows camera={{ fov: 40, near: 0.01, far: 50, position: [1, -1, 0.8] }} dpr={[1, 2]}>
        <Scene rotate={rotate} />
      </Canvas>
      <div className="viewport-hud">
        {playback && <span className="hud-replay">Replaying {playback.episode_id} ({playback.mode}) — not live; exit replay to control</span>}
        {task && <div className="hud-task">Task: {task.description}</div>}
        {!playback && mode === 'direct' && !armed && <span className="hud-warn">Disarmed — arm to move the target</span>}
        {!playback && mode === 'direct' && armed && (
          <span>
            Drag the gripper or gizmo ·{' '}
            {caps?.ik_mode === 'pose' ? <>gizmo: <b>{rotate ? 'rotate' : 'translate'}</b> (R)</> : 'position-only IK (5-DoF)'}
          </span>
        )}
      </div>
    </div>
  )
}
