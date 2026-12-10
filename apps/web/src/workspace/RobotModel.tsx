// Renders the MuJoCo scene; body poses come exclusively from streamed simulation state.
import { useEffect, useState } from 'react'
import { useFrame } from '@react-three/fiber'
import type { ThreeEvent } from '@react-three/fiber'
import { loadModel, subtree, type LoadedModel } from '../robots/modelLoader'
import { useTeleop } from '../stores/teleop'

interface Props {
  onEePointerDown?: (e: ThreeEvent<PointerEvent>, arm: string) => void
}

export function RobotModel({ onEePointerDown }: Props) {
  const caps = useTeleop((s) => s.caps)
  const showCollision = useTeleop((s) => s.showCollision)
  const [model, setModel] = useState<LoadedModel | null>(null)
  const [eeBodies, setEeBodies] = useState<Map<number, string>>(new Map()) // body id -> arm id

  useEffect(() => {
    if (!caps) return
    const ctl = new AbortController()
    let loaded: LoadedModel | null = null
    loadModel(caps.robot_id, caps.scene, ctl.signal)
      .then((m) => {
        if (ctl.signal.aborted) {
          m.dispose() // resolved after cleanup (e.g. robot switched mid-load): discard
          return
        }
        loaded = m
        setModel(m)
        setEeBodies(new Map(caps.arms.flatMap((a) => [...subtree(m.desc, a.ee_body)].map((b) => [b, a.id] as const))))
      })
      .catch((e: unknown) => {
        if (!ctl.signal.aborted) useTeleop.getState().pushLog('error', `model load: ${String(e)}`)
      })
    return () => {
      ctl.abort()
      loaded?.dispose()
      setModel(null)
    }
  }, [caps])

  useEffect(() => {
    model?.collisionMeshes.forEach((m) => (m.visible = showCollision))
  }, [model, showCollision])

  useFrame(() => {
    if (!model || !caps) return
    const st = useTeleop.getState().state
    if (!st || st.robot_id !== caps.robot_id || st.bodies.length !== model.bodyGroups.length * 7) return
    const b = st.bodies
    for (let i = 0; i < model.bodyGroups.length; i++) {
      const o = i * 7
      const g = model.bodyGroups[i]
      g.position.set(b[o], b[o + 1], b[o + 2])
      g.quaternion.set(b[o + 4], b[o + 5], b[o + 6], b[o + 3]) // wxyz -> xyzw
    }
  })

  if (!model) return null
  return (
    <group>
      {model.bodyGroups.map((g, i) => (
        <primitive
          key={i}
          object={g}
          onPointerDown={eeBodies.has(i) && onEePointerDown ? (e: ThreeEvent<PointerEvent>) => onEePointerDown(e, eeBodies.get(i)!) : undefined}
          onPointerOver={eeBodies.has(i) ? () => (document.body.style.cursor = 'grab') : undefined}
          onPointerOut={eeBodies.has(i) ? () => (document.body.style.cursor = '') : undefined}
        />
      ))}
    </group>
  )
}
