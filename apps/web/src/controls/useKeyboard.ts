// Keyboard teleop: drives the same target/IK pipeline as the gizmo.
import { useEffect } from 'react'
import { useTeleop } from '../stores/teleop'
import { addWaypointFromCursor, jog, setPitch, stepLockedJoint } from './targetActions'

const STEP_M = 0.005
const KEYMAP: Record<string, [number, number]> = { w: [0, 1], s: [0, -1], a: [1, 1], d: [1, -1], e: [2, 1], q: [2, -1] }

export function useKeyboard(): void {
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement || e.metaKey || e.ctrlKey) return
      const s = useTeleop.getState()
      const k = e.key.toLowerCase()
      if (k === ' ') {
        e.preventDefault()
        s.send({ type: 'stop' })
        return
      }
      const arms = s.caps?.arms ?? []
      const n = Number(k)
      if (Number.isInteger(n) && n >= 1 && n <= arms.length) {
        s.set({ selectedArm: arms[n - 1].id })
        return
      }
      if (!s.state?.armed) return
      if (k in KEYMAP) {
        const [axis, sign] = KEYMAP[k]
        jog(axis, sign * STEP_M, 'keyboard')
      } else if (k === 'z' || k === 'x') {
        setPitch(((k === 'z' ? -5 : 5) * Math.PI) / 180, true, 'keyboard') // pitch down / up
      } else if (k === 'p' && !e.repeat && s.mode === 'trajectory') {
        addWaypointFromCursor()
      } else if (k === 'c' || k === 'v') {
        stepLockedJoint(((k === 'c' ? -5 : 5) * Math.PI) / 180, 'keyboard') // wrist roll
      } else if (k === 't' && !e.repeat) {
        const top = s.caps?.arms.find((a) => a.id === s.selectedArm)?.top_down_pitch
        if (top !== null && top !== undefined) setPitch(top, false, 'keyboard')
      } else if (k === 'g' && !e.repeat) {
        const i = Math.max(0, arms.findIndex((a) => a.id === s.selectedArm))
        s.send({ type: 'gripper', opening: (s.state.gripper.goal[i] ?? 0) > 0.5 ? 0 : 1, source: 'keyboard', arm: arms[i]?.id })
      }
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [])
}
