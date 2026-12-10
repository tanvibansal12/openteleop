// Arm selection helpers for multi-arm robots.
import { useTeleop } from '../stores/teleop'
import type { ArmCaps, Capabilities } from '../networking/protocol'

export function useSelectedArm(): { arm: ArmCaps | undefined; index: number } {
  const caps = useTeleop((s) => s.caps)
  const selected = useTeleop((s) => s.selectedArm)
  const index = caps ? Math.max(0, caps.arms.findIndex((a) => a.id === selected)) : 0
  return { arm: caps?.arms[index], index }
}

/** Offset of an arm's gripper joints in the flat `state.gripper.q` vector. */
export function gripperOffset(caps: Capabilities, index: number): number {
  return caps.arms.slice(0, index).reduce((n, a) => n + (a.gripper?.joints.length ?? 0), 0)
}
