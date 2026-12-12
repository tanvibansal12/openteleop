import type { IkInfo } from '../networking/protocol'

export const IK_COLORS = { ok: '#e6e6e6', clamped: '#e0a33a', unreachable: '#ff5a4f', idle: '#7a7a7a' }

export function ikColor(ik: IkInfo | null | undefined, armed: boolean): string {
  if (!armed || !ik) return IK_COLORS.idle
  if (ik.status !== 'converged' || ik.collision) return IK_COLORS.unreachable
  if (ik.workspace_clamped) return IK_COLORS.clamped
  return IK_COLORS.ok
}
