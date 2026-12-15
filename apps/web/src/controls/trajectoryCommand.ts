import type { GripperAction, WaypointDraft } from '../stores/teleop'
import type { TrajectoryWaypoint } from '../networking/protocol'

const OPENING: Record<GripperAction, number | null> = { none: null, open: 1, close: 0 }

/** trajectory_run for one arm's waypoints, in list order (other arms' waypoints are not sent). */
export function trajectoryCommand(waypoints: WaypointDraft[], arm: string, poseIk: boolean, speed: number) {
  const wps: TrajectoryWaypoint[] = waypoints
    .filter((w) => w.arm === arm)
    .map((w) => ({
      position: w.pos,
      quaternion: poseIk ? w.quat : null,
      approach_pitch: w.pitch ?? null,
      gripper: OPENING[w.gripper],
    }))
  return { type: 'trajectory_run' as const, arm, speed, waypoints: wps }
}
