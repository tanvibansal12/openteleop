import type { GripperAction, WaypointDraft } from '../stores/teleop'
import type { TrajectoryWaypoint } from '../networking/protocol'

const OPENING: Record<GripperAction, number | null> = { none: null, open: 1, close: 0 }

export interface ArmRef {
  id: string
  poseIk: boolean // pose-IK arms send the waypoint orientation; position-only arms do not
}

/** trajectory_run with one path per arm that has waypoints (arm order as given), each in list
 *  order. All paths start together and are checked together by the backend. */
export function trajectoryCommand(waypoints: WaypointDraft[], arms: ArmRef[], speed: number) {
  const paths = arms
    .map((a) => ({
      arm: a.id,
      waypoints: waypoints
        .filter((w) => w.arm === a.id)
        .map(
          (w): TrajectoryWaypoint => ({
            position: w.pos,
            quaternion: a.poseIk ? w.quat : null,
            approach_pitch: w.pitch ?? null,
            gripper: OPENING[w.gripper],
          }),
        ),
    }))
    .filter((p) => p.waypoints.length > 0)
  return { type: 'trajectory_run' as const, speed, paths }
}
