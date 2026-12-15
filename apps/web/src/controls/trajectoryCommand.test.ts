import { describe, expect, it } from 'vitest'
import { trajectoryCommand } from './trajectoryCommand'
import type { WaypointDraft } from '../stores/teleop'

const wp = (id: number, arm: string, gripper: WaypointDraft['gripper'], pitch?: number): WaypointDraft => ({
  id, arm, pos: [id / 10, 0, 0.1], quat: [1, 0, 0, 0], gripper, ...(pitch !== undefined ? { pitch } : {}),
})

describe('trajectoryCommand', () => {
  const list = [wp(1, 'left', 'none'), wp(2, 'right', 'close'), wp(3, 'left', 'close'), wp(4, 'left', 'open')]

  it("sends only the chosen arm's waypoints, in order, with gripper openings", () => {
    const c = trajectoryCommand(list, 'left', true, 0.05)
    expect(c).toMatchObject({ type: 'trajectory_run', arm: 'left', speed: 0.05 })
    expect(c.waypoints.map((w) => w.position[0])).toEqual([0.1, 0.3, 0.4])
    expect(c.waypoints.map((w) => w.gripper)).toEqual([null, 0, 1])
    expect(c.waypoints[0].quaternion).toEqual([1, 0, 0, 0])
  })

  it('omits orientation for position-IK arms and forwards the pitch', () => {
    const c = trajectoryCommand([wp(1, 'arm', 'none', -1.2)], 'arm', false, 0.1)
    expect(c.waypoints[0].quaternion).toBeNull()
    expect(c.waypoints[0].approach_pitch).toBe(-1.2)
  })
})
