import { describe, expect, it } from 'vitest'
import { deleteList, parseWaypointFile, saveList, savedLists, toWaypointFile, WAYPOINT_FORMAT } from './waypointFile'
import type { WaypointDraft } from '../stores/teleop'

const wps: WaypointDraft[] = [
  { id: 1, arm: 'left', pos: [0.1, 0.2, 0.3], quat: [1, 0, 0, 0], gripper: 'open' },
  { id: 2, arm: 'right', pos: [-0.1, 0.0, 0.2], quat: [0, 1, 0, 0], gripper: 'close', pitch: -1.2 },
]
const arms = ['left', 'right']

class MemStorage implements Storage {
  private m = new Map<string, string>()
  get length() { return this.m.size }
  clear() { this.m.clear() }
  getItem(k: string) { return this.m.get(k) ?? null }
  key(i: number) { return [...this.m.keys()][i] ?? null }
  removeItem(k: string) { this.m.delete(k) }
  setItem(k: string, v: string) { this.m.set(k, v) }
}

describe('waypoint files', () => {
  it('round-trips through JSON exactly (ids are not stored)', () => {
    const f = JSON.parse(JSON.stringify(toWaypointFile('aloha', 0.07, wps)))
    expect(f.format).toBe(WAYPOINT_FORMAT)
    const { speed, waypoints } = parseWaypointFile(f, 'aloha', arms)
    expect(speed).toBe(0.07)
    expect(waypoints).toEqual(wps.map(({ id: _id, ...w }) => w))
  })

  it('refuses a list made for another robot (world positions are robot-specific)', () => {
    const f = toWaypointFile('aloha', 0.05, wps)
    expect(() => parseWaypointFile(f, 'so101', ['arm'])).toThrow(/made for aloha, not so101/)
  })

  it.each([
    ['unknown format', (f: any) => { f.format = 'other/2' }, /unsupported format/],
    ['empty', (f: any) => { f.waypoints = [] }, /no waypoints/],
    ['unknown arm', (f: any) => { f.waypoints[0].arm = 'middle' }, /waypoint 1: unknown arm/],
    ['NaN position', (f: any) => { f.waypoints[1].position[2] = Number.NaN }, /waypoint 2: position/],
    ['short quaternion', (f: any) => { f.waypoints[0].quaternion = [1, 0, 0] }, /waypoint 1: quaternion/],
    ['zero quaternion', (f: any) => { f.waypoints[0].quaternion = [0, 0, 0, 0] }, /zero quaternion/],
    ['bad gripper', (f: any) => { f.waypoints[0].gripper = 'half' }, /gripper must be/],
    ['pitch out of range', (f: any) => { f.waypoints[1].approach_pitch = 2 }, /approach_pitch/],
    ['too many for one arm', (f: any) => { f.waypoints = Array(51).fill(f.waypoints[0]) }, /more than 50 waypoints for arm left/],
  ])('rejects %s', (_name, mutate, msg) => {
    const f = toWaypointFile('aloha', 0.05, wps)
    mutate(f)
    expect(() => parseWaypointFile(f, 'aloha', arms)).toThrow(msg)
  })

  it('normalises quaternions and falls back to a safe speed', () => {
    const f = toWaypointFile('aloha', 5, [{ ...wps[0], quat: [2, 0, 0, 0] }])
    const r = parseWaypointFile(f, 'aloha', arms)
    expect(r.waypoints[0].quat).toEqual([1, 0, 0, 0])
    expect(r.speed).toBe(0.05)
  })

  it('stores named lists per robot and tolerates a corrupt entry', () => {
    const s = new MemStorage()
    saveList('aloha', 'pick', toWaypointFile('aloha', 0.05, wps), s)
    saveList('so101', 'other', toWaypointFile('so101', 0.05, []), s)
    expect(Object.keys(savedLists('aloha', s))).toEqual(['pick'])
    deleteList('aloha', 'pick', s)
    expect(savedLists('aloha', s)).toEqual({})
    expect(Object.keys(savedLists('so101', s))).toEqual(['other'])
    s.setItem('openteleop.waypoints.aloha', '{not json')
    expect(savedLists('aloha', s)).toEqual({})
  })
})
