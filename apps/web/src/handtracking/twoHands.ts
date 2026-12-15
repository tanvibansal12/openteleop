// Assigns detected hands to the operator's left / right hand for bimanual control. Pure.
//
// MediaPipe's handedness label assumes a mirrored (selfie) input image; we feed raw camera frames,
// so the label is not relied on. Instead:
//   * Side: the operator's LEFT hand appears on the LEFT of the mirrored view the operator sees,
//     i.e. at LARGER raw image x (the camera faces the operator). Used with no recent history.
//   * Continuity: while both hands were seen recently, identities follow the nearest previous palm
//     centre, so hands crossing the midline keep their arms.
import { palmCenter, type Landmark } from './gestures'

export type Side = 'left' | 'right'

export interface Detection {
  landmarks: Landmark[]
  score: number
}

export interface Assignment {
  left: Detection | null
  right: Detection | null
}

export const FRESH_S = 0.3 // [s] a hand's last position is used for identity this long
export const MATCH_RADIUS = 0.25 // [image heights] a lone hand further than this from its track is re-sided

interface Track {
  center: [number, number]
  t: number
}

const dist = (a: [number, number], b: [number, number]) => Math.hypot(a[0] - b[0], a[1] - b[1])

export class HandAssigner {
  private tracks: Partial<Record<Side, Track>> = {}

  reset(): void {
    this.tracks = {}
  }

  assign(detections: Detection[], t: number, aspect: number): Assignment {
    const dets = detections
      .filter((d) => d.landmarks.length === 21 && d.landmarks.every((p) => Number.isFinite(p.x) && Number.isFinite(p.y)))
      .sort((a, b) => b.score - a.score)
      .slice(0, 2)
    const centers = dets.map((d) => palmCenter(d.landmarks, aspect))
    const fresh = (s: Side): Track | undefined => {
      const tr = this.tracks[s]
      return tr && t - tr.t <= FRESH_S ? tr : undefined
    }
    const bySide = (c: [number, number]): Side => (c[0] > 0.5 * aspect ? 'left' : 'right')
    const out: Assignment = { left: null, right: null }
    const L = fresh('left')
    const R = fresh('right')

    if (dets.length === 2) {
      let leftIdx: number
      if (L && R) {
        const keep = dist(centers[0], L.center) + dist(centers[1], R.center)
        const swap = dist(centers[0], R.center) + dist(centers[1], L.center)
        leftIdx = keep <= swap ? 0 : 1
      } else {
        leftIdx = centers[0][0] >= centers[1][0] ? 0 : 1 // larger raw x = operator's left
      }
      out.left = dets[leftIdx]
      out.right = dets[1 - leftIdx]
      this.tracks.left = { center: centers[leftIdx], t }
      this.tracks.right = { center: centers[1 - leftIdx], t }
    } else if (dets.length === 1) {
      const c = centers[0]
      let side = bySide(c)
      const candidates = (['left', 'right'] as Side[])
        .map((s) => ({ s, tr: fresh(s) }))
        .filter((x): x is { s: Side; tr: Track } => !!x.tr)
        .map((x) => ({ s: x.s, d: dist(c, x.tr.center) }))
        .sort((a, b) => a.d - b.d)
      if (candidates.length && candidates[0].d <= MATCH_RADIUS) side = candidates[0].s
      out[side] = dets[0]
      this.tracks[side] = { center: c, t }
    }
    return out
  }
}
