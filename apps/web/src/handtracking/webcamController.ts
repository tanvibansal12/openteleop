// Runs camera -> MediaPipe -> HandTeleop -> the shared command pipeline.
import type { HandLandmarker } from '@mediapipe/tasks-vision'
import { useTeleop } from '../stores/teleop'
import { snapTargetToEe } from '../controls/targetActions'
import { streamTarget } from '../workspace/targetSender'
import { viewBasis } from '../workspace/viewBasis'
import type { Vec3 } from '../networking/protocol'
import { createHandLandmarker, type Delegate } from './mediapipe'
import { HandTeleop, type HandOutput } from './handTeleop'
import type { Landmark } from './gestures'

const STALE_MS = 250 // no new video frame for this long => tracking lost

export interface WebcamStats {
  running: boolean
  loading: boolean
  delegate: Delegate | null
  fps: number
  inferMs: number
  score: number
  out: HandOutput | null
  landmarks: Landmark[] | null
  error: string | null
}

export class WebcamController {
  readonly teleop = new HandTeleop()
  enabled = false // operator's "webcam control active" switch
  stats: WebcamStats = { running: false, loading: false, delegate: null, fps: 0, inferMs: 0, score: 0, out: null, landmarks: null, error: null }
  onUpdate: (() => void) | null = null
  private landmarker: HandLandmarker | null = null
  private stream: MediaStream | null = null
  private video: HTMLVideoElement | null = null
  private frameHandle = 0
  private watchdog: number | undefined
  private lastFrame = 0
  private lastVideoTime = -1
  private anchorPos: Vec3 | null = null
  private anchorArm: string | null = null // arm being driven; fixed per engagement
  private anchorBasis: { right: Vec3; into: Vec3 } | null = null

  async start(video: HTMLVideoElement): Promise<void> {
    try {
      this.stats.error = null
      this.stats.loading = true
      this.onUpdate?.()
      if (!this.landmarker) {
        const { landmarker, delegate } = await createHandLandmarker()
        this.landmarker = landmarker
        this.stats.delegate = delegate
      }
      this.stream = await navigator.mediaDevices.getUserMedia({ video: { width: 640, height: 480, facingMode: 'user' }, audio: false })
      video.srcObject = this.stream
      await video.play()
      this.video = video
      this.stats.loading = false
      this.stats.running = true
      this.lastFrame = performance.now()
      this.loop()
      this.watchdog = window.setInterval(() => this.checkStale(), 100)
    } catch (e) {
      this.stats.error = e instanceof Error ? `${e.name}: ${e.message}` : String(e)
      this.stats.loading = false
      this.stop()
    }
    this.onUpdate?.()
  }

  stop(): void {
    window.cancelAnimationFrame(this.frameHandle)
    window.clearInterval(this.watchdog)
    this.stream?.getTracks().forEach((t) => t.stop())
    this.stream = null
    if (this.video) this.video.srcObject = null
    this.video = null
    if (this.stats.running) this.process(null, 0, 1) // engaged -> hold
    this.stats.running = false
    this.onUpdate?.()
  }

  dispose(): void {
    this.stop()
    this.landmarker?.close()
    this.landmarker = null
  }

  private active(): boolean {
    const s = useTeleop.getState()
    return this.enabled && s.mode === 'webcam' && !!s.state?.armed && !s.state.playback
  }

  private loop = (): void => {
    this.frameHandle = window.requestAnimationFrame(this.loop)
    const v = this.video
    if (!v || !this.landmarker || v.readyState < 2 || v.currentTime === this.lastVideoTime) return
    this.lastVideoTime = v.currentTime
    const now = performance.now()
    const res = this.landmarker.detectForVideo(v, now)
    const inferMs = performance.now() - now
    const dt = now - this.lastFrame
    this.lastFrame = now
    this.stats.fps = this.stats.fps ? 0.9 * this.stats.fps + 0.1 * (1000 / Math.max(dt, 1)) : 1000 / Math.max(dt, 1)
    this.stats.inferMs = this.stats.inferMs ? 0.9 * this.stats.inferMs + 0.1 * inferMs : inferMs
    const lm = res.landmarks[0] ?? null
    this.process(lm, res.handedness[0]?.[0]?.score ?? 0, v.videoWidth / v.videoHeight, now)
  }

  private checkStale(): void {
    if (this.stats.running && performance.now() - this.lastFrame > STALE_MS) this.process(null, 0, 1)
  }

  private process(lm: Landmark[] | null, score: number, aspect: number, now = performance.now()): void {
    const out = this.teleop.step({ t: now / 1000, landmarks: lm, score, aspect }, this.active())
    this.stats.score = score
    this.stats.landmarks = lm
    this.stats.out = out
    const s = useTeleop.getState()
    for (const ev of out.events) {
      if (ev === 'anchor') {
        const arm = s.selectedArm
        if (!s.targets[arm]) snapTargetToEe(arm)
        const t = useTeleop.getState().targets[arm]
        this.anchorArm = arm
        this.anchorPos = t ? ([...t.pos] as Vec3) : null
        this.anchorBasis = { right: [...viewBasis.right] as Vec3, into: [...viewBasis.into] as Vec3 } // frozen per engagement
      } else if (ev === 'hold') {
        // Stop at the MEASURED pose: the last target may be ahead of the velocity-limited robot.
        const arm = this.anchorArm ?? s.selectedArm
        this.anchorPos = null
        snapTargetToEe(arm)
        streamTarget('webcam', arm)
        s.pushLog('warn', 'hand tracking lost: holding position')
      } else if (ev === 'grip_close' || ev === 'grip_open') {
        s.send({ type: 'gripper', opening: ev === 'grip_close' ? 0 : 1, source: 'webcam', arm: this.anchorArm ?? s.selectedArm })
      } else if (ev === 'calibrated') {
        const c = this.teleop.calibration
        if (c) s.pushLog('info', `hand calibrated: palm ${(c.palmSize * 100).toFixed(1)} % of image height, jitter ${(c.jitter * 1000).toFixed(2)} ‰`)
      }
    }
    const arm = this.anchorArm
    const target = arm ? s.targets[arm] : undefined
    if (out.offset && this.anchorPos && this.anchorBasis && arm && target) {
      const [r, u, f] = out.offset
      const { right, into } = this.anchorBasis
      const p: Vec3 = [0, 1, 2].map((i) => this.anchorPos![i] + r * right[i] + f * into[i] + (i === 2 ? u : 0)) as Vec3
      s.setTarget(arm, p, target.quat, true)
      streamTarget('webcam', arm)
    }
    this.onUpdate?.()
  }
}
