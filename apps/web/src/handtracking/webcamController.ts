// Runs camera -> MediaPipe -> HandTeleop(s) -> the shared command pipeline.
//
// Single-hand mode: one drive; the arm it moves is the selected arm at the moment of engagement.
// Both-hands mode (multi-arm robots): the operator's left hand drives the robot's first arm and
// the right hand the second (HandAssigner decides which detection is which hand). Each drive has
// its own state machine: clutch, pinch-to-grip and tracking-loss hold are per hand, so losing one
// hand holds only that arm.
import type { HandLandmarker } from '@mediapipe/tasks-vision'
import { useTeleop } from '../stores/teleop'
import { snapTargetToEe } from '../controls/targetActions'
import { streamTarget } from '../workspace/targetSender'
import { viewBasis } from '../workspace/viewBasis'
import type { Vec3 } from '../networking/protocol'
import { createHandLandmarker, type Delegate } from './mediapipe'
import { HandTeleop, type HandOutput, type HandTeleopConfig } from './handTeleop'
import { HandAssigner, type Detection, type Side } from './twoHands'
import type { Landmark } from './gestures'

const STALE_MS = 250 // no new video frame for this long => tracking lost

export type DriveId = 'single' | Side

interface Drive {
  teleop: HandTeleop
  anchorArm: string | null // arm being driven; fixed per engagement
  anchorPos: Vec3 | null
  anchorBasis: { right: Vec3; into: Vec3 } | null
  out: HandOutput | null
  score: number
}

export interface DriveStats {
  out: HandOutput | null
  score: number
  calibrated: boolean
  arm: string | null
}

export interface WebcamStats {
  running: boolean
  loading: boolean
  delegate: Delegate | null
  fps: number
  inferMs: number
  /** Hands to draw, tagged with the drive they feed (null: detected but unused). */
  hands: { landmarks: Landmark[]; drive: DriveId | null }[]
  drives: Partial<Record<DriveId, DriveStats>>
  error: string | null
}

const newDrive = (): Drive => ({ teleop: new HandTeleop(), anchorArm: null, anchorPos: null, anchorBasis: null, out: null, score: 0 })

export class WebcamController {
  enabled = false // operator's "webcam control active" switch
  private bimanual = false
  readonly drives: Record<DriveId, Drive> = { single: newDrive(), left: newDrive(), right: newDrive() }
  private readonly assigner = new HandAssigner()
  stats: WebcamStats = { running: false, loading: false, delegate: null, fps: 0, inferMs: 0, hands: [], drives: {}, error: null }
  onUpdate: (() => void) | null = null
  private landmarker: HandLandmarker | null = null
  private stream: MediaStream | null = null
  private video: HTMLVideoElement | null = null
  private frameHandle = 0
  private watchdog: number | undefined
  private lastFrame = 0
  private lastVideoTime = -1

  /** Drives used in the current mode. */
  activeDrives(): DriveId[] {
    return this.bimanual ? ['left', 'right'] : ['single']
  }

  isBimanual(): boolean {
    return this.bimanual
  }

  /** Switch modes; any engaged drive first holds (as on tracking loss), so nothing jumps. */
  setBimanual(on: boolean): void {
    if (on === this.bimanual) return
    const now = performance.now()
    for (const id of this.activeDrives()) this.stepDrive(id, null, 0, 1, now)
    this.bimanual = on
    this.assigner.reset()
    this.onUpdate?.()
  }

  /** Apply a settings change to every drive. */
  configure(patch: Partial<HandTeleopConfig>): void {
    for (const d of Object.values(this.drives)) Object.assign(d.teleop.cfg, patch)
  }

  /** Calibrate the drives of the current mode (both hands in view, open and still). */
  startCalibration(): void {
    for (const id of this.activeDrives()) this.drives[id].teleop.startCalibration()
    this.assigner.reset()
  }

  calibrated(): boolean {
    return this.activeDrives().every((id) => this.drives[id].teleop.calibration !== null)
  }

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
    if (this.stats.running) this.process([], 1) // engaged -> hold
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
    const dets: Detection[] = res.landmarks.map((lm, i) => ({ landmarks: lm, score: res.handedness[i]?.[0]?.score ?? 0 }))
    this.process(dets, v.videoWidth / v.videoHeight, now)
  }

  private checkStale(): void {
    if (this.stats.running && performance.now() - this.lastFrame > STALE_MS) this.process([], 1)
  }

  /** One camera frame (or a staleness tick with no detections). */
  process(dets: Detection[], aspect: number, now = performance.now()): void {
    const hands: WebcamStats['hands'] = []
    if (this.bimanual) {
      const a = this.assigner.assign(dets, now / 1000, aspect)
      for (const side of ['left', 'right'] as Side[]) {
        const d = a[side]
        if (d) hands.push({ landmarks: d.landmarks, drive: side })
        this.stepDrive(side, d?.landmarks ?? null, d?.score ?? 0, aspect, now)
      }
      for (const d of dets) if (d !== a.left && d !== a.right) hands.push({ landmarks: d.landmarks, drive: null })
    } else {
      const best = [...dets].sort((x, y) => y.score - x.score)[0]
      if (best) hands.push({ landmarks: best.landmarks, drive: 'single' })
      for (const d of dets) if (d !== best) hands.push({ landmarks: d.landmarks, drive: null })
      this.stepDrive('single', best?.landmarks ?? null, best?.score ?? 0, aspect, now)
    }
    this.stats.hands = hands
    this.stats.drives = Object.fromEntries(
      this.activeDrives().map((id) => {
        const d = this.drives[id]
        return [id, { out: d.out, score: d.score, calibrated: d.teleop.calibration !== null, arm: this.armFor(id) }]
      }),
    )
    this.onUpdate?.()
  }

  /** Arm a drive moves: fixed by side in both-hands mode, else the selected arm. */
  private armFor(id: DriveId): string | null {
    const s = useTeleop.getState()
    const arms = s.caps?.arms ?? []
    if (id === 'left') return arms[0]?.id ?? null
    if (id === 'right') return arms[1]?.id ?? null
    return this.drives.single.anchorArm ?? s.selectedArm
  }

  private stepDrive(id: DriveId, lm: Landmark[] | null, score: number, aspect: number, now: number): void {
    const drive = this.drives[id]
    const out = drive.teleop.step({ t: now / 1000, landmarks: lm, score, aspect }, this.active() && this.armFor(id) !== null)
    drive.out = out
    drive.score = score
    const s = useTeleop.getState()
    const label = id === 'single' ? 'hand' : `${id} hand`
    for (const ev of out.events) {
      if (ev === 'anchor') {
        const arm = id === 'single' ? s.selectedArm : this.armFor(id)
        if (!arm) continue
        if (!s.targets[arm]) snapTargetToEe(arm)
        const t = useTeleop.getState().targets[arm]
        drive.anchorArm = arm
        drive.anchorPos = t ? ([...t.pos] as Vec3) : null
        drive.anchorBasis = { right: [...viewBasis.right] as Vec3, into: [...viewBasis.into] as Vec3 } // frozen per engagement
      } else if (ev === 'hold') {
        // Stop at the MEASURED pose: the last target may be ahead of the velocity-limited robot.
        const arm = drive.anchorArm ?? this.armFor(id)
        drive.anchorPos = null
        if (arm) {
          snapTargetToEe(arm)
          streamTarget('webcam', arm)
        }
        s.pushLog('warn', `${label} tracking lost: holding ${arm ?? 'position'}`)
      } else if (ev === 'grip_close' || ev === 'grip_open') {
        const arm = drive.anchorArm ?? this.armFor(id)
        if (arm) s.send({ type: 'gripper', opening: ev === 'grip_close' ? 0 : 1, source: 'webcam', arm })
      } else if (ev === 'calibrated') {
        const c = drive.teleop.calibration
        if (c) s.pushLog('info', `${label} calibrated: palm ${(c.palmSize * 100).toFixed(1)} % of image height, jitter ${(c.jitter * 1000).toFixed(2)} ‰`)
      }
    }
    const arm = drive.anchorArm
    const target = arm ? s.targets[arm] : undefined
    if (out.offset && drive.anchorPos && drive.anchorBasis && arm && target) {
      const [r, u, f] = out.offset
      const { right, into } = drive.anchorBasis
      const p: Vec3 = [0, 1, 2].map((i) => drive.anchorPos![i] + r * right[i] + f * into[i] + (i === 2 ? u : 0)) as Vec3
      s.moveTarget(arm, p, target.quat, true)
      streamTarget('webcam', arm)
    }
  }
}
