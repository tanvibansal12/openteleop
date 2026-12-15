// MediaPipe HandLandmarker, loaded entirely from this origin: WASM copied from node_modules
// (scripts/copy-mediapipe-wasm.mjs) and the model fetched with a pinned checksum
// (scripts/fetch_assets.sh). Video frames never leave the browser.
import { FilesetResolver, HandLandmarker } from '@mediapipe/tasks-vision'

export type Delegate = 'GPU' | 'CPU'

export async function createHandLandmarker(): Promise<{ landmarker: HandLandmarker; delegate: Delegate }> {
  const fileset = await FilesetResolver.forVisionTasks('/mediapipe/wasm')
  const make = (delegate: Delegate) =>
    HandLandmarker.createFromOptions(fileset, {
      baseOptions: { modelAssetPath: '/models/hand_landmarker.task', delegate },
      runningMode: 'VIDEO',
      numHands: 2, // both-hands mode; single-hand mode uses the most confident detection
      minHandDetectionConfidence: 0.6,
      minHandPresenceConfidence: 0.6,
      minTrackingConfidence: 0.6,
    })
  let result: { landmarker: HandLandmarker; delegate: Delegate }
  try {
    result = { landmarker: await make('GPU'), delegate: 'GPU' }
  } catch {
    result = { landmarker: await make('CPU'), delegate: 'CPU' }
  }
  // Warm-up: the first GPU inference compiles shaders and blocked the main thread for ~4.6 s
  // in testing. Pay that here, before the camera starts, not on the first live frame (where it
  // would stall pings/telemetry and trip tracking-loss detection).
  const blank = document.createElement('canvas')
  blank.width = 64
  blank.height = 48
  blank.getContext('2d')?.fillRect(0, 0, 64, 48)
  result.landmarker.detectForVideo(blank, performance.now())
  return result
}

export const HAND_CONNECTIONS = HandLandmarker.HAND_CONNECTIONS
