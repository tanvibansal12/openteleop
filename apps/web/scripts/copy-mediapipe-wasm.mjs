// Copy the MediaPipe Tasks WASM runtime from node_modules into public/ so hand tracking
// runs fully offline (no CDN). Runs before dev/build.
import { cpSync, existsSync, mkdirSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'

const root = join(dirname(fileURLToPath(import.meta.url)), '..')
const src = join(root, 'node_modules', '@mediapipe', 'tasks-vision', 'wasm')
const dst = join(root, 'public', 'mediapipe', 'wasm')
if (!existsSync(src)) {
  console.error('missing @mediapipe/tasks-vision; run npm ci')
  process.exit(1)
}
mkdirSync(dst, { recursive: true })
cpSync(src, dst, { recursive: true })
console.log('copied MediaPipe wasm ->', dst)
