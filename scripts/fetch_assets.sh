#!/usr/bin/env bash
# Fetch authentic robot descriptions from MuJoCo Menagerie at a pinned commit, and the
# MediaPipe hand landmarker model (checksum-pinned).
# Vendored files are NOT modified; scene composition happens in backend/openteleop/simulation/scene.py.
set -euo pipefail
MENAGERIE_COMMIT="526cc497b73413ecd990200b926be9357c6e6b26"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/robots/_vendor/mujoco_menagerie"
# MediaPipe hand landmarker model (Apache-2.0, Google), used in-browser for webcam teleop.
HAND_MODEL_URL="https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task"
HAND_MODEL_SHA256="fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1"
HAND_MODEL="$ROOT/apps/web/public/models/hand_landmarker.task"

fetch_hand_model() {
  if [[ -f "$HAND_MODEL" ]] && echo "$HAND_MODEL_SHA256  $HAND_MODEL" | shasum -a 256 -c --status; then
    echo "Hand landmarker model present"; return
  fi
  mkdir -p "$(dirname "$HAND_MODEL")"
  curl -sSfL -o "$HAND_MODEL.tmp" "$HAND_MODEL_URL"
  if ! echo "$HAND_MODEL_SHA256  $HAND_MODEL.tmp" | shasum -a 256 -c --status; then
    rm -f "$HAND_MODEL.tmp"; echo "hand_landmarker.task checksum mismatch" >&2; exit 1
  fi
  mv "$HAND_MODEL.tmp" "$HAND_MODEL"
  echo "Fetched hand landmarker model (sha256 verified)"
}
fetch_hand_model

DIRS=(robotstudio_so101 franka_emika_panda aloha i2rt_yam)
have_all() { for d in "${DIRS[@]}"; do [[ -d "$DEST/$d" ]] || return 1; done; }
if [[ -f "$DEST/.commit" && "$(cat "$DEST/.commit")" == "$MENAGERIE_COMMIT" ]] && have_all; then
  echo "Menagerie assets already present at $MENAGERIE_COMMIT"; exit 0
fi
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
git -C "$TMP" init -q
git -C "$TMP" remote add origin https://github.com/google-deepmind/mujoco_menagerie.git
git -C "$TMP" config core.sparseCheckout true
printf '%s/\n' "${DIRS[@]}" > "$TMP/.git/info/sparse-checkout"
git -C "$TMP" fetch -q --depth 1 --filter=blob:none origin "$MENAGERIE_COMMIT"
git -C "$TMP" checkout -q FETCH_HEAD
rm -rf "$DEST"; mkdir -p "$DEST"
for d in "${DIRS[@]}"; do cp -R "$TMP/$d" "$DEST/"; done
echo "$MENAGERIE_COMMIT" > "$DEST/.commit"
echo "Fetched Menagerie @ $MENAGERIE_COMMIT into $DEST"

