#!/usr/bin/env bash
# Fetch authentic robot descriptions from MuJoCo Menagerie at a pinned commit.
# Vendored files are NOT modified; scene composition happens in backend/openteleop/simulation/scene.py.
set -euo pipefail
MENAGERIE_COMMIT="526cc497b73413ecd990200b926be9357c6e6b26"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/robots/_vendor/mujoco_menagerie"
if [[ -f "$DEST/.commit" && "$(cat "$DEST/.commit")" == "$MENAGERIE_COMMIT" ]]; then
  echo "Menagerie assets already present at $MENAGERIE_COMMIT"; exit 0
fi
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
git -C "$TMP" init -q
git -C "$TMP" remote add origin https://github.com/google-deepmind/mujoco_menagerie.git
git -C "$TMP" config core.sparseCheckout true
printf 'robotstudio_so101/\nfranka_emika_panda/\n' > "$TMP/.git/info/sparse-checkout"
git -C "$TMP" fetch -q --depth 1 --filter=blob:none origin "$MENAGERIE_COMMIT"
git -C "$TMP" checkout -q FETCH_HEAD
rm -rf "$DEST"; mkdir -p "$DEST"
cp -R "$TMP/robotstudio_so101" "$TMP/franka_emika_panda" "$DEST/"
echo "$MENAGERIE_COMMIT" > "$DEST/.commit"
echo "Fetched Menagerie @ $MENAGERIE_COMMIT into $DEST"
