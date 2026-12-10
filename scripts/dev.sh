#!/usr/bin/env bash
# Start backend (127.0.0.1:8000) and web dev server (127.0.0.1:5173). Ctrl-C stops both.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
trap 'kill 0' EXIT
(cd "$ROOT/backend" && exec .venv/bin/uvicorn openteleop.api.server:app --host 127.0.0.1 --port 8000) &
(cd "$ROOT/apps/web" && exec npx vite --host 127.0.0.1) &
wait
