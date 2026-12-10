#!/usr/bin/env bash
# One-time setup: robot assets, Python venv (3.11–3.13; MuJoCo has no 3.14+/3.15 wheels yet), web deps.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

PY="${PYTHON:-}"
if [[ -z "$PY" ]]; then
  for c in python3.13 python3.12 python3.11 /opt/homebrew/opt/python@3.12/bin/python3.12; do
    if command -v "$c" >/dev/null 2>&1; then PY="$c"; break; fi
  done
fi
[[ -n "$PY" ]] || { echo "Need Python 3.11-3.13 (e.g. brew install python@3.12) or set PYTHON=..."; exit 1; }
command -v node >/dev/null || { echo "Need Node.js >= 20 (e.g. brew install node@22)"; exit 1; }

./scripts/fetch_assets.sh
"$PY" -m venv backend/.venv
backend/.venv/bin/pip install -q --upgrade pip
backend/.venv/bin/pip install -q -e "backend[dev]"
(cd apps/web && npm ci)
echo "Setup complete. Run ./scripts/dev.sh"
