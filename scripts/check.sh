#!/usr/bin/env bash
# Everything CI should run.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT/backend"
.venv/bin/ruff check openteleop tests
.venv/bin/ruff format --check openteleop tests
.venv/bin/mypy openteleop
.venv/bin/python -m pytest -q
cd "$ROOT/apps/web"
npx tsc -b
npm run lint
npx vitest run
npm run build -- --logLevel warn
