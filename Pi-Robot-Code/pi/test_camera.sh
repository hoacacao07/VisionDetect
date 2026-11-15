#!/usr/bin/env bash
# Local project helper. Camera/runtime sources and setup references: docs/CODE_SOURCES.md.
# Camera and browser only: no model loading and no motor output.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ ! -x .venv/bin/python ]]; then
  echo "Run bash pi/setup.sh --camera-only first." >&2
  exit 1
fi
exec .venv/bin/python tools/test_camera.py --config config/cameras/pi-cv.json "$@"
