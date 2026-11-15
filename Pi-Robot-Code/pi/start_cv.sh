#!/usr/bin/env bash
# Local project helper. Camera/runtime sources and setup references: docs/CODE_SOURCES.md.
# Headless CV: the Pi sends JSON/JPEG data; the separate laptop website displays it.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ ! -x .venv/bin/python ]]; then
  echo "Run bash pi/setup.sh first." >&2
  exit 1
fi
exec .venv/bin/python app.py --config config/cameras/pi-cv.json --no-window "$@"
