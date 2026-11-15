#!/usr/bin/env bash
# Physical Pi entry point. Starts robot logic/data APIs, never the website.
# Default: motor-disabled dry run. --drive still requires measured readiness.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ ! -x .venv/bin/python ]]; then
  echo "Run bash pi/setup.sh first."
  exit 1
fi
exec .venv/bin/python delivery_robot.py "$@"
