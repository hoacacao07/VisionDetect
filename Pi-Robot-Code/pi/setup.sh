#!/usr/bin/env bash
# Local project helper. Camera/runtime sources and setup references: docs/CODE_SOURCES.md.
# Run on Raspberry Pi OS, not Windows. Install into a local environment;
# system camera bindings remain managed by apt, as recommended by Picamera2.
set -euo pipefail
cd "$(dirname "$0")/.."
camera_only=false
system_packages=true
for option in "$@"; do
  case "$option" in
    --camera-only) camera_only=true ;;
    --no-system-packages) system_packages=false ;;
    *) echo "Unknown option: $option" >&2; exit 2 ;;
  esac
done
if [[ "$(uname -s)" != Linux || "$(uname -m)" != aarch64 ]]; then
  echo "This setup requires 64-bit Raspberry Pi OS (aarch64)." >&2
  exit 1
fi
if [[ -d .venv && ! -x .venv/bin/python ]]; then
  echo "This .venv is not a Linux environment. Use the clean Pi transfer ZIP." >&2
  exit 1
fi
if [[ "$system_packages" == true ]]; then
  sudo apt update
  sudo apt install -y python3-venv python3-pip python3-picamera2 python3-opencv python3-numpy rpicam-apps libgl1
else
  # On an existing desktop image these bindings may already be installed.
  # This explicit mode changes only the project environment, not system apt.
  python3 -c 'import picamera2, numpy' || {
    echo "System Picamera2/NumPy are missing; an administrator must install the camera packages." >&2
    exit 1
  }
fi
python3 -m venv --system-site-packages .venv
if [[ "$camera_only" == false ]]; then
  .venv/bin/python -m pip install --upgrade pip
  # Picamera2's system binary extensions must keep their system NumPy ABI.
  # Constrain NumPy during pip resolution instead of silently replacing it.
  constraint_file=$(mktemp)
  trap 'rm -f "$constraint_file"' EXIT
  python3 -c 'import numpy; print("numpy==" + numpy.__version__)' > "$constraint_file"
  # Recent ARM server wheels from the default index can pull NVIDIA CUDA
  # packages, which a Pi cannot use. Select and retain CPU wheels explicitly.
  .venv/bin/python -m pip install -c "$constraint_file" torch torchvision --index-url https://download.pytorch.org/whl/cpu
  .venv/bin/python -c 'import torch, torchvision; print("torch==" + torch.__version__); print("torchvision==" + torchvision.__version__)' >> "$constraint_file"
  .venv/bin/python -m pip install -c "$constraint_file" -r pi/requirements.txt
  # Check only our dependency graph: inherited Debian editor stubs/helpers can
  # lack pip metadata without being needed by this CV application.
  .venv/bin/python tools/check_cv_dependencies.py
fi
.venv/bin/python -c 'from picamera2 import Picamera2; import cv2, numpy; print("Camera imports OK; no camera opened.")'
echo "Setup complete. Next: bash pi/test_camera.sh"
