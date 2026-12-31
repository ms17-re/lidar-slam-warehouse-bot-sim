#!/usr/bin/env bash
# CPU training lives in an isolated venv; ROS inference uses exported NumPy weights.
set -euo pipefail
. /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 24.04 ]] || { echo 'Ubuntu 24.04 required'; exit 1; }
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ "${1:-learning}" == system ]]; then
  [[ "$EUID" == 0 ]] || { echo 'System dependencies require root'; exit 1; }
  apt-get update
  apt-get install -y python3-venv ffmpeg
else
  [[ "$EUID" != 0 ]] || { echo 'Create the training environment as your normal user'; exit 1; }
  python3 -m venv --system-site-packages artifacts/exploration_learning_venv
  artifacts/exploration_learning_venv/bin/python -m pip install --no-compile --index-url https://download.pytorch.org/whl/cpu torch==2.16.0+cpu
  artifacts/exploration_learning_venv/bin/python -m pip freeze > artifacts/exploration_learning_venv/packages.lock.txt
fi
