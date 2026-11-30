#!/usr/bin/env bash
# Install the simulation examples and, on request, the native Studio viewer.
set -eu
cd "$(dirname "$0")/.."
case ${1:-} in ''|--headless|--studio) ;; *) echo "Usage: $0 [--headless|--studio]" >&2; exit 2 ;; esac
if command -v uv >/dev/null; then
  uv venv --allow-existing --python 3.11 .venv
  uv pip install --python .venv/bin/python -r requirements-sim.txt
  if [[ ${1:-} == --studio ]]; then
    uv venv --allow-existing --python 3.12 .venv-studio
    uv pip install --python .venv-studio/bin/python mujoco-core==4.0.1 mujoco-studio==4.0.1
  fi
else
  "${PYTHON:-python3.11}" -m venv .venv
  .venv/bin/python -m pip install -r requirements-sim.txt
  if [[ ${1:-} == --studio ]]; then
    "${STUDIO_PYTHON:-python3.12}" -m venv .venv-studio
    .venv-studio/bin/python -m pip install mujoco-core==4.0.1 mujoco-studio==4.0.1
  fi
fi
