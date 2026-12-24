#!/usr/bin/env bash
# Supplemental interruption probes only. No modification to the sealed protocol.
set -eo pipefail
export Y="$(cd "$(dirname "$0")" && pwd)"
source "$HOME/wing_corridor_20261218/env.sh"
export PYTHONPATH="$Y/src:$PYTHONPATH" MUJOCO_GL=egl
exec python "$Y/src/v5_faults.py" "$@"
