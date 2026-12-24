#!/usr/bin/env bash
# Audit of the rigid device yaw convention. No sensor driver.
set -eo pipefail
export Y="$(cd "$(dirname "$0")" && pwd)"
source "$HOME/wing_corridor_20261218/env.sh"
export PYTHONPATH="$Y/src:$PYTHONPATH" MUJOCO_GL=egl PYTHONUNBUFFERED=1
exec python "$Y/src/v5_device.py" "$@"
