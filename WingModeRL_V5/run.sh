#!/usr/bin/env bash
# WingModeRL V5 / WSL, local simulation only. Source V4's frozen environment without changing its files.
set -eo pipefail
export Y="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${WING_CORRIDOR:-$HOME/wing_corridor_20261218}/env.sh"
export PYTHONPATH="$Y/src:$PYTHONPATH" MUJOCO_GL="${MUJOCO_GL:-egl}"
export MPLCONFIGDIR="${TMPDIR:-/tmp}/wing_v5_mpl_$(id -u)"
export PYTHONUNBUFFERED=1
case "$1" in
  test) shift; exec python -m unittest discover -s "$Y/tests" "$@" ;;
  batch|report|video|server|verify|prepare|one|inspect_run|reference|recovery)
    module=$1; shift; exec python "$Y/src/v5_$module.py" "$@" ;;
  *) echo "bash run.sh {one|prepare|batch|server|test|inspect_run|video|report|verify|reference|recovery} [options]";exit 2;;
esac
