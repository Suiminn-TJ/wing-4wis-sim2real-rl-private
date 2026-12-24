#!/usr/bin/env bash
# Run only the independent yaw experiments with the previously installed simulator.
set -eo pipefail
export LAB="$(cd "$(dirname "$0")" && pwd)"
export Y="$(dirname "$LAB")"
source "${WING_CORRIDOR:-$HOME/wing_corridor_20261218}/env.sh"
export PYTHONPATH="$LAB:$Y/src:$PYTHONPATH" MUJOCO_GL=egl PYTHONUNBUFFERED=1
export MPLCONFIGDIR="${TMPDIR:-/tmp}/wing_v5_mpl_$(id -u)"
cmd="$1"; shift
case "$cmd" in
  lag|pilot|audit|study|compare|one|view|check|desk|supplement) exec python "$LAB/$cmd.py" "$@" ;;
  test) exec python -m unittest discover -s "$LAB" -p 'test_*.py' "$@" ;;
  *) echo 'bash yaw_lab/run.sh {audit|study|compare|one|view|check|desk|supplement|test|pilot}'; exit 2 ;;
esac
