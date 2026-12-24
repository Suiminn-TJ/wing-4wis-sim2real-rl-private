#!/usr/bin/env bash
set -eo pipefail
export W="$(cd "$(dirname "$0")" && pwd)"
export Y="$(dirname "$W")"
source "$HOME/wing_corridor_20261218/env.sh"
export PYTHONPATH="$W:$Y/yaw_lab:$Y/src:$PYTHONPATH" MUJOCO_GL=egl PYTHONUNBUFFERED=1
export MPLCONFIGDIR="/tmp/wing_v5_mpl_$(id -u)"
cmd="$1"; shift
case "$cmd" in
 pilot|study_wall|audit_wall|review|one_wall|desk_wall|movie_wall|geometry_test|profile_wall|ranging_test|calibration_test|replay_wall|robustness) exec python "$W/$cmd.py" "$@" ;;
 test) exec python -m unittest discover -s "$W" -p 'test_*.py' "$@" ;;
 *) echo "bash wall_lab/run.sh {pilot|study_wall|audit_wall|review|one_wall|desk_wall|movie_wall|test}"; exit 2 ;;
esac
