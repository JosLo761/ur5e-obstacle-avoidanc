#!/usr/bin/env bash
# Single entry point for an instructor. Commands use the same project-local
# interpreter regardless of which directory launched this script.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd -- "$PROJECT_DIR"
if [[ ! -x .venv/bin/python ]]; then
    echo 'The project environment is missing. Run first: bash setup.sh' >&2
    exit 1
fi
PROJECT_PYTHON="$PROJECT_DIR/.venv/bin/python"
export PYTHONUNBUFFERED=1
SUITE='single'
NO_VIDEO=0
RENDER_ONLY=0
CHECK_ONLY=0
for argument in "$@"; do
    case "$argument" in
        --three-positions) SUITE='three' ;;
        --complete) SUITE='complete' ;;
        --no-video) NO_VIDEO=1 ;;
        --render-only) RENDER_ONLY=1 ;;
        --check) CHECK_ONLY=1 ;;
        --help|-h)
            echo 'Usage: bash run_demo.sh [--complete | --three-positions] [--no-video] [--render-only] [--check]'
            echo 'Default: validate, simulate, plot, and render the main comparison.'
            echo '--complete: reproduce the main experiment, all three positions, and the entire webpage.'
            echo '--complete --no-video: reuse videos only if they match the regenerated physical logs.'
            echo '--check: check dependencies and model files without changing simulation results.'
            exit 0 ;;
        *) echo "Unknown option: $argument. Use --help." >&2; exit 2 ;;
    esac
done
if (( NO_VIDEO && RENDER_ONLY )); then
    echo '--no-video and --render-only cannot be combined.' >&2
    exit 2
fi
# Agg plots do not need a display. EGL renders videos without a live window.
# Respect an explicitly selected backend (e.g., MUJOCO_GL=osmesa or glfw).
export MPLBACKEND=Agg
if (( CHECK_ONLY || NO_VIDEO )); then
    "$PROJECT_PYTHON" doctor.py
else
    export MUJOCO_GL="${MUJOCO_GL:-egl}"
    "$PROJECT_PYTHON" doctor.py --graphics
fi
if (( CHECK_ONLY )); then exit 0; fi

# Use arrays for optional arguments so spaces and empty lists are handled safely.
OPTIONS=()
if (( NO_VIDEO )); then OPTIONS+=(--no-video); fi
if (( RENDER_ONLY )); then OPTIONS+=(--render-only); fi
if [[ "$SUITE" == 'complete' ]]; then
    "$PROJECT_PYTHON" run_complete_project.py "${OPTIONS[@]}"
elif [[ "$SUITE" == 'three' ]]; then
    "$PROJECT_PYTHON" run_three_positions.py "${OPTIONS[@]}"
elif (( RENDER_ONLY )); then
    "$PROJECT_PYTHON" render.py
else
    "$PROJECT_PYTHON" run_all.py "${OPTIONS[@]}"
fi
