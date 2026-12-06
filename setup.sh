#!/usr/bin/env bash
# Install project-local Python dependencies. Run explicitly with `bash setup.sh`
# so execution does not depend on archive/file permission preservation.
set -euo pipefail
# Resolve the script's directory, not the caller's current working directory.
# Double quotes preserve paths containing spaces (e.g., a downloaded folder).
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd -- "$PROJECT_DIR"

if [[ "$(uname -s)" != "Linux" ]]; then
    echo 'Use Ubuntu 24.04, or open Ubuntu under WSL2. This script is not for PowerShell.' >&2
    exit 1
fi
command -v python3 >/dev/null || {
    echo 'Python 3 is missing. On Ubuntu run: sudo apt install python3 python3-venv' >&2
    exit 1
}
# The locked dependency set (including ContourPy) requires Python >=3.12.
# Ubuntu 24.04 supplies the tested Python 3.12 family.
python3 - <<'PY'
import sys
if sys.version_info < (3, 12):
    raise SystemExit('Python >=3.12 is required; use the documented Ubuntu 24.04 setup.')
PY

# A separate virtual environment avoids altering the professor's global Python
# packages and Ubuntu's externally-managed system Python installation.
if [[ ! -x .venv/bin/python ]]; then
    if ! python3 -m venv .venv; then
        echo 'Could not create .venv. On Ubuntu run: sudo apt install python3-venv' >&2
        exit 1
    fi
fi
# Invoke the environment's interpreter directly; no manual `source` is needed.
.venv/bin/python -m pip install --upgrade pip
# The lock includes transitive packages from the verified clean installation.
.venv/bin/python -m pip install -r requirements-lock.txt
# Catch incompatible or missing transitive dependencies before a long run.
.venv/bin/python -m pip check
.venv/bin/python doctor.py
printf '\nSetup completed. Run: bash run_demo.sh --no-video\n'
printf 'For the complete video: bash run_demo.sh\n'
