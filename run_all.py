"""Rebuild, validate, simulate, analyze, and render the complete experiment."""

import argparse, os, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--no-video",
        action="store_true",
        help="Skip graphical rendering and video encoding.",
    )
    args = parser.parse_args()
    commands = [
        ["build_model.py"],
        ["validate.py"],
        ["simulate.py", "--mode", "both"],
        ["validate.py", "--with-results"],
        ["analyze.py"],
    ]
    if not args.no_video:
        commands.append(["render.py"])
        # WSLg supplies DISPLAY; a headless Linux session normally needs EGL.
        if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
            os.environ.setdefault("MUJOCO_GL", "egl")
    for command in commands:
        print("Running:", " ".join(command), flush=True)
        subprocess.run([sys.executable, *command], cwd=ROOT, check=True)


if __name__ == "__main__":
    main()
