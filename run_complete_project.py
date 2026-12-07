"""Reproduce every experiment and rebuild the complete mathematical website.

This is the instructor's single Python entry point for the entire submission.
Its subprocesses use this same interpreter and project-relative paths. A
failed simulation, validation, encoding step, or consistency check stops the
pipeline; a previously generated HTML page is never reported as fresh output.
"""

import argparse
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--no-video", action="store_true",
                       help="Recompute physics; reuse only matching recorded media.")
    group.add_argument("--render-only", action="store_true",
                       help="Rebuild media and the website from saved physics logs.")
    args = parser.parse_args()
    os.environ.setdefault("MPLBACKEND", "Agg")
    if not args.no_video and sys.platform.startswith("linux"):
        os.environ.setdefault("MUJOCO_GL", "egl")

    if args.render_only:
        commands = [["validate.py", "--with-results"], ["analyze.py"],
                    ["render.py"], ["run_three_positions.py", "--render-only"]]
    else:
        # The main comparison also produces the unobstructed basic control.
        # The three-position command includes all three 0.5 ms refinements.
        options = ["--no-video"] if args.no_video else []
        commands = [["run_all.py", *options], ["run_three_positions.py", *options]]
    commands += [["-m", "tools.build_presentation_figures"], ["-m", "tools.build_presentation_data"]]
    # Record provenance only after every requested renderer has succeeded.
    # Numerical-only mode must verify the existing pairing instead of making
    # a new pairing claim for videos that it did not render.
    commands.append(["verify_project.py", "--check-physics"] +
                    ([] if args.no_video else ["--record-media"]))
    commands += [["build_homepage.py"], ["verify_project.py", "--check-webpage"]]
    for index, command in enumerate(commands, start=1):
        print(f"[{index}/{len(commands)}] {' '.join(command)}", flush=True)
        subprocess.run([sys.executable, *command], cwd=ROOT, check=True)
    print("Complete project reproduced: physics, metrics, recorded media, and docs/index.html agree.", flush=True)
    print("Open docs/index.html with its assets folder, or publish the docs folder using GitHub Pages.")


if __name__ == "__main__":
    main()
