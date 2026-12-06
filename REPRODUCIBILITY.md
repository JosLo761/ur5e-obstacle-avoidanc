# Reproducibility and Instructor Verification

## Intended end-user environment

Ubuntu 24.04, installed directly or under WSL2. Its Python 3.12 family matches the tested interpreter family. Ubuntu system package prerequisites are listed in the README. Numerical simulation is headless; video rendering uses EGL or the documented OSMesa fallback. A live viewer additionally needs WSLg or a working Linux graphical desktop.

## Clean verification performed

The project was copied into a new directory whose name contains spaces. Its main `results/` directory was removed before execution. A fresh `.venv` was created **without system site packages**. Commands were launched from another working directory (`/tmp`) using the absolute path to the shell launcher.

Actual execution host: Debian GNU/Linux 13, x86-64, Python 3.12.16. The dependencies and graphics stack used here are compatible with the documented Ubuntu workflow. The Ubuntu `apt` installation and Windows/WSLg hardware path were not directly exercised on this host. This report does not claim that every PC/GPU combination was tested.

| Check | Outcome |
| --- | --- |
| Fresh `bash setup.sh` | Installed the project environment; dependency check and model compilation passed. |
| Second empty environment using the complete dependency lock | Installation, `pip check`, and model compilation passed again. |
| `bash run_demo.sh --no-video` | Main baseline, avoidance, and unobstructed baseline completed; mathematical and physical regression checks passed. |
| Compare new main logs against delivered logs | Every recorded array reproduced exactly for all three runs. |
| `bash run_demo.sh --render-only` | Graphics preflight and complete H.264 video generation passed (1600 x 1120, 243 frames). |
| `bash run_demo.sh --three-positions --no-video` | All three baseline/avoidance comparisons and all three physics-step refinements passed. |
| Compare new suite logs against delivered logs | Every recorded array reproduced exactly for all six nominal physical runs. |
| Missing local environment | Launcher stops with an actionable `bash setup.sh` message. |
| Invalid launcher argument | Launcher rejects it with a usage hint and a nonzero exit status. |
| Paths and assets | Script-relative paths work from another directory and a project folder containing spaces; 20 bundled meshes compile. |
| Core computation after comments/formatting | Executable abstract syntax matches the previous verified implementation after excluding docstrings. |

`results/reproducibility_checks.json` retains the numerical comparison and video metadata. The full dependency resolution from the clean environment is pinned in `requirements-lock.txt`; `requirements.txt` lists direct dependencies. The installer uses the full lock and runs `pip check`.

## Meaning of a successful physical check

The main selected scenario must show real obstacle contact for the basic controller, good unobstructed basic tracking, and contact-free designed tracking with positive clearance above the scenario threshold. The three-position suite checks actual baseline contacts, zero designed obstacle contacts, positive clearance, submillimeter maximum tracking error, no self/floor contact, and joint-limit margins. A refined 0.5 ms physics step retains the 2 ms outer-control interval.

The tests are scenario-specific. They establish reproducibility of the included demonstrations, not a global collision-avoidance guarantee or physical UR5e hardware performance. Torque limiting remains active and is reported transparently, including position 3's one nominal saturated step.

## What remains for the instructor's computer

1. Install the documented Ubuntu system packages with administrator access.
2. Allow public Python package downloads during setup.
3. Run `bash setup.sh` and `bash run_demo.sh --no-video` first.
4. Run video mode if the local EGL/OSMesa stack is available.
5. If graphics fails, inspect the numerical outputs and included videos while addressing the graphics setup separately.

The controllers, geometry, reference trajectories, and physical contact checks do not require a GitHub login, ChatGPT connection, API key, external robot downloader, ROS installation, or changes to personal filesystem paths.

## Homepage verification

The GitHub Pages source is buildless HTML/JavaScript with locally bundled media. Relative asset references and generated metric values were checked against the saved result files. The page was not browser-rendered in this verification environment; interactive visual QA and public access should be confirmed after the GitHub Pages deployment. `build_homepage.py` regenerates the metrics and media from saved results.
