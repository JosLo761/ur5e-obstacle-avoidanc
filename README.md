# UR5e Trajectory Tracking and Whole-Arm Obstacle Avoidance

**Modern Robotics Final Project**

Josue Luna Olague · Instructor Jesseop Kim

A clear end-effector reference can still lead to an arm collision. This project compares
resolved-rate flange tracking with and without a projected link-clearance correction in
a torque-driven UR5e simulation. In the main obstacle trial, the basic controller
contacts the sphere. Under the same conditions, the designed controller records zero
contacts, maintains 6.313 mm of minimum clearance, and limits peak flange error to
0.321 mm.

| Goal | Start here |
| --- | --- |
| Review the project without installing software | [Project homepage](https://joslo761.github.io/ur5e-obstacle-avoidanc/) · [Results and videos](https://joslo761.github.io/ur5e-obstacle-avoidanc/#evidence) |
| Reproduce the main experiment | [Clean installation on Ubuntu or WSL2](#install-on-a-clean-computer) · [Run commands](#run-the-experiments) |
| Follow the equations into the implementation | [Commented code walkthrough](guides/CODE_WALKTHROUGH.md) · [Source map](#how-the-code-and-evidence-are-organized) |

The public homepage contains the equations, diagrams, plots, and videos. To open it
offline, keep `docs/index.html` and `docs/assets/` together.

## Install on a clean computer

Use **Ubuntu 24.04 with Python 3.12**, either directly installed or under WSL2.
On Windows, open administrator PowerShell and install the Ubuntu distribution:

```powershell
wsl --install -d Ubuntu-24.04
wsl -l -v
```

Restart if requested, open Ubuntu, and set up the Linux user account. Confirm the
distribution is running as WSL version 2. Run the rest of the commands in **Ubuntu**.

```bash
sudo apt update
sudo apt install -y git python3 python3-venv python3-pip libgl1 libegl1 libglfw3 ffmpeg fonts-dejavu-core
git clone https://github.com/JosLo761/ur5e-obstacle-avoidanc.git
cd ur5e-obstacle-avoidanc
bash setup.sh
bash run_demo.sh --no-video
```

If you received the complete ZIP, extract it and enter the folder containing this README
instead of cloning. Under WSL2, prefer a folder under the Linux home directory. The
setup creates a local `.venv/` and installs the pinned packages from
[`requirements-lock.txt`](requirements-lock.txt). Direct dependencies are MuJoCo 3.3.7,
NumPy 2.3.5, Matplotlib 3.10.8, and Pillow 13.0.0. Installation needs internet access.
The model and meshes are bundled. The launcher uses the local environment automatically.

The [guides](guides/) explain the controller and the verification procedure.
The [website sources](website/) hold the editable webpage, and [tools](tools/)
holds supplementary figure and data preparation scripts. The generated site
and its media remain in [docs](docs/).

## Run the experiments

| Command | What it reproduces |
| --- | --- |
| `bash run_demo.sh --no-video` | Model checks, close-passage basic and avoidance trials, free-space tracking control, and numerical plots |
| `bash run_demo.sh` | The same primary experiment, plus its side-by-side MP4 |
| `bash run_demo.sh --three-positions --no-video` | Three paired placement trials, 0.5 ms physics-step refinement, figures, and CSV summaries |
| `bash run_demo.sh --three-positions` | The same three-placement study with comparison videos |
| `bash run_demo.sh --complete` | All experiments, evidence, website, and consistency checks |

The numerical commands produce tracking plots, clearance plots, and logs without an
OpenGL context. The complete run regenerates the corresponding files under `results/`
and `docs/`. Back up custom runs before reusing the same output directories.

Linux video rendering uses headless EGL by default. If context creation fails, try
installing `libosmesa6` and running `MUJOCO_GL=osmesa bash run_demo.sh --complete`.
On a working Ubuntu desktop or WSLg session, `MUJOCO_GL=glfw` is another option.
A live viewer is available through `.venv/bin/python simulate.py --mode avoidance --viewer`.
See [reproducibility notes](guides/REPRODUCIBILITY.md) for the recorded test environment.

## How the code and evidence are organized

| Responsibility | Location | Data flow |
| --- | --- | --- |
| Robot kinematics | [`kinematics.py`](kinematics.py) | Joint configuration → DH transforms, flange position, geometric point Jacobians |
| Geometry and gravity | [`geometry.py`](geometry.py) | Robot pose and obstacle → capsule gaps and gradients. Body COM information → holding torque |
| Controller | [`controllers.py`](controllers.py) | Time → Cartesian reference. Reference and measured state → joint-rate command and bounded motor torque |
| Plant and scenarios | [`simulate.py`](simulate.py), [`build_model.py`](build_model.py), [`scenario.json`](scenario.json), [`scenarios/`](scenarios/) | Scenario and control mode → simulated state, feedback commands, and contact logs |
| Verification | [`validate.py`](validate.py), [`verify_project.py`](verify_project.py) | Engine comparisons, finite differences, simulation checks, and consistency across logs and website |
| Evidence generation | [`render.py`](render.py), [`analyze.py`](analyze.py), [`analyze_three_positions.py`](analyze_three_positions.py) | Saved logs → plots, replay video, and CSV summaries |
| Static website | [`homepage_template.html`](website/homepage_template.html), [`build_homepage.py`](build_homepage.py), [`docs/`](docs/) | Pre-rendered equations, graphics, metrics, and video → deployable site |

The flange origin in frame 6 tracks **position**. Orientation remains free. The
implemented inverse is NumPy's SVD-based Moore–Penrose pseudoinverse with a relative
cutoff of `1e-10`. The projected avoidance term preserves the instantaneous requested
position velocity to numerical precision in the reported trials. A damped inverse
would generally leak a component into the task. The homepage and
[walkthrough](guides/CODE_WALKTHROUGH.md) explain the distinction, the effect of speed scaling,
and why configuration-level collision avoidance is a separate empirical question.

## Expected outputs and interpretation

| Output | Contents |
| --- | --- |
| [`results/comparison_metrics.json`](results/comparison_metrics.json) and [`results/baseline_free_metrics.json`](results/baseline_free_metrics.json) | Close-passage pair and free-space control metrics |
| `results/{baseline,avoidance,baseline_free}.npz` | 2 ms arrays of time, joints, desired and actual positions, commands, measured gaps, and sampled contacts |
| [`results/three_positions/summary.json`](results/three_positions/summary.json) | Paired outcomes at three sphere centers and 0.5 ms refinement results |
| [`results/presentation/`](results/presentation/) | Vector figures, extracted event times, and recorded geometry for the webpage |
| [`results/validation_report.json`](results/validation_report.json) and [`results/project_consistency.json`](results/project_consistency.json) | Numerical model checks and evidence verification |
| [`docs/index.html`](docs/index.html) | Complete static paper and recorded-state viewer |

In the main free-space run the basic controller peaks at **0.089 mm**. With the sphere
in the workspace, its peak reaches **100.679 mm** and the engine records contact. With
the same obstacle, the proposed controller peaks at **0.321 mm**, maintains **6.313 mm**
of minimum clearance, and records zero obstacle contacts. In the three additional
paired tests the baseline contacts the sphere in every case. Each designed run
maintains positive clearance and a peak error below 0.3 mm. Contact counts are samples
with engine contact, and can represent a single sustained obstruction.

These results support local avoidance for the tested geometry and timed reference.
The sphere centers were selected for evaluation. Performance on hardware, arbitrary
object shapes, moving obstacles, and full-pose tasks was outside the evaluated scope.

The [archived supporting material](archive/supporting-material.zip) contains the
incremental derivation scripts, the exploratory easy-obstacle run, and earlier
publishing notes. The archive preserves their original paths.

## Rebuild the site from saved evidence

```bash
python3 build_homepage.py
.venv/bin/python verify_project.py --check-webpage
```

This rebuild uses the prepared figures and events in `results/presentation/`. After
changing the simulation recordings, use `bash run_demo.sh --complete` so the videos and
published measurements come from the same states. An optional
`bash run_demo.sh --complete --no-video` reuses prepared media only when the recording
fingerprint still matches. See [GitHub Pages deployment](guides/GITHUB_PUBLISHING.md).

The source UR5e model and meshes are from
[Google DeepMind MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/universal_robots_ur5e).
The original [license](models/ur5e/LICENSE) and [model notes](models/ur5e/README.md) are included.
[`build_model.py`](build_model.py) documents the nominal geometric adjustments, capsule
collision model, and explicit torque actuators.
