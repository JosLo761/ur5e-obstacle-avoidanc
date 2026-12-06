# UR5e Trajectory Tracking and Obstacle Avoidance in MuJoCo

## Instructor quick start

**Supported course setup: Ubuntu 24.04, directly installed or running under WSL2.** All commands below go in the Ubuntu terminal. Windows PowerShell is used only for the initial WSL installation described later. No ROS/ROS2 or external robotics controller library is required. The robot meshes, model license, selected scenarios, and recorded videos are included.

1. Extract the complete project ZIP, or download **Code > Download ZIP** from the published repository. Keep `models/`, `results/`, and the Python files together. Open Ubuntu in the extracted folder containing this README.
2. Install Ubuntu system prerequisites once:

```bash
sudo apt update
sudo apt install -y python3 python3-venv python3-pip libgl1 libegl1 libglfw3 ffmpeg fonts-dejavu-core
```

3. Install the isolated Python environment and check the model:

```bash
bash setup.sh
```

4. Run the numerical comparison first (no GPU, window, or video encoding required):

```bash
bash run_demo.sh --no-video
```

5. Reproduce the complete submission and mathematical website, including all comparison videos:

```bash
bash run_demo.sh --complete
```

The installer uses `requirements-lock.txt`, including pinned transitive dependencies from the clean verification run. `requirements.txt` lists the four direct dependencies for inspection. The launcher automatically uses `.venv/bin/python`; manual environment activation is unnecessary. Internet access is needed during package installation, but simulation uses the bundled robot assets. Do not run the project with `sudo`, and do not use `sudo pip`.

| Command | Result |
| --- | --- |
| `bash run_demo.sh --complete` | Reproduce all nine nominal physical runs, three refinements, videos, figures, and the full mathematical webpage; verify agreement. |
| `bash run_demo.sh --complete --no-video` | Recompute all physics and the webpage while reusing videos only when their recording fingerprint still matches. |
| `bash run_demo.sh --check` | Check Python versions, dependencies, and model assets without running motion. |
| `bash run_demo.sh --no-video` | Run the main physical experiment, free-space baseline, numerical checks, and PNG/PDF plots. |
| `bash run_demo.sh` | Also render the main comparison MP4. |
| `bash run_demo.sh --three-positions --no-video` | Run all three additional positions and physics-step refinement; generate report, CSV, PNG/PDF. |
| `bash run_demo.sh --three-positions` | Also render individual videos and the combined three-position video. |
| `bash run_demo.sh --render-only` | Regenerate the main video from existing physical logs. |
| `bash run_demo.sh --three-positions --render-only` | Regenerate suite videos from existing physical logs. |

For the complete submission, use **`bash run_demo.sh --complete`**. It runs the original main baseline/avoidance pair and unobstructed basic control, then the three additional baseline/avoidance pairs and all three physics-step refinements. It regenerates media, computes the presentation figures and recorded-state inspector, and builds `docs/index.html`. `verify_project.py` independently recomputes numeric metrics from raw arrays, checks the visible table and 726 embedded viewer samples, and confirms that the website media matches its physical recordings. The final record is `results/project_consistency.json`, also copied into `docs/assets/`.

The numerical-only complete option reuses existing videos only when a semantic hash of raw arrays, physical source/model inputs, and media matches. If a platform produces different floating-point samples or the physical inputs change, the check asks you to rerender without `--no-video`. You can always run the main numerical-only command from step 4 to inspect physics without a graphics stack, and inspect the bundled presentation separately.

The six-second simulation is not paced by wall-clock time. Rendering can take several minutes, and the three-position suite is longer. Progress is printed. Numerical assertions stop the run if the included main scenario does not show baseline collision and successful avoidance. Existing generated results are overwritten when their corresponding experiment is rerun.

Main outputs are `results/UR5e_MuJoCo_Comparison.mp4`, `results/UR5e_MuJoCo_Results.png`, and `results/validation_report.json`. Suite outputs are under `results/three_positions/`. To inspect the included results without installing Python, open the supplied MP4/PNG files or the homepage.

The clean-run checks and their exact scope are recorded in [REPRODUCIBILITY.md](REPRODUCIBILITY.md).

**To understand the implementation:** read [CODE_WALKTHROUGH.md](CODE_WALKTHROUGH.md), then follow its module order. Source comments explain frames, units, matrix shapes, equations, limiting, physical integration, and verification.

### If execution fails

| Symptom | Action |
| --- | --- |
| `python3` / `venv` missing | Install the prerequisite Ubuntu packages above. Use Ubuntu 24.04 with Python 3.12. |
| `ModuleNotFoundError` or incompatible version | Run `bash setup.sh`, then use `bash run_demo.sh` rather than a global Python interpreter. |
| `Permission denied` on a script | Invoke it explicitly with `bash setup.sh` or `bash run_demo.sh`; execute permission is not required. |
| Missing XML or OBJ asset | Extract/upload the full project, including all of `models/`; `--check` reports expected files. |
| EGL/OpenGL cannot initialize | First use `bash run_demo.sh --no-video`. For software rendering: `sudo apt install libosmesa6`, then `MUJOCO_GL=osmesa bash run_demo.sh`. |
| No live window in WSL | Use offscreen video first. A live viewer additionally needs working WSLg and a Windows GPU driver. |
| Installation download fails | Package installation requires internet. Keep the complete pip error; rerun setup after connectivity is restored. |
| Other failure | Retain the terminal output plus `bash run_demo.sh --check` output when reporting it. No account password is needed to diagnose simulation. |

All paths are resolved relative to project files. The launcher supports spaces in the extracted directory name and may be invoked from another working directory. The third-party model/license is included; no model downloader or manual path editing is needed.


A six-joint UR5e tracks the same straight Cartesian trajectory with two controllers. The basic controller follows the trajectory in free space but collides with a fixed sphere when it is introduced. The designed controller adds a projected link-clearance gradient, changes the arm posture, and maintains endpoint tracking without touching the sphere in the included experiment.

The default is now a **close-passage test near the wrist/flange**, not the original placement near the upper arm. Only the sphere center changed: the path, radius, initial angles, gains, activation distance, speed limits, and actuation are unchanged. The minimum designed-controller clearance drops from 50.37 mm to 6.31 mm during motion. The original experiment remains under `reference_easy/`.

The implementation uses **Ubuntu-compatible Python, MuJoCo, and basic NumPy linear algebra**. It uses **no ROS/ROS2, MoveIt, Robotics Toolbox, or robotics-library IK/controller functions**. All source files explain their calculations in English. The `lessons/` directory preserves the six incremental derivation scripts developed before this integrated simulation.

## Homepage and GitHub publication

The prepared homepage is [docs/index.html](docs/index.html). It is a complete English presentation with self-contained STIX vector equations and accessible MathML, a baseline error-dynamics derivation, capsule-clearance gradients, a null-space proof, torque actuation, free-space control evidence, three-position results, an inspector of recorded collision geometry, numerical validation, limitations, presentation navigation, and a print layout. Viewing it requires no Python installation. Videos use the bundled `docs/assets/` paths.

For a validated rebuild after updating physical logs, use `bash run_demo.sh --complete`. When changing presentation text only, keep the existing matched recordings, run `python build_homepage.py`, then `python verify_project.py --check-webpage`. The lower-level figure/data preparation scripts are `build_presentation_figures.py` and `build_presentation_data.py`. The final builder uses only the standard library; the preparation scripts use the existing NumPy/Matplotlib/MuJoCo installation. Neither preparation step reruns a simulation. Math is pre-rendered as SVG glyph paths inside `homepage_template.html`, with accessible MathML and each original TeX equation retained alongside. Normal simulation and website reconstruction do not need a math-rendering dependency. The optional `typeset_website_math.py` tool and `requirements-website-math.txt` are only for editing and re-typesetting equations; see its module comments. The public page adapts its source-code links to the actual project name in its GitHub Pages URL. [GITHUB_PUBLISHING.md](GITHUB_PUBLISHING.md) gives the upload and Pages steps for account **JosLo761**. The target repository is **ur5e-obstacle-avoidance**; this package does not itself publish or authenticate to GitHub.

## Watch and inspect the included results

- [Synchronized comparison video](results/UR5e_MuJoCo_Comparison.mp4)
- [Half-speed comparison video](results/UR5e_MuJoCo_Comparison_Slow.mp4)
- [Comparison snapshot](results/UR5e_MuJoCo_Comparison.png)
- [Formal results figure](results/UR5e_MuJoCo_Results.png)
- [Vector results figure](results/UR5e_MuJoCo_Results.pdf)
- [Numerical verification report](results/validation_report.json)
- [Fixed experimental configuration](scenario.json)

Videos replay states recorded from **actual MuJoCo contact dynamics**, not an imposed kinematic animation. Each view displays the robot, obstacle, desired path, actual endpoint trail, current target, tracking error, and modeled-link clearance. Green and purple markers indicate A and B; yellow is the current target. The basic and designed cases use the same camera and time samples.

The lower row magnifies the **actual collision capsules**, rather than decorative robot meshes. In the basic case, a contacting link turns red and a yellow ring marks the projected engine contact position. The ring stays visible even when a contact point is slightly inside the compliant surfaces. The designed case highlights its closest capsule in green and displays the positive surface separation. The contact count is recomputed from MuJoCo at each recorded state; color alone does not define a collision.

The replay pauses for one second at the first basic-controller contact (approximately 1.522 s) and at the designed controller's minimum separation (2.734 s). Both panels pause together and the displayed simulation clock stays fixed. The normal video therefore lasts about eight seconds for six seconds of simulated motion; the half-speed copy lasts about sixteen seconds. These annotations and pauses change only presentation, not controllers, geometry, or physical trajectories.

## Three additional challenging positions

The package also includes three **separate single-obstacle experiments** with identical initial joints, path, timing, sphere radius, gains, and actuation. Only the obstacle center changes. These are fixed positions selected from geometric screening and then verified in contact dynamics.

| Position | Sphere center x, y, z [m] | Basic max error [mm] | Designed min clearance [mm] | Designed max error [mm] |
| --- | --- | ---: | ---: | ---: |
| 1: elevated final approach | [-0.307678, 0.087156, 0.354094] | 75.474 | 5.101 | 0.193 |
| 2: lower final approach | [-0.306775, 0.117955, 0.299927] | 34.178 | 5.909 | 0.139 |
| 3: moving wrist passage | [-0.370247, 0.030830, 0.260076] | 61.357 | 8.102 | 0.288 |

**The basic controller contacts the obstacle in all three cases; the designed controller has zero obstacle contacts in all three.** The designed runs have no self/floor contact and remain within joint limits. Position 3 has one torque-saturated physics step, which is retained in the report. A 0.5 ms physics-step refinement with the same 2 ms controller also remains contact-free in all three cases; minimum-clearance changes are below 0.001 mm.

- [Three-position comparison video](results/three_positions/UR5e_Three_Positions.mp4)
- [Detailed report and coordinates](results/three_positions/UR5e_Three_Positions_Report.md)
- [Formal comparison figure](results/three_positions/UR5e_Three_Positions_Results.png)
- [Vector comparison figure](results/three_positions/UR5e_Three_Positions_Results.pdf)
- [Complete metrics and checks](results/three_positions/summary.json)

After completing the installation below, run:

```bash
python run_three_positions.py --no-video
MUJOCO_GL=egl python run_three_positions.py --render-only
```

Use `python run_three_positions.py` for simulation, analysis, and video in one command. The suite preserves the active single-scenario results. Each `results/three_positions/position_*` directory contains its own scenario, trajectory logs, metrics, snapshot, and basic-versus-designed video. The combined video plays all three cases sequentially. These selected examples do not establish a global avoidance guarantee.

## Install on a vanilla Windows PC using WSL2

In an administrator PowerShell terminal:

```powershell
wsl --install -d Ubuntu-24.04
```

Restart if requested, launch Ubuntu, and create a Linux username/password. Confirm version 2 using `wsl -l -v` in PowerShell. The remaining commands belong in the **Ubuntu terminal**, not PowerShell.

Install system dependencies:

```bash
sudo apt update
sudo apt install -y python3-venv python3-pip libgl1 libegl1 libglfw3 ffmpeg fonts-dejavu-core
```

Extract the project into a directory accessible from Ubuntu. Prefer a directory under your Linux home, such as `~/UR5e_MuJoCo_Project`. Open a terminal in that extracted directory; `README.md`, `simulate.py`, and `requirements.txt` must be visible there.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Tested numerical environment: Linux, Python 3.12.14, MuJoCo 3.3.7, NumPy 2.3.5, Matplotlib 3.10.8. Rendering was tested with Pillow 13.0.0 and headless EGL. Ubuntu 24.04's Python 3.12 is appropriate. Direct Ubuntu installation uses the same setup after the WSL-specific steps.

The model meshes and their license are included, so running this project does not require cloning Menagerie or downloading a robot through ROS.

## Main single-placement experiment (advanced entry point)

With the environment active:

```bash
python run_all.py
```

This rebuilds the scene, validates kinematics/geometry/gravity, runs the basic and designed cases plus a basic-controller free-space control experiment, checks the results, generates plots, and renders a video. Existing generated files in `results/` are replaced. A headless Linux session automatically selects EGL unless `MUJOCO_GL` is already set.

To run only simulation and plotting without graphics/video:

```bash
python run_all.py --no-video
```

To open the live MuJoCo viewer under Ubuntu/WSLg:

```bash
python simulate.py --mode avoidance --viewer
```

Use `--mode baseline` to inspect physical obstruction. The live viewer may run slower than real time depending on the computer. The noninteractive simulation is not paced by wall-clock time.

Individual commands are also available:

```bash
python build_model.py
python validate.py
python simulate.py --mode both
python validate.py --with-results
python analyze.py
MUJOCO_GL=egl python render.py
```

The final command can instead use `MUJOCO_GL=glfw` in a working graphical WSLg session. If EGL is unavailable on a headless system, install `libosmesa6` and try `MUJOCO_GL=osmesa`. If a live window cannot open, check the Windows GPU driver and WSLg before changing the control code. Numerical simulation and PNG/PDF plotting work without a live desktop.

For a half-speed copy after rendering:

```bash
ffmpeg -y -i results/UR5e_MuJoCo_Comparison.mp4 -vf "setpts=2.0*PTS" -an -c:v libx264 -crf 20 -pix_fmt yuv420p -movflags +faststart results/UR5e_MuJoCo_Comparison_Slow.mp4
```

## What each module does

| File | Responsibility |
| --- | --- |
| `kinematics.py` | Standard-DH transforms, accumulated FK, point Jacobians, static quaternion conversion. |
| `geometry.py` | Model-body/DH frame offsets, physical capsule centerlines, clearance gradients, gravity holding torques. |
| `controllers.py` | Basic resolved-rate tracking, null-space avoidance, velocity feedback, torque limits. |
| `simulate.py` | MuJoCo physics, shared actuation, logging, contact counts, free-space control case. |
| `validate.py` | Independent comparisons against simulator quantities and finite differences. |
| `build_model.py` | Documented changes from the licensed source model to the nominal-DH torque-driven scene. |
| `analyze.py` | Publication-style figures from simulation logs. |
| `render.py` | Synchronized replay, real-contact highlights, collision-geometry close-ups, and event pauses from recorded physical states. |
| `run_all.py` | Main comparison, free-space control, and validation. |
| `run_complete_project.py` | Entire submission: all experiments, videos, evidence figures, webpage, and consistency checks. |
| `verify_project.py` | Independent metric recomputation, video provenance, and webpage/data agreement. |
| `run_three_positions.py` | Three fixed obstacle placements, paired physical simulations, step refinement, and sequential video. |
| `analyze_three_positions.py` | English report, exact CSV metrics, and formal plots for the three-position suite. |
| `search_scenario.py` | Optional development helper showing how a fixed demonstration was selected. It is not needed to reproduce the included experiment. |

`scenario.json` fixes the initial angles, reference endpoints, obstacle, and avoidance settings. The comparison must use the same configuration for both controllers. Editing this file defines a new experiment; success is not guaranteed for arbitrary obstacles or paths.

`scenarios/challenging.json` preserves the new default and `scenarios/easy.json` preserves the original. To switch, copy the desired file over `scenario.json` and rerun. The exploratory `search_scenario.py` writes `scenarios/search_candidate.json`, leaving the active configuration unchanged.

## Kinematics and task definition

All positions are expressed in the standard-DH base, aligned with world coordinates. Joint angles are radians and distances are meters. The controlled point is the frame-6/flange origin, **not an independently specified tool with an offset**. Tool orientation is free.

The relative transform is:

`A_i = Rz(q_i) @ Tz(d_i) @ Tx(a_i) @ Rx(alpha_i)`.

`T_0i = A_1 @ ... @ A_i`. Joint i rotates about z_(i-1), through o_(i-1), giving the position-Jacobian column:

`J_i = cross(z_(i-1), endpoint - o_(i-1))`.

The sixth axis passes through the controlled flange origin, so its position-Jacobian column is zero. Specifying three position coordinates leaves a null space, although not every null-space direction usefully moves an obstructed link. Fixing full position and orientation would generally remove that freedom for this six-axis robot.

The reference is a straight line with quintic time scaling:

`p_d = A + s*(B-A)`, `s = 10*u^3 - 15*u^4 + 6*u^5`, `u = clip(t/T, 0, 1)`.

The analytic derivative supplies `v_d`. Position, velocity, and acceleration are continuous at the start and stop. The reference reaches B at 5 s and holds B through 6 s.

## Basic controller

```text
e = p_desired - p_actual
qdot_basic = pinv(J) @ (v_desired + kp*e)
```

`kp=8 /s` and `pinv` is NumPy's Moore-Penrose pseudoinverse, with a relative singular-value cutoff of 1e-10. When J has full row rank, velocities are executed exactly, and no bound is active, `e_dot = -kp*e`. Physical dynamics introduce finite tracking error. This controller has no term describing an obstacle, so a good endpoint command can still request an arm posture that intersects it.

## Designed controller

Each moving-link collision primitive is a capsule. For a centerline segment `[a,b]`, capsule radius r, spherical obstacle center c, and radius R:

```text
t = clip(dot(c-a,b-a) / dot(b-a,b-a), 0, 1)
p_closest = a + t*(b-a)
d = norm(p_closest-c) - r - R
```

The implementation handles a zero-length segment. Positive d is separation, zero is contact, and negative d indicates overlapping collision primitives. The margin need not equal minimum separation translation in deep overlap.

The gradient is calculated from a body-attached point Jacobian:

`g_i = normal_i.T @ J_point_i`.

At an interior closest point, changes of the interpolation parameter are tangential and perpendicular to the distance normal, so they do not contribute to the first distance derivative. Clamped endpoint cases use that endpoint's Jacobian. `validate.py` checks these gradients using central differences.

For activation distance `d0=0.16 m`:

```text
weights_i = max(0, (d0-d_i)/d0)
w = avoid_gain * sum(weights_i * gradient_i)
N = I - pinv(J) @ J
qdot_extra = N @ w
qdot_designed = qdot_basic + qdot_extra
```

`avoid_gain=15` has units rad^2/(m s) when angular units are written explicitly. This is gradient descent on a sum of squared clearance shortfalls, scaled by d0. The orthogonal projector satisfies `J @ N = 0`, so the extra term does not add commanded endpoint velocity. Its norm is bounded by 1 rad/s while preserving its null-space direction. A shared per-joint speed bound of 1.2 rad/s uses uniform scaling; activation is logged because scaling can reduce task speed.

This is local reactive avoidance. It is not a global planner or a hard safety guarantee. Projection can remove useful motion, gradients can conflict, and infeasible references cannot be tracked safely merely by adding a null-space term. The included scenario was selected to be feasible and is tested as such.

## Explicit motor control and physics

The source model's hidden position actuators are removed. Six torque motors are controlled by:

`tau = Kv * (qdot_command - qdot_actual) + gravity_compensation(q)`.

`Kv = [160,160,120,35,30,25] N m s/rad`. Torques are bounded by `[150,150,150,28,28,28] N m`. Both cases share these settings. Gravity compensation is implemented as `-sum(J_com.T @ (mass*gravity))` using our own FK, point Jacobians, and the model's static masses and COM offsets.

MuJoCo uses `implicitfast`, gravity `[0,0,-9.81] m/s^2`, a 1 ms physics step, and a 2 ms Cartesian-controller interval. Contacts and joint limits remain active for both cases. The baseline's torque saturation and speed limiting after physical blockage are recorded rather than hidden.

The controller does not call MuJoCo IK, Jacobian, mass-matrix, inverse-dynamics, or bias-force functions. Static model/name reads and physical simulation calls are used normally. `mj_geomDistance` and `qfrc_bias` are consulted **only in the independent verification script**.

## Model provenance and changes

Source: [Google DeepMind MuJoCo Menagerie UR5e](https://github.com/google-deepmind/mujoco_menagerie/tree/main/universal_robots_ur5e), source repository revision `79a68d43c43bf2a2b281495be4c0fe7759506db2`. The original source, meshes, README, and BSD-3-Clause license are preserved under `models/ur5e/`.

Nominal geometry source: [Universal Robots DH parameters](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/).

The available source model has simplified/rounded offsets. `build_model.py` changes shoulder height to 0.1625 m, forearm body y-offset to -0.1317 m, wrist-1 body z-offset to 0.3922 m, wrist-3 body z-offset to 0.0997 m, and attachment y-offset to 0.0996 m. The lateral offsets then sum to the DH d4 value, 0.1333 m. Visual meshes are reused. The flange collision cylinder is replaced by its enclosing capsule so the same primitives are used in our code and the engine. This is an explicit approximation, not hardware calibration.

Body/DH origins differ. The code derives constant offsets from static zero-angle local transforms, then obtains body poses from our DH FK. It does not treat the DH-origin polyline as the physical robot surface. Collision clearance is the minimum over the nine modeled moving-link capsules. The fixed base is not represented by an additional collision capsule in this source model.

The obstacle is positioned **before model compilation**. Moving a static world geom afterward without updating its compiled spatial hierarchy can suppress contacts; this project avoids that failure mode.

## Measured results for the included scenario

| Metric | Basic, obstacle absent | Basic, obstacle present | Designed, obstacle present |
| --- | ---: | ---: | ---: |
| Maximum tracking error [mm] | 0.0893 | 100.679 | 0.3207 |
| RMS tracking error [mm] | 0.0460 | 49.494 | 0.1068 |
| Final tracking error [mm] | 0.00000217 | 11.077 | 0.00126 |
| Minimum obstacle clearance [mm] | Obstacle moved away | -1.210 | 6.313 |
| Obstacle-contact physics samples | 0 | 4480 | 0 |
| Torque-saturated physics steps | 0 | 797 | 0 |
| Self-contact / floor-contact samples | 0 / 0 | 0 / 0 | 0 / 0 |

The same baseline tracks well in free space. With the new sphere position, a link contacts it at about 1.52 s; the endpoint then departs from the reference while the controller requests motion against the obstruction. The designed controller changes wrist/arm posture before contact and follows the same reference without obstacle contact. Its closest approach is 6.313 mm at approximately 2.734 s, at `wrist_3_link`. The small negative basic-controller clearance is MuJoCo's compliant contact penetration, not an animation passing freely through a solid object.

### How the placement is more demanding

| Quantity | Original placement | Close-passage placement |
| --- | ---: | ---: |
| Sphere center [m] | [-0.04544, -0.13209, 0.55172] | [-0.436636, -0.028135, 0.231074] |
| Sphere-center distance to desired endpoint segment [mm] | 485.73 | 101.46 |
| Minimum designed-controller clearance [mm] | 50.37 | 6.31 |
| Maximum designed-controller tracking error [mm] | 0.200 | 0.321 |
| Designed-controller obstacle contacts | 0 | 0 |

This is a stronger test of **local clearance near the task**, not a claim that every difficulty measure increases. In particular, the previous placement required a larger maximum joint-space posture difference from the free-space baseline (2.62 rad versus 1.87 rad). The new placement leaves about eight times less minimum separation and brings the sphere close to the flange trajectory. The path remains geometrically feasible; the obstacle does not deliberately intersect the required endpoint path. `results/challenge_comparison.json` records the unchanged settings and measured comparison.

These are simulation results for the documented capsule model, inertial values, actuator model, and fixed scenario. They do not establish physical UR5e performance or global avoidance reliability.

## Verification and stored data

`validate.py` checks 30 random configurations. Maximum observed discrepancies:

- Endpoint position against MuJoCo: approximately 4.4e-16 m.
- Capsule-sphere clearance against engine distance queries: approximately 5.8e-16 m.
- Gravity holding torque against the engine's zero-velocity bias reference: approximately 5.7e-14 N m.
- Our point Jacobian against finite differences: approximately 1.2e-10 m/rad.
- Clearance gradients against finite differences: approximately 1.4e-10 m/rad.

The designed case's maximum `norm(J @ qdot_extra)` is approximately 6.4e-14 m/s before any total-speed scaling. Its position Jacobian remains full row rank in this run. `--with-results` additionally checks actual baseline obstruction, free-space tracking, designed clearance, tracking error, torque saturation, and joint-limit margins. The new scenario explicitly requires positive clearance above 5 mm; the original used a 10 mm criterion. A physics-step refinement check halves the physics step from 1 ms to 0.5 ms while retaining the outer controller interval at 2 ms. Minimum clearance changes from 6.3131 mm to 6.3076 mm (about 0.0055 mm), and neither run contacts the obstacle. Details are in `results/timestep_refinement.json`.

`results/*.npz` store synchronized arrays: time, q, qvel, desired and actual endpoint positions, commanded joint velocity, torque, minimum clearance, obstacle-contact count, null-space residual, speed scaling, and Jacobian conditioning. JSON files record metrics and units. `analyze.py` regenerates figures directly from those arrays.

## Submission status

This package contains runnable project code, an isolated installer and execution launcher, explanatory source comments, a code walkthrough, the robot assets/license, simulation data, figures, videos, and a GitHub Pages homepage under `docs/`. Publication is prepared for account JosLo761 and repository `ur5e-obstacle-avoidance`; the existing external repository must receive this revised code as well as the revised webpage. The small synchronization package and workflow described in `SYNC_PROJECT_FROM_PHONE.md` update both together. A prepared local revision does not itself verify the next public deployment. Preserve the third-party model license.
