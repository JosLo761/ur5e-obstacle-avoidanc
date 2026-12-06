# UR5e: Three Additional Obstacle Positions

Three separate experiments use one fixed sphere each. Only its center changes; radius (55 mm), initial joints, desired trajectory, timing, gains, activation distance, speed limits, torque limits, and contact dynamics remain identical to the active project setup. Orientation remains unconstrained.

Positions were preselected from earlier geometric screening before running this suite. These are deliberately selected demonstrations, not a random sample or proof of global avoidance. All reported outcomes come from MuJoCo dynamics with obstacle contacts enabled for both controllers.

## Obstacle centers in the DH/world base

| Position | x [m] | y [m] | z [m] | Initial clearance [mm] |
| --- | ---: | ---: | ---: | ---: |
| Position 1: elevated final approach | -0.307678 | 0.087156 | 0.354094 | 47.74 |
| Position 2: lower final approach | -0.306775 | 0.117955 | 0.299927 | 103.79 |
| Position 3: moving wrist passage | -0.370247 | 0.030830 | 0.260076 | 66.75 |

## Physical outcomes

| Position | Basic hits? | Basic max error [mm] | Designed contacts | Designed min gap [mm] | Designed max error [mm] |
| --- | --- | ---: | ---: | ---: | ---: |
| position_1 | Yes | 75.474 | 0 | 5.101 | 0.193 |
| position_2 | Yes | 34.178 | 0 | 5.909 | 0.139 |
| position_3 | Yes | 61.357 | 0 | 8.102 | 0.288 |

A contact sample is a simulation step containing contact, not a count of distinct impacts. `summary.json` and `metrics.csv` retain all saturation, speed-limit, joint-limit, self-contact, and floor-contact measurements. Negative baseline clearance represents compliant contact penetration.

## Checks and physics-step refinement

The suite checks that the basic controller hits, while the designed controller has zero obstacle contacts, strictly positive clearance, less than 1 mm maximum position error, no self/floor contacts, and positive joint-limit margin. It reports torque saturation separately. These checks are specific to the three selected cases.

| Position | Nominal checks | Refined min gap [mm] | Gap change [mm] | Refined max error [mm] | Designed saturated steps (nominal / refined) |
| --- | --- | ---: | ---: | ---: | ---: |
| position_1 | PASS | 5.101 | +0.0008 | 0.193 | 0 / 0 |
| position_2 | PASS | 5.910 | +0.0004 | 0.144 | 0 / 0 |
| position_3 | PASS | 8.102 | +0.0001 | 0.289 | 1 / 1 |

Refinement halves the physics timestep from 1 ms to 0.5 ms while holding the outer controller interval at 2 ms. Every refined outcome is retained even if a check fails.

## Reproduce and inspect

From the project root after installing requirements:

```bash
python run_three_positions.py --no-video
MUJOCO_GL=egl python run_three_positions.py --render-only
```

Use `python run_three_positions.py` to run simulation, analysis, and video in one command. The active `scenario.json` and its `results/*.npz` remain unchanged. Each position subfolder stores its own scenario, physical states, metrics, snapshot, and synchronized basic-versus-designed video. `UR5e_Three_Positions.mp4` plays the three comparisons sequentially.

Videos use contact-driven red highlights and yellow projected contact rings, with real collision geometry in the lower close-ups. Pauses hold the replay clock at the first basic-controller contact and minimum designed-controller gap. The desired and actual endpoint paths remain visible.

The project controls only endpoint position. Its null-space term can change posture without requesting additional endpoint velocity. A blocked arm therefore need not imply that the endpoint path itself intersects the sphere. Different obstacle positions may still cause local minima or infeasible avoidance; these three examples do not establish a global guarantee.
