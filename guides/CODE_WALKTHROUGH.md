# Code Walkthrough: Equations, Frames, and Execution

This guide accompanies the explanatory comments inside the Python modules. The code implements position tracking and local obstacle avoidance explicitly using NumPy. MuJoCo integrates the physical model and resolves contacts. It is not used as an IK or controller library.

## Reading order

1. `scenario.json`: the experiment's initial joint angles, A and B, obstacle, timing, and gains.
2. `kinematics.py`: the DH chain and translational point Jacobian.
3. `geometry.py`: physical capsule surfaces, clearance gradients, and gravity compensation.
4. `controllers.py`: reference, position tracking, null-space avoidance, motor torque.
5. `simulate.py`: the 2 ms outer loop inside the 1 ms physics loop.
6. `validate.py`: independent numerical checks of the preceding mathematics.
7. `render.py`: replay annotations and videos of recorded physical motion.

`setup.sh`, `doctor.py`, and `run_demo.sh` handle installation and execution. They are not part of the control law. The earlier incremental derivations are included in the [supporting material archive](../archive/supporting-material.zip).

## Array dimensions and units

| Quantity | Shape | Units / interpretation |
| --- | --- | --- |
| `q`, `qvel`, commanded `velocity` | `(6,)` | rad, rad/s, rad/s |
| `p`, `p_desired`, `v_desired` | `(3,)` | m, m, m/s |
| DH transforms `T` | `(7,4,4)` | base identity through flange transform |
| Position Jacobian `J` | `(3,6)` | m/rad |
| Pseudoinverse `pinv` | `(6,3)` | rad/m |
| Null-space projector `projector` | `(6,6)` | maps joint motion to the position-task null space |
| Capsule clearances `distances` | `(9,)` | m; positive means separated |
| Clearance `gradients` | `(9,6)` | m/rad |
| Motor `requested` / applied torque | `(6,)` | N m |

World axes coincide with the aligned standard-DH base. Joint orientation is not a controlled task in this experiment. The controlled endpoint is the flange origin, without a separate tool offset.

## Forward kinematics and the Jacobian

`dh()` expands `Rz(theta) Tz(d) Tx(a) Rx(alpha)` into a homogeneous matrix. In `frames()`, `out[i+1] = out[i] @ dh(...)` composes the next joint transform. Its last column gives an origin in world axes, and its first three columns give the local basis directions.

In `point_jacobian()`, the revolute-joint formula is:

```text
J[:,j] = cross(z_(j-1), point - o_(j-1))
```

The `np.cross(...).T` line computes these columns in a vectorized form. Columns belonging to downstream joints remain zero for points on upstream bodies. The flange origin lies on joint 6's axis, so that axis contributes no translational endpoint velocity.

## The straight reference

`reference()` clips normalized time `s=t/T` to `[0,1]`. The blend `10*s**3-15*s**4+6*s**5` controls progress along A--B. The analytic derivative divides by T through the chain rule. The reference reaches B after five seconds and then holds for one second.

## Basic controller

The important lines in `command()` implement:

```text
e = p_desired - p
base = pinv(J) @ (v_desired + kp*e)
```

`np.linalg.pinv()` is an SVD-based linear algebra operation; it is not a robotics-library IK function. For full row rank and ideal velocity execution, `J @ pinv(J) = I_3` and `e_dot=-kp*e`. Physical actuation, limits, and contacts can prevent ideal velocity execution.

The basic controller has no obstacle term. It can track the endpoint successfully while requesting a link posture that intersects a sphere. Physical contact then blocks motion and increases endpoint error. The free-space baseline is a separate control experiment demonstrating that poor tracking is caused by the obstruction in this setup.

## Capsule clearance and its derivative

`geometry.py` uses actual modeled collision capsules, rather than the line joining DH origins or the decorative mesh surface. For capsule centerline endpoints a,b and sphere center c:

```text
u = clip(dot(c-a,b-a) / dot(b-a,b-a), 0, 1)
p_closest = a + u*(b-a)
d = norm(p_closest-c) - capsule_radius - obstacle_radius
```

Subtracting both radii converts a centerline distance into a surface clearance. Clamping u handles endpoints; a zero-length segment is handled as a sphere. The normal points from the obstacle toward the link. The line `normal @ point_jacobian(...)` implements the distance gradient in joint coordinates. For an interior closest point, the derivative of u contributes only tangential motion, perpendicular to the normal, so it does not change the first distance derivative.

## Designed controller

Near-obstacle links contribute to an ascent vector:

```text
weights = max(0, (activation-distances)/activation)
ascent = avoid_gain * sum(weights[:,None] * gradients, axis=0)
N = I_6 - pinv(J) @ J
extra = N @ ascent
velocity = base + extra
```

`weights[:,None]` permits row-wise NumPy broadcasting. Projecting with N leaves `J @ extra` approximately zero. It lets posture change while preserving commanded endpoint velocity under the stated ideal conditions. Uniformly limiting the norm of `extra` preserves its null-space direction. Uniformly scaling the complete command to meet the joint-speed bound may reduce primary task speed, so the code records when that occurs.

This is a local reactive method. It can fail in different geometries, at singularities, or for infeasible paths. Three selected successful positions do not prove global safety.

## Motor torques and gravity

`motor_torque()` applies:

```text
tau_requested = Kv*(qdot_command-qdot_measured) + gravity_compensation(q)
tau = clip(tau_requested, -torque_limit, torque_limit)
```

This is proportional velocity feedback. Gravity holding torque is calculated explicitly by summing `-J_com.T @ (mass*gravity)` over bodies. The negative sign counteracts gravitational loading. All point Jacobians and body poses come from our own DH mathematics.

## Simulation and logging

`simulate.py` compiles the sphere position before creating the MuJoCo model. Moving a static sphere after compilation can leave the engine's spatial hierarchy stale; this implementation avoids that contact-detection problem.

The outer controller updates every 2 ms. A held velocity command is converted into torque using fresh measured speed every 1 ms. `data.ctrl[:] = torque` supplies the motors; `mj_step()` integrates actual motion with contact forces enabled for both cases. The code never replaces `qpos` with an imposed animation path.

Contacts are counted at physical steps. A value such as 3464 contact samples describes sustained contact, not 3464 distinct impacts. Positions, errors, clearances, saturation, joint-limit margin, and null-space residual are saved for inspection. Array-valued data is copied into the log so later integration cannot mutate earlier samples.

## Verification and visualization

`validate.py` independently compares our FK, body transforms, collision clearances, and gravity torques against simulator references. Those engine references occur only in verification, not in the controller. Finite differences independently check analytic Jacobians and gradients.

`render.py` reads the recorded physical states. Red links and yellow rings are triggered by real obstacle contacts recomputed at those states. The lower close-ups show collision primitives. Pauses repeat recorded frames with simulation time held; they do not change motion or controller outcomes.

The three-position suite keeps gains, initial joints, radius, timing, and desired path unchanged. It reports both nominal and refined physics timesteps, including the one nominal torque-saturated step in position 3. Full results and the selected-case limitations are retained in its report.


## Complete project and webpage pipeline

`bash run_demo.sh --complete` selects `run_complete_project.py`. The orchestration uses the same interpreter for every stage and resolves paths from the project directory. It executes the main pair plus free-space basic control, the three additional pairs, and all three timestep refinements. It then renders comparison videos, reconstructs the browser inspector from saved joint states, plots the recorded measurements, and builds the complete mathematical page.

`verify_project.py` is the link between those outputs. It recomputes RMS/final/maximum position errors and minimum geometric clearance from raw NPZ arrays. It checks suite acceptance, verifies the visible HTML table, and compares all 726 embedded inspector samples against the original logs. The final JSON report is available both in `results/project_consistency.json` and `docs/assets/project_consistency.json`.

A recording fingerprint hashes array names, dtypes, shapes, and sample bytes together with physical model/source inputs. Video/PNG file hashes are paired with that fingerprint only after the renderers finish successfully. `--complete --no-video` checks an existing pairing and stops if the saved clips belong to different recordings. This avoids silently displaying old videos beside newly computed curves. A different computer can produce slightly different floating-point samples; if that changes the fingerprint, regenerate media instead of assuming identity.

`build_homepage.py` reads the metric JSON files, prepared vector figures, and recorded geometry JSON. Its table values and video-selector readouts are generated from those files. The mathematical narrative describes the fixed submitted task; the consistency check rejects incompatible task settings rather than displaying a derivation for another experiment. The controller equations, gains, obstacle positions, and physical limits remain those already explained above.


## Presentation typography and narrative

The mathematical presentation is organized as a causal argument: define the position task, establish unobstructed baseline tracking, identify link contact as the failure mechanism, measure capsule clearance, project its gradient into the position-task null space, and inspect physical outcomes. Long DH and objective-function derivations remain expandable.

Visible formulas use pre-rendered STIX SVG paths. Independent statements wrap between SVG fragments on narrow screens, while each expression keeps its glyph proportions. Accessible MathML and original TeX remain in the template. `website/typeset_website_math.py` is an optional editing tool; it is not called by the simulation or complete-project pipeline. Thus rebuilding the project does not require a new graphics/math package beyond the existing locked environment.

## Why the SVD cutoff and damping differ

The implemented `np.linalg.pinv(J, rcond=1e-10)` inverts retained singular values
and discards values below a relative threshold. The projector `I - J^+ J`
removes motion along the retained right-singular directions. With full row rank
at that threshold, the added term has zero Cartesian position velocity in exact
arithmetic. In numerical experiments the residual is recorded as
`norm(J @ extra)` before common speed limiting.

A damped least-squares inverse would replace each inverse gain with
`sigma / (sigma**2 + lambda**2)`. Along a retained right-singular direction,
`I - J_damped @ J` would leave a fraction
`lambda**2 / (sigma**2 + lambda**2)`. The resulting secondary command generally
changes the task velocity. The simulation results here use the cutoff-based
inverse. The distinction matters when comparing controllers near singularity.

Three checks for explaining the result:

1. Why does a clear flange segment still admit a collision? Compare the
   point-to-sphere clearance to the minimum capsule-to-sphere clearance. The
   latter depends on the changing posture and the thickness of the links.
2. Why can posture change while a velocity request is preserved? At full row
   rank the three-coordinate position task leaves three joint-rate directions
   in the null space. Orientation remains unconstrained.
3. Why is a positive recorded gap not a proof of safety? The projected gradient
   is local, the primary command can reduce clearance, and actuator limits and
   dynamics affect execution. The tests establish clearance for the modeled runs.
