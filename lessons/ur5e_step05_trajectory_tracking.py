"""Step 5: Track an A-to-B endpoint trajectory with a resolved-rate controller.

Run with Steps 1 through 5 in the same directory:
    python ur5e_step05_trajectory_tracking.py

Additional dependency: matplotlib. Output is written to step05_results/.
This is a KINEMATIC simulation with ideal joint velocity execution. It does
not simulate masses, actuator dynamics, contacts, or obstacles. MuJoCo will
later supply the physical simulation after the coordinate frames are aligned.

The endpoint is the standard-DH frame-6 origin; its orientation is free.
All geometric calculations and the controller use our NumPy implementations.
"""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

from ur5e_step02_forward_kinematics import forward_kinematics
from ur5e_step03_jacobian import position_jacobian


@dataclass
class TrackingResult:
    """Keep desired and actual states sampled at the same physical times."""

    time: np.ndarray  # Time [s], including the final sample.
    q: np.ndarray  # Joint angles [rad], shape (N, 6).
    position: np.ndarray  # Actual endpoint positions [m], shape (N, 3).
    desired: np.ndarray  # Desired endpoint positions [m], shape (N, 3).
    qdot: np.ndarray  # Commanded joint velocities [rad/s].
    speed_scale: np.ndarray  # 1 unless uniform velocity limiting is active.
    sigma_min: np.ndarray  # Smallest singular value of J_p [m/rad].
    move_duration: float  # Time at which the desired endpoint reaches B.
    kp: float  # Cartesian feedback gain [1/s].
    max_joint_speed: float  # Uniform per-joint speed bound [rad/s].


def straight_line_reference(t, point_a, point_b, duration):
    """Return desired position and velocity along a straight segment.

    A straight Cartesian path does not require a sudden constant velocity.
    We use p_d=A+s*(B-A), with quintic time scaling:
        s(tau) = 10*tau**3 - 15*tau**4 + 6*tau**5, tau=t/duration.
    The scaling has zero velocity and acceleration at both endpoints. Before
    t=0 it holds A; after duration it holds B. It does not avoid obstacles.
    """
    if duration <= 0 or not np.isfinite(duration):
        raise ValueError("duration must be positive and finite.")
    a = np.asarray(point_a, dtype=float)
    b = np.asarray(point_b, dtype=float)
    if a.shape != (3,) or b.shape != (3,) or not np.all(np.isfinite([a, b])):
        raise ValueError("A and B must be finite three-coordinate positions.")

    tau = np.clip(t / duration, 0.0, 1.0)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    sdot = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / duration
    return a + s * (b - a), sdot * (b - a)


def resolved_rate_command(
    q, desired_position, desired_velocity, kp=4.0, max_joint_speed=1.0
):
    """Compute joint velocities from Cartesian feedforward and feedback.

    v_command = v_desired + kp*(p_desired-p_actual)
    qdot = pinv(J_p) @ v_command

    kp is a positive scalar in 1/s, equivalent to Kp=kp*I_3. With exact
    continuous kinematics, full row rank, and no velocity limiting:
        e_dot = v_desired - J_p*qdot = -kp*e.
    The local error consequently decays exponentially under those conditions.
    Discrete integration, rank loss, and limiting modify that ideal behavior.

    A common scaling factor limits the largest absolute joint speed while
    retaining the direction of the requested joint velocity vector. This is
    an explicit numerical bound, not a manufacturer-derived actuator model.
    """
    if not np.isfinite(kp) or kp <= 0:
        raise ValueError("kp must be positive and finite.")
    if not np.isfinite(max_joint_speed) or max_joint_speed <= 0:
        raise ValueError("max_joint_speed must be positive and finite.")

    p = forward_kinematics(q)[6, :3, 3]
    J = position_jacobian(q)
    error = np.asarray(desired_position) - p
    velocity_command = np.asarray(desired_velocity) + kp * error

    # pinv is basic NumPy linear algebra. The kinematics and control law
    # themselves are our implementation, not a robotics-library controller.
    qdot = np.linalg.pinv(J, rcond=1e-10) @ velocity_command
    peak_speed = float(np.max(np.abs(qdot)))
    scale = min(1.0, max_joint_speed / peak_speed) if peak_speed > 0 else 1.0
    qdot *= scale

    # Recording sigma_min makes rank/conditioning problems visible in the
    # results. A small singular value is not a proof of a collision.
    sigma_min = float(np.linalg.svd(J, compute_uv=False)[-1])
    return qdot, scale, sigma_min


def simulate_tracking(
    q_initial,
    point_a,
    point_b,
    duration=4.0,
    hold=1.0,
    dt=0.005,
    kp=4.0,
    max_joint_speed=1.0,
):
    """Integrate q_dot with explicit Euler under an ideal velocity assumption.

    Unlike offline IK, every update now advances physical simulation time:
        q[k+1] = q[k] + h*qdot[k].
    h is no larger than the requested dt; the grid includes the end time.
    No offline IK is solved at each sample, and no IK backtracking changes
    the physical timestep. Obstacle and joint-angle constraints are absent.
    """
    q = np.asarray(q_initial, dtype=float).copy()
    forward_kinematics(q)  # Validate the initial six-angle vector.
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError("dt must be positive and finite.")
    if not np.isfinite(hold) or hold < 0:
        raise ValueError("hold must be nonnegative and finite.")
    straight_line_reference(0.0, point_a, point_b, duration)

    steps = int(np.ceil((duration + hold) / dt))
    time = np.linspace(0.0, duration + hold, steps + 1)
    h = time[1] - time[0]
    q_history = np.empty((steps + 1, 6))
    position = np.empty((steps + 1, 3))
    desired = np.empty_like(position)
    qdot = np.empty_like(q_history)
    scales = np.empty(steps + 1)
    singular_values = np.empty(steps + 1)

    for k, t in enumerate(time):
        # Sample the reference and the actual state at the SAME time.
        p_desired, v_desired = straight_line_reference(t, point_a, point_b, duration)
        q_history[k] = q
        position[k] = forward_kinematics(q)[6, :3, 3]
        desired[k] = p_desired
        qdot[k], scales[k], singular_values[k] = resolved_rate_command(
            q, p_desired, v_desired, kp, max_joint_speed
        )

        # The last sample has a command for inspection, but there is no
        # integration beyond the requested final time.
        if k < steps:
            q = q + h * qdot[k]

    return TrackingResult(
        time,
        q_history,
        position,
        desired,
        qdot,
        scales,
        singular_values,
        duration,
        kp,
        max_joint_speed,
    )


def tracking_metrics(result):
    """Report trajectory errors and command bounds with explicit units."""
    errors = np.linalg.norm(result.desired - result.position, axis=1)
    moving = result.time <= result.move_duration
    return {
        "simulation": "Ideal joint velocity kinematics; no obstacles or dynamics",
        "actual_timestep_s": float(result.time[1] - result.time[0]),
        "move_duration_s": float(result.move_duration),
        "hold_duration_s": float(result.time[-1] - result.move_duration),
        "kp_per_s": float(result.kp),
        "joint_speed_bound_rad_s": float(result.max_joint_speed),
        "initial_joint_angles_rad": result.q[0].tolist(),
        "point_a_m": result.desired[0].tolist(),
        "point_b_m": result.desired[-1].tolist(),
        "initial_error_mm": float(1000 * errors[0]),
        "moving_rms_error_mm": float(1000 * np.sqrt(np.mean(errors[moving] ** 2))),
        "maximum_error_mm": float(1000 * np.max(errors)),
        "final_error_mm": float(1000 * errors[-1]),
        "maximum_absolute_joint_speed_rad_s": float(np.max(np.abs(result.qdot))),
        "speed_limited_samples": int(np.count_nonzero(result.speed_scale < 1)),
        "minimum_position_jacobian_singular_value_m_rad": float(
            np.min(result.sigma_min)
        ),
    }


def save_outputs(result, directory):
    """Write reproducible numerical logs and a formal, labeled results figure."""
    import matplotlib

    matplotlib.use("Agg")  # Saving figures works without an Ubuntu GUI session.
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    metrics = tracking_metrics(result)
    (directory / "tracking_metrics.json").write_text(
        json.dumps(metrics, indent=2) + "\n", encoding="utf-8"
    )

    # Export enough information to recompute the errors and inspect commands.
    error_mm = 1000 * np.linalg.norm(result.desired - result.position, axis=1)
    data = np.column_stack(
        [
            result.time,
            result.desired,
            result.position,
            result.q,
            result.qdot,
            error_mm,
            result.speed_scale,
            result.sigma_min,
        ]
    )
    header = (
        ["time_s"]
        + [f"desired_{c}_m" for c in "xyz"]
        + [f"actual_{c}_m" for c in "xyz"]
        + [f"q{i}_rad" for i in range(1, 7)]
        + [f"qdot{i}_rad_s" for i in range(1, 7)]
        + ["error_norm_mm", "speed_scale", "sigma_min_m_rad"]
    )
    np.savetxt(
        directory / "tracking_log.csv",
        data,
        delimiter=",",
        header=",".join(header),
        comments="",
        fmt="%.12e",
    )

    # Defined borders, legible labels, restrained colors, and embedded vector
    # fonts make the plots suitable for inclusion in a technical report.
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 11,
            "axes.labelsize": 12,
            "axes.titlesize": 12,
            "axes.linewidth": 1.0,
            "xtick.labelsize": 10,
            "ytick.labelsize": 10,
            "legend.fontsize": 9,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )
    fig = plt.figure(figsize=(12, 8.4), constrained_layout=True)
    path_ax = fig.add_subplot(2, 2, 1, projection="3d")
    error_ax = fig.add_subplot(2, 2, 2)
    velocity_ax = fig.add_subplot(2, 2, 3)
    norm_ax = fig.add_subplot(2, 2, 4)

    # Overlay the path geometry; tracking errors receive separate plots
    # because their small scale can be invisible in a workspace overview.
    path_ax.plot(*result.position.T, color="#D55E00", lw=2.8, label="Actual")
    path_ax.plot(*result.desired.T, color="#17365D", lw=1.6, ls="--", label="Desired")
    for label, point in [("A", result.desired[0]), ("B", result.desired[-1])]:
        path_ax.scatter(*point, color="#17365D", s=35, depthshade=False)
        path_ax.text(*point, f"  {label}", fontsize=11)
    path_ax.set(xlabel="X [m]", ylabel="Y [m]", zlabel="Z [m]", title="Endpoint path")
    spans = np.maximum(np.ptp(result.desired, axis=0), 0.02)
    path_ax.set_box_aspect(spans)
    path_ax.view_init(elev=24, azim=-58)
    path_ax.tick_params(labelsize=9, pad=1)
    for axis in [path_ax.xaxis, path_ax.yaxis, path_ax.zaxis]:
        axis.set_major_locator(MaxNLocator(nbins=4))
    path_ax.legend(loc="upper left")

    colors = ["#0072B2", "#D55E00", "#009E73"]
    components = 1000 * (result.desired - result.position)
    for i, color in enumerate(colors):
        error_ax.plot(
            result.time, components[:, i], color=color, lw=1.6, label=f"$e_{'xyz'[i]}$"
        )
    error_ax.set(
        title="Cartesian error components",
        xlabel="Time [s]",
        ylabel="Desired minus actual [mm]",
    )
    error_ax.legend(ncol=3)

    joint_colors = ["#0072B2", "#D55E00", "#009E73", "#CC79A7", "#E69F00", "#555555"]
    for i, color in enumerate(joint_colors):
        velocity_ax.plot(
            result.time, result.qdot[:, i], color=color, lw=1.4, label=f"Joint {i+1}"
        )
    velocity_ax.set(
        title="Commanded joint velocities",
        xlabel="Time [s]",
        ylabel="Joint velocity [rad/s]",
    )
    velocity_ax.legend(ncol=3)

    # A linear scale includes the exactly zero initial error without a
    # display floor or omitted samples.
    norm_ax.plot(result.time, error_mm, color="#17365D", lw=1.8)
    norm_ax.set(
        title="Position error norm", xlabel="Time [s]", ylabel="Error norm [mm]"
    )
    for ax in [error_ax, velocity_ax, norm_ax]:
        ax.axvline(result.move_duration, color="0.35", ls="--", lw=1)
        ax.axvspan(result.move_duration, result.time[-1], color="0.93", zorder=0)
        ax.grid(True, which="major", color="0.85", lw=0.6)
        ax.set_xlim(result.time[0], result.time[-1])
        for spine in ax.spines.values():
            spine.set_color("black")
    fig.suptitle("UR5e baseline tracking | Ideal joint velocities", fontsize=15)
    fig.savefig(directory / "UR5e_Baseline_Tracking.png", dpi=220)
    fig.savefig(directory / "UR5e_Baseline_Tracking.pdf")
    plt.close(fig)
    return metrics


def main():
    """Track a smooth 4 s segment and hold its endpoint for another second."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("step05_results"))
    args = parser.parse_args()
    q_initial = np.deg2rad([0.0, -60.0, 90.0, -30.0, 90.0, 0.0])
    point_a = forward_kinematics(q_initial)[6, :3, 3].copy()
    point_b = point_a + np.array([0.12, 0.08, 0.10])
    result = simulate_tracking(q_initial, point_a, point_b)
    metrics = save_outputs(result, args.output)
    print(json.dumps(metrics, indent=2))
    print("\nResults directory:", args.output.resolve())


if __name__ == "__main__":
    main()
