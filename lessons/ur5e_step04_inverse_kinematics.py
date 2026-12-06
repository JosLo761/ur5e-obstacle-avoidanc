"""Step 4: Solve nominal UR5e position IK using our FK and Jacobian.

Keep Steps 1 through 4 together and run in the Python environment:
    python ur5e_step04_inverse_kinematics.py

Dependency: NumPy, plus our functions from Steps 2 and 3.
All positions are in meters in the standard-DH base; angles are in radians.
The target point is the DH frame-6 origin and its orientation is free.

At every iteration:
    error = target_position - current_position
    joint_correction = pseudoinverse(position_Jacobian) @ error
    new_q = q + step_size * joint_correction

This is an offline position IK calculation. Iteration count is NOT time,
and the correction is NOT a torque or a commanded physical joint velocity.
It has no collision constraints, joint limits, or orientation objective yet.
It finds a local solution from a seed when possible; it is not a global
reachability certificate and cannot guarantee convergence for every seed.
The nominal DH model still needs alignment with the selected MuJoCo model.
"""

from dataclasses import dataclass

import numpy as np

from ur5e_step02_forward_kinematics import forward_kinematics
from ur5e_step03_jacobian import position_jacobian


@dataclass
class IKResult:
    """Return a configuration together with explicit evidence of convergence."""

    q: np.ndarray  # Final six joint coordinates [rad].
    position: np.ndarray  # Final frame-6 origin in the DH base [m].
    converged: bool  # True only if the position tolerance is met.
    iterations: int  # Number of accepted joint-coordinate updates.
    error_norm: float  # Final Euclidean position error [m].
    error_history: np.ndarray  # Initial error followed by accepted errors [m].
    reason: str  # Termination explanation, including failures.


def inverse_kinematics_position(
    target: np.ndarray,
    q_seed: np.ndarray,
    tolerance: float = 1e-6,
    max_iterations: int = 200,
    max_joint_step: float = 0.15,
) -> IKResult:
    """Find joint angles whose endpoint approaches a three-coordinate target.

    Parameters
    ----------
    target : array-like, shape (3,)
        Desired position in meters in the standard-DH base frame.
    q_seed : array-like, shape (6,)
        Initial guess in radians. Different guesses can yield different
        postures because orientation is unconstrained. The input is copied.
    tolerance : float
        Success threshold on the Cartesian error norm, in meters. This is
        a numerical-model tolerance, not a physical robot accuracy claim.
    max_iterations : int
        Maximum accepted updates; terminate explicitly if the target is
        not reached by then. Zero allows checking the seed without updates.
    max_joint_step : float
        Maximum Euclidean norm of an angular correction, in radians. The
        default 0.15 rad is about 8.6 degrees of total vector norm. It keeps
        individual linearization steps small; it is not a joint speed limit.

    Returns
    -------
    IKResult
        Always inspect converged before treating q as a successful solution.
        Failure can mean an unreachable target, an unsuitable initial guess,
        a stationary configuration, or insufficient allowed iterations.
    """
    # Validate geometry inputs. Copy the seed so callers keep their original
    # configuration even though the algorithm updates its internal estimate.
    target = np.asarray(target, dtype=float)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError("target must contain three finite coordinates in meters.")
    q = np.asarray(q_seed, dtype=float).copy()
    forward_kinematics(q)  # Reuse the FK check for six finite joint angles.
    if not np.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("tolerance must be positive and finite.")
    if not isinstance(max_iterations, (int, np.integer)) or max_iterations < 0:
        raise ValueError("max_iterations must be a nonnegative integer.")
    if not np.isfinite(max_joint_step) or max_joint_step <= 0:
        raise ValueError("max_joint_step must be positive and finite.")

    history = []
    for iteration in range(max_iterations + 1):
        # Evaluate the nonlinear FK again at the CURRENT estimate. This is
        # necessary because both the endpoint and the Jacobian change with q.
        position = forward_kinematics(q)[6, :3, 3].copy()
        error = target - position
        error_norm = float(np.linalg.norm(error))
        history.append(error_norm)

        if error_norm <= tolerance:
            reason = "Position tolerance reached."
            break
        if iteration == max_iterations:
            reason = "Maximum iteration count reached without convergence."
            break

        J = position_jacobian(q)

        # NumPy supplies only BASIC linear algebra here, not a robot IK
        # solver. pinv computes the Moore-Penrose pseudoinverse using SVD.
        # It avoids explicitly inverting J @ J.T, which fails at rank loss.
        # Singular values <= 1e-10 times the largest are discarded. Near
        # rank loss the remaining correction can still be large, so we also
        # bound its norm. No damped inverse is substituted for J's pinv.
        delta_q = np.linalg.pinv(J, rcond=1e-10) @ error

        # Preserve the correction direction while limiting its magnitude.
        # This cap alone cannot guarantee error reduction in nonlinear FK.
        step_norm = float(np.linalg.norm(delta_q))
        if step_norm > max_joint_step:
            delta_q *= max_joint_step / step_norm

        # Backtracking supplies alpha: try the full correction first, then
        # halve it until the ACTUAL nonlinear position error decreases.
        # Trial states are numerical candidates, not executed robot motion.
        step_size = 1.0
        accepted = False
        for _ in range(16):
            trial_q = q + step_size * delta_q
            trial_position = forward_kinematics(trial_q)[6, :3, 3]
            trial_error = np.linalg.norm(target - trial_position)
            if trial_error < error_norm:
                q = trial_q
                accepted = True
                break
            step_size *= 0.5

        if not accepted:
            reason = "No decreasing step found; try a different initial guess."
            break

    # The last measured state and history entry always refer to the same q.
    # In particular, failure does not get silently labeled as a solution.
    return IKResult(
        q=q.copy(),
        position=position,
        converged=(error_norm <= tolerance),
        iterations=iteration,
        error_norm=error_norm,
        error_history=np.asarray(history),
        reason=reason,
    )


def main() -> None:
    """Move the endpoint 3 cm in x, 2 cm in y, and 4 cm in z numerically."""
    np.set_printoptions(precision=8, suppress=True)
    q_seed = np.deg2rad([0.0, -60.0, 90.0, -30.0, 90.0, 0.0])
    initial_position = forward_kinematics(q_seed)[6, :3, 3]
    target = initial_position + np.array([0.03, 0.02, 0.04])
    result = inverse_kinematics_position(target, q_seed)

    print("Initial endpoint position [m]:", initial_position)
    print("Desired endpoint position [m]:", target)
    print("\nAccepted-iteration error history:")
    for iteration, error_norm in enumerate(result.error_history):
        print(f"  Iteration {iteration:3d}: {error_norm:.10e} m")
    print("\nConverged:", result.converged)
    print("Termination:", result.reason)
    print("Final joint coordinates [degrees]:", np.rad2deg(result.q))
    print("Final endpoint position [m]:", result.position)
    print("Final error norm [m]:", result.error_norm)
    print("Accepted updates:", result.iterations)

    # Recompute FK from the returned angles to verify the result's endpoint.
    # This checks the IK/FK round trip in our nominal model, not MuJoCo.
    if result.converged:
        verified = forward_kinematics(result.q)[6, :3, 3]
        print("FK verification error [m]:", np.linalg.norm(target - verified))
    else:
        raise SystemExit("IK did not converge; inspect the termination reason.")


if __name__ == "__main__":
    main()
