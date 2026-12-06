"""Step 3: Calculate and verify the UR5e position Jacobian from scratch.

Keep Steps 1, 2, and 3 in the same directory, activate the Python environment,
and run:
    python ur5e_step03_jacobian.py

Dependencies: NumPy and the forward_kinematics function from Step 2.
All vectors are expressed in the nominal standard-DH base frame. The endpoint
is the frame-6 origin; no tool offset or orientation task is included.

The Jacobian satisfies:
    endpoint_velocity = J @ joint_velocity
    small_endpoint_displacement approximately equals J @ small_joint_change

The controller will use the geometric cross-product construction. Central
finite differences are included only as an independent differentiation check.
This check verifies consistency with our FK, not alignment with MuJoCo.
"""

import numpy as np

from ur5e_step02_forward_kinematics import forward_kinematics


def position_jacobian(q: np.ndarray) -> np.ndarray:
    """Return the 3 x 6 geometric position Jacobian at joint coordinates q.

    q contains six angles in radians. The output has units of meters/radian,
    so multiplying it by joint velocities in radians/second gives endpoint
    velocity in meters/second. FK performs the input validation.

    Standard DH joint i rotates about z_(i-1), through o_(i-1). Thus column i
    is z_(i-1) cross (p - o_(i-1)). Python index 0 denotes physical joint 1.
    """
    # Reuse every accumulated transformation instead of re-deriving lengthy
    # trigonometric expressions. The last translation is the endpoint p.
    transforms = forward_kinematics(q)
    p = transforms[6, :3, 3]

    # Three Cartesian components form the rows; six joint contributions
    # form the columns. Each column is assigned in the loop below.
    J = np.zeros((3, 6))
    for i in range(6):
        # transforms[i] is the PRECEDING DH frame for physical joint i+1.
        # Its third rotation column and last column are already in the base.
        axis = transforms[i, :3, 2]
        origin = transforms[i, :3, 3]

        # A positive rotation moves the endpoint tangentially, according to
        # the right-hand rule. Reversing the cross product reverses the sign.
        J[:, i] = np.cross(axis, p - origin)

    return J


def finite_difference_position_jacobian(
    q: np.ndarray, epsilon: float = 1e-6
) -> np.ndarray:
    """Check each partial derivative with a symmetric angular perturbation.

    Column i is estimated by [p(q+epsilon*e_i)-p(q-epsilon*e_i)]/(2*epsilon).
    Only joint i changes in each pair of FK evaluations. epsilon is in
    radians; too large a value introduces approximation error, while too
    small a value amplifies floating-point cancellation.

    This numerical check is not the Jacobian used by the controller and
    does not constitute validation against a separate physical robot model.
    """
    q = np.asarray(q, dtype=float)
    forward_kinematics(q)  # Validate the six finite input coordinates.
    if not np.isfinite(epsilon) or epsilon <= 0:
        raise ValueError("epsilon must be a positive finite angle in radians.")

    J_fd = np.zeros((3, 6))
    for i in range(6):
        # Copies ensure that testing one joint does not modify q or change
        # another joint's coordinate in the next finite-difference column.
        q_plus = q.copy()
        q_minus = q.copy()
        q_plus[i] += epsilon
        q_minus[i] -= epsilon
        p_plus = forward_kinematics(q_plus)[6, :3, 3]
        p_minus = forward_kinematics(q_minus)[6, :3, 3]
        J_fd[:, i] = (p_plus - p_minus) / (2 * epsilon)

    return J_fd


def main() -> None:
    """Print the Jacobian, verify its derivatives, and predict a small motion."""
    np.set_printoptions(precision=8, suppress=True)
    q = np.deg2rad([0.0, -60.0, 90.0, -30.0, 90.0, 0.0])
    J = position_jacobian(q)
    J_fd = finite_difference_position_jacobian(q)
    print("Geometric position Jacobian [m/rad]:")
    print(J)
    print("\nCentral finite-difference position Jacobian [m/rad]:")
    print(J_fd)
    print("\nMaximum derivative discrepancy [m/rad]:", np.max(np.abs(J - J_fd)))

    # Fail visibly if indexing, axis directions, or cross-product signs do
    # not agree with the FK derivatives. The tolerance allows roundoff in
    # finite differences; it is not a robot tracking-error specification.
    np.testing.assert_allclose(J, J_fd, atol=1e-8, rtol=1e-7)
    print("Derivative check: PASSED")

    # The endpoint lies on joint 6's axis, so that joint changes orientation
    # without translating this point. A non-axial tool offset changes this.
    print("\nColumn 6 (expected approximately zero):", J[:, 5])

    # Predict a small motion, then compare with the actual FK difference.
    # The mismatch is expected because the Jacobian is a local linear model.
    delta_q = np.array([0.001, -0.0005, 0.0007, 0.0, 0.0, 0.0])
    predicted = J @ delta_q
    measured = (
        forward_kinematics(q + delta_q)[6, :3, 3] - forward_kinematics(q)[6, :3, 3]
    )
    print("\nJoint change [rad]:", delta_q)
    print("Predicted endpoint displacement [m]:", predicted)
    print("FK endpoint displacement [m]:", measured)
    print("Linearization error norm [m]:", np.linalg.norm(measured - predicted))


if __name__ == "__main__":
    main()
