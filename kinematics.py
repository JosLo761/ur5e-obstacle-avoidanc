"""Nominal UR5e forward kinematics and geometric Jacobians using NumPy.

Frame convention: standard DH, with T_0i mapping coordinates in frame i into
world/base coordinates. Positions are meters and angles are radians. The
controlled point is the frame-6/flange origin; no tool offset is added.
"""

import numpy as np

# Standard-DH parameters in joint order. A and D are lengths [m]; ALPHA is
# twist [rad]. Geometry alignment with the simulator is in build_model.py.
A = np.array([0.0, -0.425, -0.3922, 0.0, 0.0, 0.0])
D = np.array([0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996])
ALPHA = np.array([np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0])


def dh(theta, d, a, alpha):
    """Build the (4,4) standard-DH transform Rz*Tz*Tx*Rx explicitly."""
    c, s, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    # Upper-left (3,3): rotation; last column[:3]: translated origin.
    # The homogeneous bottom row makes rotations/translations composable.
    return np.array(
        [
            [c, -s * ca, s * sa, a * c],
            [s, c * ca, -c * sa, a * s],
            [0, sa, ca, d],
            [0, 0, 0, 1.0],
        ]
    )


def frames(q):
    """Return T_00 ... T_06 as an array of shape (7,4,4)."""
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        raise ValueError("q must contain six finite angles in radians.")
    out = np.empty((7, 4, 4))
    out[0] = np.eye(4)  # Base relative to itself is the identity transform.
    for i in range(6):
        # Left multiplication accumulates each joint transform in world axes.
        out[i + 1] = out[i] @ dh(q[i], D[i], A[i], ALPHA[i])
    return out


def point_jacobian(transforms, point, joints=6):
    """Return a (3,6) translational Jacobian for a body-attached world point.

    Revolute joint j rotates about z_(j-1), through o_(j-1). Its column is
    z_(j-1) cross (point-o_(j-1)). Only upstream joints move a given body:
    joints=3, for example, leaves the last three columns exactly zero.
    """
    J = np.zeros((3, 6))
    # Column 2 of T_0i's rotation is z_i in world axes; column 3 is o_i.
    # np.cross operates row-wise on (joints,3); transpose gives (3,joints).
    J[:, :joints] = np.cross(
        transforms[:joints, :3, 2], np.asarray(point) - transforms[:joints, :3, 3]
    ).T
    return J


def endpoint(q):
    """Return flange position (3,) and position Jacobian (3,6)."""
    T = frames(q)
    # The sixth axis goes through this flange origin. Its translational
    # Jacobian column is therefore zero; orientation remains unconstrained.
    return T[-1, :3, 3], point_jacobian(T, T[-1, :3, 3])


def quat_rotation(quaternion):
    """Convert a static MJCF quaternion [w,x,y,z] to a (3,3) rotation."""
    # MJCF uses scalar FIRST. Normalization guards against small input drift.
    w, x, y, z = np.asarray(quaternion) / np.linalg.norm(quaternion)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
