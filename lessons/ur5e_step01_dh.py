"""Step 1: Build a standard Denavit-Hartenberg transformation with NumPy.

Run inside the project's Python environment:
    python ur5e_step01_dh.py

Dependency:
    numpy

Convention:
    A_i = Rz(theta_i) @ Tz(d_i) @ Tx(a_i) @ Rx(alpha_i)
    A_i maps coordinates from frame i into frame i-1, using column vectors.
    Angles are in radians; distances are in meters.

This step implements one relative transformation, not the full robot or IK.
The examples use the nominal UR5e standard-DH parameters published at:
https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/

DH frames must later be aligned with the selected MuJoCo model's frames.
"""

import numpy as np


def dh_transform(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """Return the 4 x 4 standard-DH transform from a child to its parent.

    Parameters
    ----------
    theta : float
        Rotation about the parent's z-axis, in radians. For a revolute
        joint this is the joint coordinate, including any defined offset.
    d : float
        Translation along that z-axis, in meters.
    a : float
        Translation along the x-axis after the theta rotation, in meters.
        A negative value specifies direction, not a negative physical length.
    alpha : float
        Fixed rotation about that x-axis, in radians. This describes the
        relative direction of successive joint axes, not an IK step size.

    Returns
    -------
    numpy.ndarray
        Homogeneous matrix A. A[:3, :3] contains the child's orientation
        expressed in the parent frame; A[:3, 3] contains its origin there.
        A maps a homogeneous point as point_parent = A @ point_child.
        These quantities are expressed in the base only after accumulation.
    """
    # Evaluate the four trigonometric terms once for this joint.
    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)

    # This is the expanded product Rz(theta) @ Tz(d) @ Tx(a) @ Rx(alpha).
    # The first three columns describe orientation. The last column gives
    # translation; the final row makes rotation and translation composable.
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def main() -> None:
    """Print three small examples that can be checked against the derivation."""
    # Formatting changes only the displayed numbers, not the calculations.
    np.set_printoptions(precision=6, suppress=True)

    # Joint 1: the origin is 0.1625 m above the base. The fixed pi/2 twist
    # makes the next joint axis horizontal. At theta=0 it points along -y.
    A1 = dh_transform(theta=0.0, d=0.1625, a=0.0, alpha=np.pi / 2)
    print("Joint 1 transform at q1 = 0 degrees:")
    print(A1)
    print("Frame 1 origin in the base [m]:", A1[:3, 3])
    print("Joint 2 axis direction in the base:", A1[:3, 2])

    # Joint 2: at zero angle the relative origin lies on the negative x-axis
    # of frame 1. This relative matrix alone is not expressed in the base.
    A2 = dh_transform(theta=0.0, d=0.0, a=-0.425, alpha=0.0)
    print("\nJoint 2 relative transform at q2 = 0 degrees:")
    print(A2)

    # Multiplication accumulates the two relative transformations. The
    # translation of A2 is rotated into the base before being added to A1.
    T02 = A1 @ A2
    print("\nAccumulated base-to-frame-2 transform at q1 = q2 = 0:")
    print(T02)
    print("Frame 2 origin in the base [m]:", T02[:3, 3])


if __name__ == "__main__":
    # Importing this module makes dh_transform available without printing
    # examples. Running the file directly executes the demonstration.
    main()
