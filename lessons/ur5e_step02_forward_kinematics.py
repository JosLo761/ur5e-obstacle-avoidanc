"""Step 2: Accumulate the six nominal UR5e standard-DH transformations.

Keep this file beside ur5e_step01_dh.py, then run in the Python environment:
    python ur5e_step02_forward_kinematics.py

Dependency: NumPy and the dh_transform function developed in Step 1.
All distances are in meters and all function inputs are in radians.

The result contains T_00 through T_06. T_0i maps points in frame i to the
DH base frame. The controlled point is the frame-6 origin, with no added
tool offset. This module calculates geometry; it does not solve IK yet.

Nominal standard-DH geometry source:
https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/

The DH base, frame-6 orientation, angle conventions, and any tool transform
must be reconciled with the chosen MuJoCo model before simulation use.
"""

import numpy as np

from ur5e_step01_dh import dh_transform

# One entry per joint, in the order q1 through q6. The negative a values
# describe DH-frame directions; their absolute values are physical lengths.
UR5E_A = (0.0, -0.425, -0.3922, 0.0, 0.0, 0.0)
UR5E_D = (0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996)
UR5E_ALPHA = (np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0)


def forward_kinematics(q: np.ndarray) -> np.ndarray:
    """Return all seven accumulated transforms, including the base identity.

    Parameters
    ----------
    q : array-like, shape (6,)
        Six finite revolute joint coordinates, in radians, in the nominal
        standard-DH convention. These angles need not match a simulator's
        joint conventions until the frame mapping has been verified.

    Returns
    -------
    numpy.ndarray, shape (7, 4, 4)
        transforms[i] is T_0i, for i=0,...,6. In particular:
            transforms[0]          is the base identity matrix.
            transforms[6, :3, 3]   is the frame-6 origin in the base.
            transforms[i, :3, 3]   is origin o_i in the base.
            transforms[i, :3, 2]   is axis z_i in the base.

        Joint i+1 rotates about z_i through o_i, for i=0,...,5.
        The DH-frame origins are kinematic reference points, not necessarily
        the physical centers of the robot's visible joint housings.
    """
    # Validate the vector shape and finite entries. Values must already be
    # in radians; the demonstration below converts degrees explicitly.
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        raise ValueError("q must contain exactly six finite angles in radians.")

    # T_00 is identity because the base is expressed relative to itself.
    T = np.eye(4)
    transforms = [T.copy()]

    for i in range(6):
        # Python index i=0 corresponds to physical joint 1. A is the
        # relative transform T_(i,i+1), expressed in the current parent.
        A = dh_transform(q[i], UR5E_D[i], UR5E_A[i], UR5E_ALPHA[i])

        # Matrix multiplication follows the chain in order:
        # T_(0,i+1) = T_(0,i) @ T_(i,i+1).
        # The @ operator is a matrix product; * is elementwise in NumPy.
        T = T @ A

        # Store a separate snapshot for each frame. The intermediate
        # transforms will later supply every joint axis for the Jacobian.
        transforms.append(T.copy())

    return np.stack(transforms)


def main() -> None:
    """Display a nonzero configuration and the geometry needed by the Jacobian."""
    np.set_printoptions(precision=6, suppress=True)

    # This is an illustrative DH configuration, not a checked collision-free
    # initial pose. Convert the readable degree values to radians once.
    q_degrees = np.array([0.0, -60.0, 90.0, -30.0, 90.0, 0.0])
    q = np.deg2rad(q_degrees)
    transforms = forward_kinematics(q)

    print("Joint coordinates [degrees]:", q_degrees)
    print("\nFrame-6 transformation in the DH base:")
    print(transforms[6])
    print("\nFrame-6 origin in the DH base [m]:")
    print(transforms[6, :3, 3])

    # A revolute joint uses the preceding DH frame: joint 1 uses frame 0,
    # joint 2 uses frame 1, and joint 6 uses frame 5. Keep that indexing
    # explicit to avoid the common off-by-one error in a geometric Jacobian.
    print("\nJoint axes expressed in the DH base:")
    for i in range(6):
        origin = transforms[i, :3, 3]
        axis = transforms[i, :3, 2]
        print(f"Joint {i + 1}: point = {origin}, direction = {axis}")


if __name__ == "__main__":
    # Importing this module exposes the calculation without running a demo.
    main()
