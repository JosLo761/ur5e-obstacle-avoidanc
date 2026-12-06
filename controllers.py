"""Position tracking and null-space avoidance, written using only NumPy.

Read in this order: reference() -> command() -> motor_torque(). The outer
controller computes joint VELOCITIES; the inner feedback loop turns those
velocities into TORQUES executed by MuJoCo. All angles are radians, positions
are meters, time is seconds, and torques are N m. See CODE_WALKTHROUGH.md.
"""

import numpy as np
from kinematics import endpoint

# Six entries, one per joint. These are simulation design choices, not gains
# identified from a physical UR5e. Multiplying rad/s by N m s/rad gives N m.
VELOCITY_GAIN = np.array([160.0, 160.0, 120.0, 35.0, 30.0, 25.0])
TORQUE_LIMIT = np.array([150.0, 150.0, 150.0, 28.0, 28.0, 28.0])


def reference(t, a, b, duration):
    """Return desired position (3,) [m] and velocity (3,) [m/s].

    The geometric path is the segment A--B. Its progress uses a quintic
    polynomial, giving zero velocity AND acceleration at both endpoints.
    Clipping normalized time makes the endpoint hold after the motion ends.
    """
    s = np.clip(t / duration, 0.0, 1.0)  # Dimensionless progress in [0, 1].
    blend = 10 * s**3 - 15 * s**4 + 6 * s**5
    # Chain rule: d(blend)/dt = d(blend)/ds * (1/duration).
    rate = (30 * s**2 - 60 * s**3 + 30 * s**4) / duration
    return a + blend * (b - a), rate * (b - a)


def command(
    q,
    p_desired,
    v_desired,
    geometry,
    center,
    radius,
    avoid=False,
    kp=8.0,
    activation=0.16,
    avoid_gain=30.0,
    max_null_speed=1.0,
):
    """Return commanded joint velocity (6,) [rad/s] and diagnostics.

    Inputs q, p_desired, v_desired have shapes (6,), (3,), (3,).
    Scenario files explicitly supply avoid_gain=15; the default here is
    retained for compatibility with the earlier derivation lessons.

    Only POSITION is controlled. Free orientation leaves posture freedom
    that the avoidance term can use. This local reactive method is not a
    global planner and does not guarantee safety for arbitrary obstacles.
    """
    p, J = endpoint(q)  # Our FK: p is (3,); position Jacobian J is (3,6).
    # NumPy's SVD-based pseudoinverse is general linear algebra, not an IK
    # solver. The relative cutoff avoids dividing by numerically zero values.
    pinv = np.linalg.pinv(J, rcond=1e-10)  # Shape (6,3).
    # Feedforward v_desired follows the moving target. Proportional position
    # feedback kp*e reduces error e=p_desired-p. Under ideal execution with
    # full-row-rank J and no limits: e_dot = -kp*e.
    base = pinv @ (v_desired + kp * (p_desired - p))

    # One distance per collision capsule; gradients is (n_capsules,6).
    # Gradient row i tells how joint motion changes capsule i's clearance.
    distances, gradients, _ = geometry.clearance(q, center, radius)
    extra = np.zeros(6)  # Exactly zero for the basic controller.
    if avoid:
        # A link farther than activation contributes zero. A nearby link
        # contributes more as its clearance shortfall becomes larger.
        weights = np.maximum(0.0, (activation - distances) / activation)
        # weights[:,None] changes (n,) to (n,1) for row-wise broadcasting.
        # Sum rows to combine all modeled links, rather than just the tip.
        ascent = avoid_gain * np.sum(weights[:, None] * gradients, axis=0)
        # N is (6,6). J*N=0 (up to roundoff) for this pseudoinverse, so N*w
        # requests a posture change without adding endpoint velocity.
        projector = np.eye(6) - pinv @ J
        extra = projector @ ascent
        # Uniformly shrinking this vector preserves its null-space direction.
        # Clipping its individual components would generally destroy J*extra=0.
        norm = np.linalg.norm(extra)
        if norm > max_null_speed:
            extra *= max_null_speed / norm

    velocity = base + extra
    # Both controllers have the SAME 1.2 rad/s per-joint command limit.
    # A common scale retains direction but can reduce the primary task speed.
    # Log that reduction instead of assuming exact tracking when saturated.
    scale = min(1.0, 1.2 / max(np.max(np.abs(velocity)), 1e-12))
    velocity *= scale
    return velocity, dict(
        clearance=float(distances.min()),
        speed_scale=scale,
        # This residual is evaluated before total-speed scaling and measures
        # the EXTRA term's leakage into the Cartesian position task [m/s].
        null_residual=float(np.linalg.norm(J @ extra)),
        # Smallest singular value diagnoses near-singular position Jacobians.
        sigma_min=float(np.linalg.svd(J, compute_uv=False)[-1]),
    )


def motor_torque(q, qvel, velocity, geometry):
    """Return six bounded motor torques [N m] for physical integration.

    qvel is the measured joint speed, and velocity is its desired value.
    This is proportional VELOCITY feedback plus custom gravity compensation,
    not a hidden position servo. Both comparison cases use this same layer.
    """
    requested = VELOCITY_GAIN * (velocity - qvel) + geometry.gravity_compensation(q)
    # Hardware-like actuator bounds are enforced before sending to the engine.
    # Geometry computes gravity with our own COM point Jacobians; this function
    # never calls MuJoCo inverse dynamics or its bias-force calculation.
    return np.clip(requested, -TORQUE_LIMIT, TORQUE_LIMIT)
