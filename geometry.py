"""Physical link capsules, their gradients, and gravity from our own FK.

MuJoCo is used here ONLY to read static model constants and names. No
MuJoCo Jacobian, IK, mass-matrix, inverse-dynamics, or bias-force routine is
used by the controller. Body-frame constants are related to DH frames once
using the model's zero-angle local transforms, calculated with NumPy.
"""

import numpy as np
from kinematics import frames, point_jacobian, quat_rotation

BODY_NAMES = [
    "shoulder_link",
    "upper_arm_link",
    "forearm_link",
    "wrist_1_link",
    "wrist_2_link",
    "wrist_3_link",
]


class RobotGeometry:
    def __init__(self, model):
        """Read static shapes, inertias, and body names once at startup.

        model is MuJoCo's compiled scene. No engine-computed configuration-
        dependent kinematics are read here: changing poses are computed by
        body_transforms() from our own DH chain for every input q.
        """
        import mujoco

        self.body_ids = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in BODY_NAMES
        ]
        # Depth is the count of upstream joints that affect this rigid body.
        self.depth = {bid: i + 1 for i, bid in enumerate(self.body_ids)}
        # At q=0 all joint rotations are identity. Recurse through static
        # body offsets without asking the engine to compute kinematics.
        zero = [np.eye(4)]
        for i in range(1, model.nbody):
            local = np.eye(4)
            local[:3, :3] = quat_rotation(model.body_quat[i])
            local[:3, 3] = model.body_pos[i]
            # Parent-first body ordering lets us compose the static tree.
            zero.append(zero[model.body_parentid[i]] @ local)
        dh_zero = frames(np.zeros(6))
        self.offsets = []
        self.masses = []
        self.com_local = []
        for i, bid in enumerate(self.body_ids):
            # A rigid body and its associated post-joint DH frame differ by
            # a CONSTANT transform, even when their origins do not coincide.
            # Solve T_DH * offset = T_body without forming an explicit inverse.
            self.offsets.append(np.linalg.solve(dh_zero[i + 1], zero[bid]))
            self.masses.append(float(model.body_mass[bid]))
            self.com_local.append(model.body_ipos[bid].copy())
        self.capsules = []
        for gid in range(model.ngeom):
            bid = int(model.geom_bodyid[gid])
            # Group 3 is physical collision geometry; visual meshes are not
            # suitable for the capsule distance equations used below.
            if bid not in self.depth or model.geom_group[gid] != 3:
                continue
            if int(model.geom_type[gid]) != int(mujoco.mjtGeom.mjGEOM_CAPSULE):
                raise ValueError("All robot collision geoms must be capsules.")
            radius, half_length = model.geom_size[gid, :2]
            # Capsules extend along their local z axis. Store centerline
            # endpoints a,b in BODY coordinates, not in world coordinates.
            axis = quat_rotation(model.geom_quat[gid])[:, 2]
            center = model.geom_pos[gid]
            self.capsules.append(
                dict(
                    gid=gid,
                    depth=self.depth[bid],
                    a=center - half_length * axis,
                    b=center + half_length * axis,
                    radius=float(radius),
                    body_name=BODY_NAMES[self.depth[bid] - 1],
                )
            )

    def body_transforms(self, q):
        """Return DH transforms (7,4,4) and body transforms (6,4,4)."""
        T = frames(q)
        # The frame offset is constant; only T[i+1] changes with q.
        return T, np.array([T[i + 1] @ self.offsets[i] for i in range(6)])

    def capsules_world(self, q):
        """All capsule centerline endpoints and radii in world coordinates."""
        T, bodies = self.body_transforms(q)
        output = []
        for cap in self.capsules:
            B = bodies[cap["depth"] - 1]
            # World point = rotation * local point + translated body origin.
            a = B[:3, :3] @ cap["a"] + B[:3, 3]
            b = B[:3, :3] @ cap["b"] + B[:3, 3]
            output.append((a, b, cap["radius"], cap["depth"], cap["gid"]))
        return T, output

    def clearance(self, q, center, radius, gradients=True):
        """Compute every capsule-sphere margin and its joint gradient.

        For an interior closest point, the derivative of its segment
        parameter is tangential and perpendicular to the distance normal;
        it therefore drops out. The body point Jacobian gives the distance
        derivative. Endpoint clamps use the corresponding endpoint Jacobian.
        """
        T, capsules = self.capsules_world(q)
        distances = []
        grads = []
        center = np.asarray(center)
        for a, b, r, depth, gid in capsules:
            segment = b - a
            denom = float(segment @ segment)
            # Project c onto the infinite centerline, then clamp to the
            # finite segment. A zero-length capsule is treated as a sphere.
            t = np.clip((center - a) @ segment / denom, 0, 1) if denom > 0 else 0.0
            point = a + t * segment
            offset = point - center
            length = float(np.linalg.norm(offset))
            # Subtract BOTH surface radii. Positive: separated; zero:
            # touching; negative: overlapping/compliant contact penetration.
            distances.append(length - r - radius)
            if gradients:
                # Normal points from the obstacle toward the link. Therefore
                # positive gradient ascent locally increases separation.
                normal = offset / max(length, 1e-12)
                # (1,3) normal times (3,6) point Jacobian gives a (6,)
                # gradient [m/rad]. Downstream joints contribute zero.
                grads.append(normal @ point_jacobian(T, point, depth))
        return np.array(distances), np.array(grads), capsules

    def gravity_compensation(self, q, gravity=np.array([0.0, 0.0, -9.81])):
        """Negative generalized gravity force, summed from body COM Jacobians.

        A virtual displacement dq moves each COM by J_com*dq. Gravitational
        virtual work is (m*g)^T*J_com*dq; its negative is the holding torque.
        This implements gravity compensation without engine inverse dynamics.
        """
        T, bodies = self.body_transforms(q)
        torque = np.zeros(6)
        for i, (B, mass, local) in enumerate(zip(bodies, self.masses, self.com_local)):
            # Transform each body's center of mass into world axes [m].
            com = B[:3, :3] @ local + B[:3, 3]
            # J_com.T maps a Cartesian force [N] to generalized torque [N m].
            # The minus sign opposes gravitational loading instead of adding it.
            torque -= point_jacobian(T, com, i + 1).T @ (mass * gravity)
        return torque
