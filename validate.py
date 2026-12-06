"""Verify our model calculations against independent MuJoCo references.

    python validate.py
    python validate.py --with-results

Engine distance and bias-force routines appear ONLY in this verification
script. The controllers do not call them. Geometry gradients are also checked
with finite differences, which detect cross-product and frame-index mistakes.
"""

import argparse, json
import mujoco
import numpy as np
from simulate import ROOT, load_model
from geometry import RobotGeometry
from kinematics import frames, endpoint


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--with-results", action="store_true")
    args = parser.parse_args()
    scenario = json.loads((ROOT / "scenario.json").read_text())
    m, obstacle = load_model(scenario)
    d = mujoco.MjData(m)
    geometry = RobotGeometry(m)
    site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "attachment_site")
    center = np.array(scenario["obstacle_center"])
    radius = scenario["obstacle_radius"]
    # Fixed seed makes every fresh installation check the same 30 joint states.
    rng = np.random.default_rng(70)
    maxima = dict(
        endpoint_position_m=0.0,
        endpoint_rotation=0.0,
        body_position_m=0.0,
        capsule_clearance_m=0.0,
        gravity_torque_Nm=0.0,
        jacobian_finite_difference_m_rad=0.0,
        clearance_gradient_m_rad=0.0,
    )
    for sample, q in enumerate(rng.uniform(-2.0, 2.0, (30, 6))):
        d.qpos[:] = q
        # At zero speed the engine bias term below contains gravity only;
        # velocity-dependent Coriolis/centrifugal terms vanish.
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        T, B = geometry.body_transforms(q)
        maxima["endpoint_position_m"] = max(
            maxima["endpoint_position_m"],
            float(np.max(np.abs(T[-1, :3, 3] - d.site_xpos[site]))),
        )
        maxima["endpoint_rotation"] = max(
            maxima["endpoint_rotation"],
            float(np.max(np.abs(T[-1, :3, :3] - d.site_xmat[site].reshape(3, 3)))),
        )
        for i, bid in enumerate(geometry.body_ids):
            maxima["body_position_m"] = max(
                maxima["body_position_m"],
                float(np.max(np.abs(B[i, :3, 3] - d.xpos[bid]))),
            )
        margins, grad, capsules = geometry.clearance(q, center, radius)
        for i, cap in enumerate(capsules):
            # This engine query independently checks the capsule geometry;
            # it is never used to produce an avoidance command.
            dist = mujoco.mj_geomDistance(m, d, cap[4], obstacle, 10.0, None)
            maxima["capsule_clearance_m"] = max(
                maxima["capsule_clearance_m"], abs(float(dist) - margins[i])
            )
        maxima["gravity_torque_Nm"] = max(
            maxima["gravity_torque_Nm"],
            float(np.max(np.abs(geometry.gravity_compensation(q) - d.qfrc_bias))),
        )
        if sample < 10:
            # Central finite differences are independent of our analytic
            # cross-product formulas. h is a perturbation in joint radians.
            J = endpoint(q)[1]
            h = 1e-6
            for j in range(6):
                plus = q.copy()
                minus = q.copy()
                plus[j] += h
                minus[j] -= h
                J_fd = (endpoint(plus)[0] - endpoint(minus)[0]) / (2 * h)
                grad_fd = (
                    geometry.clearance(plus, center, radius, False)[0]
                    - geometry.clearance(minus, center, radius, False)[0]
                ) / (2 * h)
                maxima["jacobian_finite_difference_m_rad"] = max(
                    maxima["jacobian_finite_difference_m_rad"],
                    float(np.max(np.abs(J_fd - J[:, j]))),
                )
                maxima["clearance_gradient_m_rad"] = max(
                    maxima["clearance_gradient_m_rad"],
                    float(np.max(np.abs(grad_fd - grad[:, j]))),
                )
    for name, error in maxima.items():
        # Derivative checks tolerate finite-difference roundoff; direct
        # algebraic frame/shape comparisons use a tighter absolute tolerance.
        tolerance = 1e-7 if "gradient" in name or "finite_difference" in name else 1e-10
        assert error < tolerance, (name, error)

    report = {
        "random_configurations": 30,
        "maximum_absolute_discrepancies": maxima,
        "controller_uses_engine_inverse_dynamics_or_jacobians": False,
    }
    if args.with_results:
        metrics = {
            mode: json.loads((ROOT / f"results/{mode}_metrics.json").read_text())
            for mode in ["baseline", "avoidance", "baseline_free"]
        }
        # These are scenario-specific regression criteria, not a theorem of
        # global avoidance. The physical obstruction must genuinely contact.
        assert metrics["baseline"]["obstacle_contact_physics_steps"] > 0
        assert metrics["baseline"]["max_tracking_error_mm"] > 50
        assert metrics["baseline_free"]["max_tracking_error_mm"] < 1
        assert metrics["avoidance"]["obstacle_contact_physics_steps"] == 0
        # A tight-passage scenario declares its positive clearance criterion
        # explicitly; the original demonstration used a 10 mm criterion.
        required_clearance = scenario.get("minimum_test_clearance_mm", 10.0)
        assert required_clearance > 0
        assert metrics["avoidance"]["minimum_clearance_mm"] > required_clearance
        assert metrics["avoidance"]["max_tracking_error_mm"] < 1
        assert metrics["avoidance"]["minimum_joint_limit_margin_rad"] > 0
        assert metrics["avoidance"]["torque_saturated_physics_steps"] == 0
        report["physics_regression"] = "PASSED for the fixed included scenario"
        report["required_minimum_clearance_mm"] = required_clearance
    output = ROOT / "results"
    output.mkdir(exist_ok=True)
    (output / "validation_report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
