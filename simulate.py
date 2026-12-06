"""Run the two controllers in actual MuJoCo dynamics, with active contacts.

Examples:
    python simulate.py --mode both
    python simulate.py --mode avoidance --viewer

Our code computes FK, Jacobians, clearance gradients, and gravity torques.
MuJoCo supplies physical integration and contact forces. The renderer later
replays these recorded PHYSICS states; it does not invent kinematic motion.
"""

import argparse
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET
import copy

import mujoco
import numpy as np

from controllers import command, motor_torque, TORQUE_LIMIT
from geometry import RobotGeometry
from kinematics import endpoint
from controllers import reference

ROOT = Path(__file__).resolve().parent


def load_model(scenario):
    """Return a compiled physical model and the obstacle geometry index.

    Every file path starts at this module's directory, so the professor can
    launch from another working directory or extract into a folder with spaces.
    """
    # Place a STATIC world obstacle BEFORE compilation. Editing geom_pos
    # afterward would leave the compiled static broad-phase bounding tree
    # at its old location and could silently suppress physical contacts.
    tree = ET.parse(ROOT / "models/scene.xml")
    root = tree.getroot()
    root.find("compiler").set("meshdir", str(ROOT / "models/ur5e/assets"))
    geom = root.find(".//geom[@name='obstacle']")
    geom.set("pos", " ".join(str(x) for x in scenario["obstacle_center"]))
    geom.set("size", str(scenario["obstacle_radius"]))
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    obstacle = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "obstacle")
    return model, obstacle


def run_case(scenario, mode, viewer=False, physics_timestep=None):
    """Simulate both the outer velocity controller and explicit motor torques.

    Physics timestep is 1 ms, Cartesian control interval is 2 ms. Torque
    feedback is evaluated on every physical step. Contact is enabled for
    BOTH cases, so baseline collision physically affects the tracking.
    """
    model, obstacle = load_model(scenario)
    if physics_timestep is not None:
        if physics_timestep <= 0:
            raise ValueError("physics_timestep must be positive.")
        model.opt.timestep = float(physics_timestep)
    # Keep the OUTER controller at 2 ms when refining only the physics step.
    control_stride = round(0.002 / model.opt.timestep)
    if control_stride < 1 or abs(control_stride * model.opt.timestep - 0.002) > 1e-12:
        raise ValueError("The physics step must divide the 2 ms control interval.")
    data = mujoco.MjData(model)
    robot = RobotGeometry(model)
    data.qpos[:] = scenario["q_initial"]
    # Populate initial body poses and collision information before the first
    # command. This call does not advance simulation time.
    mujoco.mj_forward(model, data)
    a = np.array(scenario["point_a"])
    b = np.array(scenario["point_b"])
    center = np.array(scenario["obstacle_center"])
    radius = scenario["obstacle_radius"]
    total = scenario["move_duration"] + scenario["hold_duration"]
    steps = round(total / model.opt.timestep)
    records = {
        k: []
        for k in [
            "time",
            "q",
            "qvel",
            "desired",
            "actual",
            "velocity",
            "torque",
            "clearance",
            "contacts",
            "null_residual",
            "speed_scale",
            "sigma_min",
        ]
    }
    # This command is held between outer-controller updates. Torque feedback
    # below still uses fresh measured qvel on EVERY 1 ms physics step.
    velocity = np.zeros(6)
    contact_steps = 0
    maximum_contacts = 0
    torque_saturated_steps = 0
    self_contact_steps = 0
    floor_contact_steps = 0
    robot_geoms = {cap["gid"] for cap in robot.capsules}
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    passive = None
    if viewer:
        import mujoco.viewer as viewer_module

        passive = viewer_module.launch_passive(model, data)
        passive.cam.lookat[:] = [-0.3, 0, 0.35]
        passive.cam.distance = 1.55
        passive.cam.azimuth = 75
        passive.cam.elevation = -22

    try:
        for k in range(steps + 1):
            start = time.perf_counter()
            contacts = sum(
                obstacle in (int(c.geom1), int(c.geom2)) for c in data.contact
            )
            self_contact_steps += int(
                any(
                    int(c.geom1) in robot_geoms and int(c.geom2) in robot_geoms
                    for c in data.contact
                )
            )
            floor_contact_steps += int(
                any(floor in (int(c.geom1), int(c.geom2)) for c in data.contact)
            )
            # Count samples containing engine contacts, not distinct impacts.
            # A sustained touch can occupy thousands of consecutive samples.
            contact_steps += int(contacts > 0)
            maximum_contacts = max(maximum_contacts, contacts)
            if k % control_stride == 0:
                # Outer loop: desired Cartesian position/velocity -> joint
                # velocity. The mode changes only the avoidance flag.
                desired, v = reference(data.time, a, b, scenario["move_duration"])
                velocity, diag = command(
                    data.qpos.copy(),
                    desired,
                    v,
                    robot,
                    center,
                    radius,
                    avoid=(mode == "avoidance"),
                    avoid_gain=scenario["avoid_gain"],
                    activation=scenario["activation_distance"],
                )
                # Log actual measured joint states and our FK of those
                # states, not a prescribed q trajectory substituted for physics.
                values = dict(
                    time=data.time,
                    q=data.qpos.copy(),
                    qvel=data.qvel.copy(),
                    desired=desired,
                    actual=endpoint(data.qpos)[0],
                    velocity=velocity.copy(),
                    torque=motor_torque(data.qpos, data.qvel, velocity, robot),
                    clearance=diag["clearance"],
                    contacts=contacts,
                    null_residual=diag["null_residual"],
                    speed_scale=diag["speed_scale"],
                    sigma_min=diag["sigma_min"],
                )
                for name, value in values.items():
                    records[name].append(value)
            if k == steps:
                break
            torque = motor_torque(data.qpos, data.qvel, velocity, robot)
            torque_saturated_steps += int(np.any(np.abs(torque) >= TORQUE_LIMIT - 1e-8))
            data.ctrl[:] = torque
            # The physics engine integrates motion and resolves active contact
            # forces. We do not overwrite qpos with an IK or animation path.
            mujoco.mj_step(model, data)
            if passive:
                if not passive.is_running():
                    break
                if k % 20 == 0:
                    passive.sync()
                remaining = model.opt.timestep - (time.perf_counter() - start)
                if remaining > 0:
                    time.sleep(remaining)
    finally:
        if passive:
            passive.close()
    result = {name: np.asarray(values) for name, values in records.items()}
    # Each row is one 3-D position sample. Its Euclidean norm is error [m];
    # metrics multiply by 1000 for reporting [mm].
    errors = np.linalg.norm(result["desired"] - result["actual"], axis=1)
    # Limits come from the actual XML and include the elbow's narrower range.
    margins = np.minimum(
        result["q"] - model.jnt_range[:, 0], model.jnt_range[:, 1] - result["q"]
    )
    metrics = dict(
        mode=mode,
        engine=f"MuJoCo {mujoco.__version__}",
        physics_timestep_s=float(model.opt.timestep),
        controller_timestep_s=0.002,
        duration_s=float(result["time"][-1]),
        rms_tracking_error_mm=float(1000 * np.sqrt(np.mean(errors**2))),
        max_tracking_error_mm=float(1000 * errors.max()),
        final_tracking_error_mm=float(1000 * errors[-1]),
        minimum_clearance_mm=float(1000 * result["clearance"].min()),
        obstacle_contact_physics_steps=int(contact_steps),
        maximum_obstacle_contacts=int(maximum_contacts),
        self_contact_physics_steps=int(self_contact_steps),
        floor_contact_physics_steps=int(floor_contact_steps),
        torque_saturated_physics_steps=int(torque_saturated_steps),
        velocity_limited_control_samples=int(
            np.count_nonzero(result["speed_scale"] < 1)
        ),
        maximum_actual_joint_speed_rad_s=float(np.abs(result["qvel"]).max()),
        minimum_joint_limit_margin_rad=float(margins.min()),
        max_null_task_velocity_residual_m_s=float(result["null_residual"].max()),
        minimum_position_jacobian_singular_value=float(result["sigma_min"].min()),
    )
    return result, metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode", choices=["baseline", "avoidance", "both"], default="both"
    )
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()
    scenario = json.loads((ROOT / "scenario.json").read_text())
    output = ROOT / "results"
    output.mkdir(exist_ok=True)
    all_metrics = {}
    modes = ["baseline", "avoidance"] if args.mode == "both" else [args.mode]
    for mode in modes:
        result, metrics = run_case(scenario, mode, args.viewer)
        np.savez_compressed(output / f"{mode}.npz", **result)
        (output / f"{mode}_metrics.json").write_text(
            json.dumps(metrics, indent=2) + "\n"
        )
        all_metrics[mode] = metrics
        print(json.dumps(metrics, indent=2), flush=True)
    if args.mode == "both":
        (output / "comparison_metrics.json").write_text(
            json.dumps(all_metrics, indent=2) + "\n"
        )
        # An unobstructed control experiment establishes that the baseline
        # controller tracks well before adding the obstruction. No gains,
        # reference points, initial states, or actuation settings change.
        free = copy.deepcopy(scenario)
        free["obstacle_center"] = [2.0, 2.0, 2.0]
        result, metrics = run_case(free, "baseline", False)
        metrics["mode"] = "baseline_without_obstacle"
        np.savez_compressed(output / "baseline_free.npz", **result)
        (output / "baseline_free_metrics.json").write_text(
            json.dumps(metrics, indent=2) + "\n"
        )
        print(json.dumps(metrics, indent=2), flush=True)


if __name__ == "__main__":
    main()
