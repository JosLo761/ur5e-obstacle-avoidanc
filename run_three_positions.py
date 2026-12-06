"""Compare three additional obstacle positions with one unchanged controller.

Run from a vanilla Ubuntu installation after following README.md:
    python run_three_positions.py --no-video
    MUJOCO_GL=egl python run_three_positions.py

Only obstacle position changes. Each position is a separate experiment with
one fixed sphere, not three simultaneous obstacles. The default experiment
and its saved results are preserved. Candidates were chosen using prior
geometric screening; all claims below come from active-contact dynamics.
"""

import argparse
import copy
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
from simulate import ROOT, load_model, run_case
from geometry import RobotGeometry

# Fixed before running this suite. The first two challenge the final approach
# from different heights/sides; the third intersects the moving wrist sweep.
# None of the controller gains, speed/torque limits, or reference points change.
POSITIONS = [
    (
        "position_1",
        "Position 1: elevated final approach",
        [-0.307678, 0.087156, 0.354094],
    ),
    ("position_2", "Position 2: lower final approach", [-0.306775, 0.117955, 0.299927]),
    ("position_3", "Position 3: moving wrist passage", [-0.370247, 0.030830, 0.260076]),
]
SHARED_KEYS = [
    "q_initial",
    "point_a",
    "point_b",
    "obstacle_radius",
    "move_duration",
    "hold_duration",
    "avoid_gain",
    "activation_distance",
]


def run_suite():
    """Save physical trajectories and transparent pass/fail measurements."""
    original = json.loads((ROOT / "scenario.json").read_text())
    destination = ROOT / "results/three_positions"
    destination.mkdir(parents=True, exist_ok=True)
    summary = {
        "experiment": "Three additional fixed obstacle positions",
        "selection": "Preselected from geometric screening, then tested with active contacts.",
        "changed_parameter": "obstacle_center only",
        "shared_settings": {key: original[key] for key in SHARED_KEYS},
        "shared_sphere_radius_m": original["obstacle_radius"],
        "shared_reference": {
            "point_a": original["point_a"],
            "point_b": original["point_b"],
        },
        "acceptance": {
            "baseline_obstacle_contact": True,
            "avoidance_obstacle_contacts": 0,
            "avoidance_min_clearance_mm": 0.0,
            "avoidance_max_tracking_error_mm": 1.0,
            "avoidance_self_and_floor_contacts": 0,
            "positive_joint_limit_margin": True,
        },
        "cases": [],
    }
    for case_id, title, center in POSITIONS:
        folder = destination / case_id
        folder.mkdir(exist_ok=True)
        scenario = copy.deepcopy(original)
        scenario.update(
            name=title,
            obstacle_center=center,
            selection="Fixed three-position physical comparison; all control settings unchanged.",
        )
        geometry = RobotGeometry(load_model(scenario)[0])
        initial = float(
            geometry.clearance(
                np.array(scenario["q_initial"]),
                center,
                scenario["obstacle_radius"],
                False,
            )[0].min()
            * 1000
        )
        if initial <= 0:
            raise ValueError(f"{case_id} starts in collision: {initial} mm.")
        case = {
            "id": case_id,
            "name": title,
            "obstacle_center_m": center,
            "initial_clearance_mm": initial,
            "metrics": {},
        }
        logs = {}
        for mode in ["baseline", "avoidance"]:
            print(f"Running {case_id}: {mode}", flush=True)
            result, metrics = run_case(scenario, mode)
            logs[mode] = result
            case["metrics"][mode] = metrics
            np.savez_compressed(folder / f"{mode}.npz", **result)
            (folder / f"{mode}_metrics.json").write_text(
                json.dumps(metrics, indent=2) + "\n"
            )
            print(
                json.dumps(
                    {
                        "case": case_id,
                        "mode": mode,
                        "contacts": metrics["obstacle_contact_physics_steps"],
                        "gap_mm": metrics["minimum_clearance_mm"],
                        "max_error_mm": metrics["max_tracking_error_mm"],
                    }
                ),
                flush=True,
            )
        # Pick a reproducible snapshot at the minimum designed-controller gap.
        safe = logs["avoidance"]
        i = int(safe["clearance"].argmin())
        scenario["snapshot_time_s"] = float(safe["time"][i])
        (folder / "scenario.json").write_text(json.dumps(scenario, indent=2) + "\n")
        base, avoid = case["metrics"]["baseline"], case["metrics"]["avoidance"]
        first = np.flatnonzero(logs["baseline"]["contacts"] > 0)
        case["first_baseline_contact_s"] = (
            float(logs["baseline"]["time"][first[0]]) if len(first) else None
        )
        case["minimum_avoidance_clearance_time_s"] = scenario["snapshot_time_s"]
        # Torque saturation and speed limiting remain reported in full; they
        # are not silently omitted or confused with obstacle-avoidance success.
        case["checks"] = {
            "baseline_hits": base["obstacle_contact_physics_steps"] > 0,
            "avoidance_has_no_obstacle_contacts": avoid[
                "obstacle_contact_physics_steps"
            ]
            == 0,
            "avoidance_has_positive_clearance": avoid["minimum_clearance_mm"] > 0,
            "avoidance_tracks_within_1_mm": avoid["max_tracking_error_mm"] < 1,
            "avoidance_has_no_self_or_floor_contacts": avoid[
                "self_contact_physics_steps"
            ]
            == 0
            and avoid["floor_contact_physics_steps"] == 0,
            "avoidance_within_joint_limits": avoid["minimum_joint_limit_margin_rad"]
            > 0,
        }
        case["passed"] = all(case["checks"].values())
        # Check the narrowest successful passages at half the physics step,
        # keeping the outer control interval fixed at 2 ms.
        print(f"Refining physics step for {case_id}: avoidance", flush=True)
        _, refined = run_case(scenario, "avoidance", physics_timestep=0.0005)
        case["refined_avoidance_metrics"] = refined
        case["refinement_clearance_change_mm"] = (
            refined["minimum_clearance_mm"] - avoid["minimum_clearance_mm"]
        )
        case["refinement_passed"] = (
            refined["obstacle_contact_physics_steps"] == 0
            and refined["minimum_clearance_mm"] > 0
            and refined["max_tracking_error_mm"] < 1
        )
        summary["cases"].append(case)
        (destination / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--no-video", action="store_true", help="Run physics and generate plots only."
    )
    parser.add_argument(
        "--render-only",
        action="store_true",
        help="Reuse already saved suite trajectories.",
    )
    args = parser.parse_args()
    folder = ROOT / "results/three_positions" if args.render_only else run_suite()
    subprocess.run(
        [sys.executable, str(ROOT / "analyze_three_positions.py")], check=True
    )
    if not args.no_video:
        if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
            os.environ.setdefault("MUJOCO_GL", "egl")
        for case_id, _, _ in POSITIONS:
            case_dir = folder / case_id
            subprocess.run(
                [
                    sys.executable,
                    str(ROOT / "render.py"),
                    "--scenario",
                    str(case_dir / "scenario.json"),
                    "--results-dir",
                    str(case_dir),
                ],
                check=True,
            )
        # Every segment has identical dimensions and encoder settings. A
        # sequential montage retains readable close-ups for all three cases.
        manifest = folder / "concat.txt"
        manifest.write_text(
            "".join(
                f"file '{case_id}/UR5e_MuJoCo_Comparison.mp4'\n"
                for case_id, _, _ in POSITIONS
            )
        )
        subprocess.run(
            [
                "ffmpeg",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "concat",
                "-safe",
                "0",
                "-i",
                str(manifest),
                "-c",
                "copy",
                "-movflags",
                "+faststart",
                str(folder / "UR5e_Three_Positions.mp4"),
            ],
            check=True,
        )
    print(folder, flush=True)


if __name__ == "__main__":
    main()
