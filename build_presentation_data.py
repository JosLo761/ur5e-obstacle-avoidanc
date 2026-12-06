"""Prepare a small recorded-state viewer without running new simulations.

The website receives world-coordinate collision capsules reconstructed from
saved joint positions using the project's own forward kinematics. Its browser
script projects these recorded coordinates; it never solves robot dynamics.
Readout metrics use full-precision logged positions and clearances. Geometry
is rounded to 1 micrometer for compact transport, and playback is sampled at
50 ms. Published full-run metrics still come from the original 2 ms logs.
"""

from pathlib import Path
import json

import numpy as np

from geometry import RobotGeometry
from simulate import load_model

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results/presentation"


def main():
    summary = json.loads((ROOT / "results/three_positions/summary.json").read_text())
    first = json.loads((ROOT / "results/three_positions/position_1/scenario.json").read_text())
    model, _ = load_model(first)
    robot = RobotGeometry(model)
    document = {"a": first["point_a"], "b": first["point_b"],
                "radius": first["obstacle_radius"],
                "radii": [cap["radius"] for cap in robot.capsules], "cases": {}}
    for case in summary["cases"]:
        pair = {"center": case["obstacle_center_m"]}
        for mode in ["baseline", "avoidance"]:
            with np.load(ROOT / "results/three_positions" / case["id"] / f"{mode}.npz") as log:
                # The saved control log is sampled every 2 ms. Every 25th
                # row is a 50 ms presentation frame, including the last row.
                indices = np.arange(0, len(log["time"]), 25)
                if indices[-1] != len(log["time"]) - 1:
                    indices = np.append(indices, len(log["time"]) - 1)
                times = np.round(log["time"][indices], 6).tolist()
                if "times" not in document:
                    document["times"] = times
                    document["desired"] = np.round(log["desired"][indices], 7).tolist()
                if times != document["times"]:
                    raise ValueError("The selected recordings must have synchronized samples.")
                frames = []
                for k in indices:
                    _, capsules = robot.capsules_world(log["q"][k])
                    frames.append({
                        "capsules": [np.round(np.r_[a, b], 6).tolist()
                                     for a, b, _, _, _ in capsules],
                        "actual": np.round(log["actual"][k], 7).tolist(),
                        "error": float(1000 * np.linalg.norm(log["desired"][k] - log["actual"][k])),
                        "gap": float(1000 * log["clearance"][k]),
                        "contacts": int(log["contacts"][k]),
                    })
                pair[mode] = {"frames": frames}
        document["cases"][case["id"]] = pair
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "recorded_geometry.json").write_text(json.dumps(document, separators=(",", ":")) + "\n")
    print(f"Prepared {len(document['times'])} synchronized frames per run from saved physics states.")


if __name__ == "__main__":
    main()
