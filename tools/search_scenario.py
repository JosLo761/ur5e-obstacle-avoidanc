"""Development helper: select a fixed, feasible obstacle demonstration.

The assignment allows selecting obstacle and trajectory. This helper first
finds candidates along a baseline link sweep, rejects unsafe initial states,
then tries the SAME reference with null-space avoidance. Physics validation
is performed separately; a kinematic screening pass is not a final result.
"""

from pathlib import Path
import json
import mujoco
import numpy as np
from geometry import RobotGeometry
from kinematics import endpoint
from controllers import command, reference

ROOT = Path(__file__).resolve().parents[1]


def kinematic_run(geometry, q0, a, b, center, radius, avoid=False, gain=30.0, dt=0.01):
    q = q0.copy()
    qs = []
    clearances = []
    errors = []
    for t in np.arange(0, 6.001, dt):
        p, v = reference(t, a, b, 5.0)
        vel, diag = command(q, p, v, geometry, center, radius, avoid, avoid_gain=gain)
        qs.append(q.copy())
        clearances.append(diag["clearance"])
        errors.append(np.linalg.norm(endpoint(q)[0] - p))
        q += dt * vel
    return np.array(qs), np.array(clearances), np.array(errors)


def main():
    model = mujoco.MjModel.from_xml_path(str(ROOT / "models/scene.xml"))
    geometry = RobotGeometry(model)
    q0 = np.deg2rad([0, -60, 90, -30, 90, 0.0])
    a = endpoint(q0)[0]
    b = a + np.array([0.25, 0.25, 0.1])
    qpath, _, _ = kinematic_run(geometry, q0, a, b, [2, 2, 2], 0.055)
    # Capsule 4 is the long forearm collision primitive in this source.
    print(
        "Capsules:",
        [(i, c["body_name"]) for i, c in enumerate(geometry.capsules)],
        flush=True,
    )
    candidates = []
    directions = np.array(
        [
            [0, 1, 0],
            [0, -1, 0],
            [0, 0, 1],
            [0, 0, -1],
            [1, 0, 0],
            [-1, 0, 0],
            [1, 1, 0],
            [-1, 1, 0],
        ]
    )
    for k in [180, 280, 380, 480]:
        _, capsules = geometry.capsules_world(qpath[k])
        for capindex in [2, 4, 5, 6]:
            aa, bb, rr, _, _ = capsules[capindex]
            for fraction in [0.25, 0.5, 0.75]:
                point = aa + fraction * (bb - aa)
                for direction in directions:
                    center = point + direction / np.linalg.norm(direction) * (
                        0.055 + rr - 0.015
                    )
                    initial = geometry.clearance(q0, center, 0.055, False)[0].min()
                    if initial < 0.03 or center[2] < 0.15:
                        continue
                    # Keep the entire desired endpoint segment clear too.
                    ab = b - a
                    s = np.clip((center - a) @ ab / (ab @ ab), 0, 1)
                    if np.linalg.norm(center - (a + s * ab)) < 0.12:
                        continue
                    sample = [
                        geometry.clearance(q, center, 0.055, False)[0].min()
                        for q in qpath[::15]
                    ]
                    minimum = min(sample)
                    if minimum < -0.008:
                        candidates.append((minimum, initial, center, capindex, k))
    candidates.sort(key=lambda x: x[0])
    print("Candidates:", len(candidates), flush=True)
    # Try a spread of collision depths; deepest is not necessarily feasible.
    selected = candidates[:: max(1, len(candidates) // 20)][:20]
    best = None
    for n, (depth, initial, c, cap, k) in enumerate(selected):
        for gain in [15.0, 40.0, 90.0]:
            _, clear, error = kinematic_run(geometry, q0, a, b, c, 0.055, True, gain)
            print(
                n,
                "gain",
                gain,
                "base",
                round(depth, 4),
                "initial",
                round(initial, 4),
                "avoid",
                round(clear.min(), 4),
                "error",
                round(error.max(), 5),
                flush=True,
            )
            if clear.min() > 0.012 and error.max() < 0.002:
                best = dict(
                    q_initial=q0.tolist(),
                    point_a=a.tolist(),
                    point_b=b.tolist(),
                    obstacle_center=c.tolist(),
                    obstacle_radius=0.055,
                    move_duration=5.0,
                    hold_duration=1.0,
                    avoid_gain=gain,
                    activation_distance=0.16,
                    selection="Kinematic screening; physics pending",
                )
                break
        if best:
            break
    if best:
        # Preserve the selected demonstration; this exploratory helper must
        # not silently replace the active close-passage scenario.
        destination = ROOT / "scenarios/search_candidate.json"
        destination.parent.mkdir(exist_ok=True)
        destination.write_text(json.dumps(best, indent=2) + "\n")
        print("SELECTED", best, flush=True)
    else:
        raise RuntimeError("No screened scenario passed.")


if __name__ == "__main__":
    main()
