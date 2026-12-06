"""Plot and document the three-position experiment from saved physics logs.

The figure uses a logarithmic tracking-error axis to keep submillimeter
tracking and large collision-induced deviations visible on the same axes.
Exact maximum errors and positive/negative clearances are tabulated in the
English report; no smoothing or clipping is applied to the trajectories.
"""

import csv
import json
from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent


def main():
    directory = ROOT / "results/three_positions"
    summary = json.loads((directory / "summary.json").read_text())
    if len(summary["cases"]) != 3:
        raise RuntimeError(
            "All three physical experiments must finish before analysis."
        )
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 12,
            "axes.labelsize": 14,
            "axes.titlesize": 13,
            "axes.linewidth": 1.1,
            "xtick.labelsize": 11,
            "ytick.labelsize": 11,
            "legend.fontsize": 11,
            "pdf.fonttype": 42,
        }
    )
    fig, axes = plt.subplots(3, 2, figsize=(14, 12), layout="constrained")
    colors = {"baseline": "#D55E00", "avoidance": "#008B72"}
    labels = {"baseline": "Basic controller", "avoidance": "Designed controller"}
    rows = []
    for row, case in enumerate(summary["cases"]):
        for mode in ["baseline", "avoidance"]:
            data = dict(np.load(directory / case["id"] / f"{mode}.npz"))
            error = 1000 * np.linalg.norm(data["desired"] - data["actual"], axis=1)
            # The first error is exactly zero. Mask zeros only because log(0)
            # is undefined; every positive sample is plotted unchanged.
            error = np.ma.masked_less_equal(error, 0)
            axes[row, 0].semilogy(
                data["time"], error, color=colors[mode], lw=1.8, label=labels[mode]
            )
            axes[row, 1].plot(
                data["time"],
                1000 * data["clearance"],
                color=colors[mode],
                lw=1.8,
                label=labels[mode],
            )
            metric = case["metrics"][mode]
            rows.append(
                {
                    "position": case["id"],
                    "controller": mode,
                    **dict(
                        zip(
                            ["obstacle_x_m", "obstacle_y_m", "obstacle_z_m"],
                            case["obstacle_center_m"],
                        )
                    ),
                    **metric,
                }
            )
        axes[row, 0].set(
            title=case["name"],
            ylabel="Position error [mm] (log scale)",
            ylim=(1e-5, 300),
        )
        axes[row, 1].set(
            title="Minimum robot–obstacle clearance", ylabel="Signed clearance [mm]"
        )
        axes[row, 1].axhline(
            0, color="black", ls="--", lw=1.1, label="Contact boundary"
        )
        gap = case["metrics"]["avoidance"]["minimum_clearance_mm"]
        axes[row, 1].annotate(
            f"Designed minimum: {gap:.2f} mm",
            xy=(0.98, 0.9),
            xycoords="axes fraction",
            ha="right",
            va="top",
            fontsize=12,
            color=colors["avoidance"],
            bbox={"facecolor": "white", "edgecolor": "0.6", "alpha": 0.95, "pad": 4},
        )
        for col in range(2):
            ax = axes[row, col]
            ax.set(xlim=(0, 6), xlabel="Simulation time [s]")
            ax.grid(True, which="major", color="0.83", lw=0.6)
            ax.axvspan(5, 6, color="0.94", zorder=0)
            for spine in ax.spines.values():
                spine.set_color("black")
        if row == 0:
            axes[row, 0].legend(loc="lower left")
            axes[row, 1].legend(loc="lower left")
    fig.suptitle(
        "UR5e: three obstacle positions, identical trajectory and controllers",
        fontsize=17,
    )
    for extension in ["png", "pdf"]:
        fig.savefig(directory / f"UR5e_Three_Positions_Results.{extension}", dpi=220)
    plt.close(fig)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (directory / "metrics.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    lines = [
        "# UR5e: Three Additional Obstacle Positions",
        "",
        "Three separate experiments use one fixed sphere each. Only its center changes; radius (55 mm), initial joints, desired trajectory, timing, gains, activation distance, speed limits, torque limits, and contact dynamics remain identical to the active project setup. Orientation remains unconstrained.",
        "",
        "Positions were preselected from earlier geometric screening before running this suite. These are deliberately selected demonstrations, not a random sample or proof of global avoidance. All reported outcomes come from MuJoCo dynamics with obstacle contacts enabled for both controllers.",
        "",
        "## Obstacle centers in the DH/world base",
        "",
        "| Position | x [m] | y [m] | z [m] | Initial clearance [mm] |",
        "| --- | ---: | ---: | ---: | ---: |",
    ]
    for c in summary["cases"]:
        x, y, z = c["obstacle_center_m"]
        lines.append(
            f"| {c['name']} | {x:.6f} | {y:.6f} | {z:.6f} | {c['initial_clearance_mm']:.2f} |"
        )
    lines.extend(
        [
            "",
            "## Physical outcomes",
            "",
            "| Position | Basic hits? | Basic max error [mm] | Designed contacts | Designed min gap [mm] | Designed max error [mm] |",
            "| --- | --- | ---: | ---: | ---: | ---: |",
        ]
    )
    for c in summary["cases"]:
        b, a = c["metrics"]["baseline"], c["metrics"]["avoidance"]
        lines.append(
            f"| {c['id']} | {'Yes' if b['obstacle_contact_physics_steps'] else 'No'} | {b['max_tracking_error_mm']:.3f} | {a['maximum_obstacle_contacts']} | {a['minimum_clearance_mm']:.3f} | {a['max_tracking_error_mm']:.3f} |"
        )
    lines.extend(
        [
            "",
            "A contact sample is a simulation step containing contact, not a count of distinct impacts. `summary.json` and `metrics.csv` retain all saturation, speed-limit, joint-limit, self-contact, and floor-contact measurements. Negative baseline clearance represents compliant contact penetration.",
            "",
            "## Checks and physics-step refinement",
            "",
            "The suite checks that the basic controller hits, while the designed controller has zero obstacle contacts, strictly positive clearance, less than 1 mm maximum position error, no self/floor contacts, and positive joint-limit margin. It reports torque saturation separately. These checks are specific to the three selected cases.",
            "",
            "| Position | Nominal checks | Refined min gap [mm] | Gap change [mm] | Refined max error [mm] | Designed saturated steps (nominal / refined) |",
            "| --- | --- | ---: | ---: | ---: | ---: |",
        ]
    )
    for c in summary["cases"]:
        a = c["metrics"]["avoidance"]
        r = c["refined_avoidance_metrics"]
        lines.append(
            f"| {c['id']} | {'PASS' if c['passed'] else 'FAIL'} | {r['minimum_clearance_mm']:.3f} | {c['refinement_clearance_change_mm']:+.4f} | {r['max_tracking_error_mm']:.3f} | {a['torque_saturated_physics_steps']} / {r['torque_saturated_physics_steps']} |"
        )
    lines.extend(
        [
            "",
            "Refinement halves the physics timestep from 1 ms to 0.5 ms while holding the outer controller interval at 2 ms. Every refined outcome is retained even if a check fails.",
            "",
            "## Reproduce and inspect",
            "",
            "From the project root after installing requirements:",
            "",
            "```bash",
            "python run_three_positions.py --no-video",
            "MUJOCO_GL=egl python run_three_positions.py --render-only",
            "```",
            "",
            "Use `python run_three_positions.py` to run simulation, analysis, and video in one command. The active `scenario.json` and its `results/*.npz` remain unchanged. Each position subfolder stores its own scenario, physical states, metrics, snapshot, and synchronized basic-versus-designed video. `UR5e_Three_Positions.mp4` plays the three comparisons sequentially.",
            "",
            "Videos use contact-driven red highlights and yellow projected contact rings, with real collision geometry in the lower close-ups. Pauses hold the replay clock at the first basic-controller contact and minimum designed-controller gap. The desired and actual endpoint paths remain visible.",
            "",
            "The project controls only endpoint position. Its null-space term can change posture without requesting additional endpoint velocity. A blocked arm therefore need not imply that the endpoint path itself intersects the sphere. Different obstacle positions may still cause local minima or infeasible avoidance; these three examples do not establish a global guarantee.",
            "",
        ]
    )
    (directory / "UR5e_Three_Positions_Report.md").write_text("\n".join(lines))
    print("Saved three-position report, CSV, and formal figures.", flush=True)


if __name__ == "__main__":
    main()
