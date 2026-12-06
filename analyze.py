"""Create formal comparison figures from actual MuJoCo simulation logs."""

import json
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def main():
    # Read stored physical trajectories; plotting never reruns a controller
    # or substitutes a desired path for measured endpoint positions.
    records = {
        m: dict(np.load(ROOT / f"results/{m}.npz"))
        for m in ["baseline", "avoidance", "baseline_free"]
    }
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 11,
            "axes.labelsize": 12,
            "axes.titlesize": 12,
            "axes.linewidth": 1.0,
            "xtick.labelsize": 10,
            "ytick.labelsize": 10,
            "legend.fontsize": 9,
            "pdf.fonttype": 42,
        }
    )
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout="constrained")
    colors = {"baseline": "#D55E00", "avoidance": "#008B72", "baseline_free": "#335C81"}
    labels = {
        "baseline": "Basic, obstacle present",
        "avoidance": "Designed, obstacle present",
        "baseline_free": "Basic, obstacle absent",
    }
    for mode, record in records.items():
        t = record["time"]
        # One Euclidean 3-D error per time sample. Convert meters to mm only
        # for display; the simulation and controller use SI units throughout.
        error = 1000 * np.linalg.norm(record["desired"] - record["actual"], axis=1)
        axes[0, 0].plot(
            t,
            error,
            color=colors[mode],
            label=labels[mode],
            lw=1.8,
            ls="--" if mode == "baseline_free" else "-",
        )
        if mode != "baseline_free":
            axes[0, 1].plot(
                t,
                1000 * record["clearance"],
                color=colors[mode],
                lw=1.8,
                label=labels[mode],
            )
            axes[1, 1].plot(
                t,
                np.max(np.abs(record["qvel"]), axis=1),
                color=colors[mode],
                lw=1.6,
                label=labels[mode],
            )
        if mode in ["avoidance", "baseline_free"]:
            axes[1, 0].plot(
                t,
                error,
                color=colors[mode],
                lw=1.6,
                label=labels[mode],
                ls="--" if mode == "baseline_free" else "-",
            )
    axes[0, 0].set(
        title="Tracking with and without physical obstruction",
        ylabel="Position error [mm]",
    )
    axes[0, 1].set(
        title="Minimum modeled-link obstacle clearance", ylabel="Signed clearance [mm]"
    )
    axes[0, 1].axhline(0, color="black", lw=1, ls="--")
    axes[1, 0].set(
        title="Tracking detail: designed vs unobstructed basic",
        ylabel="Position error [mm]",
    )
    axes[1, 1].set(title="Actual joint speeds", ylabel="Maximum absolute speed [rad/s]")
    for ax in axes.flat:
        # The gray interval is the one-second final-position hold. Explicit
        # axis labels, readable fonts, and black spines support visual review.
        ax.set(xlabel="Time [s]", xlim=(0, 6))
        ax.axvline(5, color="0.4", ls=":", lw=1)
        ax.axvspan(5, 6, color="0.94", zorder=0)
        ax.grid(True, color="0.85", lw=0.6)
        ax.legend(loc="upper right" if ax is axes[1, 0] else "best")
        for spine in ax.spines.values():
            spine.set_color("black")
    scenario = json.loads((ROOT / "scenario.json").read_text())
    label = scenario.get("name", "Active contact dynamics and custom controllers")
    fig.suptitle("UR5e in MuJoCo | " + label, fontsize=15)
    for suffix in ["png", "pdf"]:
        fig.savefig(ROOT / f"results/UR5e_MuJoCo_Results.{suffix}", dpi=220)
    plt.close(fig)
    print("Saved formal comparison figures.")


if __name__ == "__main__":
    main()
