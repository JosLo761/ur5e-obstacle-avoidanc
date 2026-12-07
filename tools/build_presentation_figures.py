"""Create the website's formal evidence figures from existing physics logs.

This script does not simulate a robot or change a controller. It uses NumPy
and Matplotlib to plot recorded measurements, with explicit SI/reporting
units, visible axes, and vector exports. Run it before build_homepage.py if
the physical experiment logs have changed. Website construction itself still
needs only Python's standard library.
"""

from pathlib import Path
import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/presentation"
BASIC, DESIGNED, FREE = "#c04832", "#007d77", "#3158a6"


def finish(fig, name):
    """Write a standalone PDF and an embeddable, accessible SVG figure."""
    for axis in fig.axes:
        axis.tick_params(direction="in", top=True, right=True, width=1)
        for spine in axis.spines.values():
            spine.set_visible(True)
            spine.set_linewidth(1)
        axis.grid(True, color="#dae1e8", linewidth=0.6, alpha=0.75)
    fig.savefig(OUT / f"{name}.svg", bbox_inches="tight", metadata={"Date": None})
    fig.savefig(OUT / f"{name}.pdf", bbox_inches="tight", metadata={"CreationDate": None})
    plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    # Keep text as SVG text rather than outlines, so it remains selectable.
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 12,
        "axes.labelsize": 13, "axes.titlesize": 13,
        "xtick.labelsize": 11, "ytick.labelsize": 11,
        "legend.fontsize": 11, "svg.fonttype": "none",
        "pdf.fonttype": 42, "lines.linewidth": 2,
    })
    fig, axes = plt.subplots(2, 1, figsize=(10.7, 6.6), sharex=True,
                             constrained_layout=True)
    for file, label, color, style in [
        ("baseline_free", "Basic / unobstructed", FREE, "-."),
        ("baseline", "Basic / obstacle present", BASIC, "--"),
        ("avoidance", "Designed / same obstacle", DESIGNED, "-"),
    ]:
        with np.load(ROOT / "results" / f"{file}.npz") as data:
            error = 1000 * np.linalg.norm(data["desired"] - data["actual"], axis=1)
            # Clamp only the display floor of a logarithmic axis. Reported
            # numerical metrics always use the original, unclamped arrays.
            axes[0].semilogy(data["time"], np.maximum(error, 1e-4),
                             color=color, ls=style, label=label)
            if file != "baseline_free":
                axes[1].plot(data["time"], 1000 * data["clearance"],
                             color=color, ls=style)
            if file == "baseline":
                hits = np.flatnonzero(data["contacts"] > 0)
                if len(hits):
                    first_contact = float(data["time"][hits[0]])
                    for axis in axes:
                        axis.axvline(first_contact, color=BASIC, ls=":", lw=1)
            elif file == "avoidance":
                nearest = int(np.argmin(data["clearance"]))
                axes[1].plot(data["time"][nearest], 1000 * data["clearance"][nearest],
                             marker="o", ms=5, color=DESIGNED)
    axes[0].set_ylabel("Position error [mm]")
    axes[0].set_ylim(1e-4, 250)
    axes[0].legend(loc="upper left", frameon=True, framealpha=1)
    axes[1].axhline(0, color="#172b40", linewidth=1.3, ls="--")
    axes[1].set_ylabel("Minimum surface gap [mm]")
    axes[1].set_xlabel("Simulation time [s]")
    axes[1].set_xlim(0, 6)
    for axis in axes:
        axis.axvline(5, color="#7b8795", ls=":", linewidth=1)
    finish(fig, "free_space_control")

    summary = json.loads((ROOT / "results/three_positions/summary.json").read_text())
    fig, axes = plt.subplots(3, 2, figsize=(11.6, 9), sharex=True,
                             constrained_layout=True)
    for row, case in enumerate(summary["cases"]):
        for mode, label, color in [("baseline", "Basic", BASIC),
                                    ("avoidance", "Designed", DESIGNED)]:
            style = "--" if mode == "baseline" else "-"
            with np.load(ROOT / "results/three_positions" / case["id"] / f"{mode}.npz") as data:
                error = 1000 * np.linalg.norm(data["desired"] - data["actual"], axis=1)
                axes[row, 0].semilogy(data["time"], np.maximum(error, 1e-4),
                                      color=color, ls=style, label=label)
                axes[row, 1].plot(data["time"], 1000 * data["clearance"],
                                  color=color, ls=style, label=label)
        axes[row, 0].set_ylabel("Position error [mm]")
        axes[row, 1].set_ylabel("Surface gap [mm]")
        axes[row, 0].set_ylim(1e-4, 150)
        axes[row, 1].axhline(0, color="#172b40", linewidth=1.2, ls="--")
        axes[row, 0].set_title(case["name"], loc="left")
        for axis in axes[row]:
            axis.set_xlim(0, 6)
            axis.axvline(case["first_baseline_contact_s"], color=BASIC,
                         ls=":", linewidth=1, alpha=0.8)
            axis.axvline(5, color="#7b8795", ls=":", linewidth=1)
    axes[0, 0].legend(loc="upper left", frameon=True, framealpha=1)
    axes[0, 1].legend(loc="upper right", frameon=True, framealpha=1)
    for axis in axes[-1]:
        axis.set_xlabel("Simulation time [s]")
    finish(fig, "three_position_evidence")
    print("Prepared vector evidence figures from recorded physics logs.")


if __name__ == "__main__":
    main()
