"""Build the dependency-free GitHub Pages homepage from verified result files.

Only the standard library is needed. All media is copied into docs/assets
because GitHub Pages serves the selected docs/ tree, not ../results/. Running
this script after a new experiment refreshes the webpage's metrics and media.
"""

from html import escape
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parent
REPOSITORY = "https://github.com/JosLo761/ur5e-obstacle-avoidance"


def main():
    summary = json.loads((ROOT / "results/three_positions/summary.json").read_text())
    folder = ROOT / "docs"
    assets = folder / "assets"
    assets.mkdir(parents=True, exist_ok=True)
    # An explicit allowlist keeps model meshes and private/local state out of
    # the published static website. Code is linked from the public repository.
    sources = {
        "all_positions.mp4": "results/three_positions/UR5e_Three_Positions.mp4",
        "comparison.mp4": "results/UR5e_MuJoCo_Comparison.mp4",
        "comparison.png": "results/UR5e_MuJoCo_Comparison.png",
        "results.png": "results/three_positions/UR5e_Three_Positions_Results.png",
        "results.pdf": "results/three_positions/UR5e_Three_Positions_Results.pdf",
        "summary.json": "results/three_positions/summary.json",
    }
    for case in summary["cases"]:
        for extension in ["mp4", "png"]:
            sources[f"{case['id']}.{extension}"] = (
                f"results/three_positions/{case['id']}/UR5e_MuJoCo_Comparison.{extension}"
            )
    for name, relative in sources.items():
        shutil.copyfile(ROOT / relative, assets / name)
    rows = []
    for case in summary["cases"]:
        basic = case["metrics"]["baseline"]
        designed = case["metrics"]["avoidance"]
        x, y, z = case["obstacle_center_m"]
        rows.append(
            f"""<tr><th scope="row">{escape(case['name'])}<small>Sphere center [{x:.6f}, {y:.6f}, {z:.6f}] m</small></th><td>{basic['max_tracking_error_mm']:.3f}</td><td>{designed['max_tracking_error_mm']:.3f}</td><td>{designed['minimum_clearance_mm']:.3f}</td><td>0</td></tr>"""
        )
    template = (ROOT / "homepage_template.html").read_text()
    page = template.replace("@@REPOSITORY@@", REPOSITORY).replace(
        "@@RESULT_ROWS@@", "\n".join(rows)
    )
    (folder / "index.html").write_text(page)
    (folder / ".nojekyll").touch()
    print("Homepage prepared in docs/. Publish main /docs through GitHub Pages.")


if __name__ == "__main__":
    main()
