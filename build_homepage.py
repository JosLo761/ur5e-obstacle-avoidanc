"""Build the complete GitHub Pages presentation using only the standard library.

Equations are pre-rendered STIX SVG paths inside website/homepage_template.html, with
accessible MathML and original TeX alongside. They need no CDN or web font. This
builder refreshes tables from verified JSON and embeds two vector plots and a
recorded geometry dataset. It does not run physical simulations.

After changing the physical recordings, first regenerate presentation assets:
    python -m tools.build_presentation_figures
    python -m tools.build_presentation_data
Then run this script. The preparation scripts use installed project packages;
this final packaging step deliberately uses only Python's standard library.
"""

from html import escape
import json
from pathlib import Path
import re
import shutil

ROOT = Path(__file__).resolve().parent
REPOSITORY = "https://github.com/JosLo761/ur5e-obstacle-avoidanc"


def inline_svg(path, identity, label):
    """Make Matplotlib's SVG self-contained and IDs unique within this page.

    Matplotlib uses reusable clip paths and glyph identifiers. Prefixing every
    ID and reference prevents collisions between the two embedded figures.
    Only trusted, locally generated SVG is embedded; no remote input is used.
    """
    content = path.read_text()
    content = content[content.index("<svg"):]
    identifiers = re.findall(r'\bid="([^"]+)"', content)
    for name in sorted(set(identifiers), key=len, reverse=True):
        new = identity + "-" + name
        content = content.replace(f'id="{name}"', f'id="{new}"')
        content = content.replace(f'url(#{name})', f'url(#{new})')
        content = content.replace(f'href="#{name}"', f'href="#{new}"')
    content = content.replace("<svg ", f'<svg role="img" aria-label="{escape(label)}" ', 1)
    return content


def main():
    summary = json.loads((ROOT / "results/three_positions/summary.json").read_text())
    original = json.loads((ROOT / "results/comparison_metrics.json").read_text())
    free = json.loads((ROOT / "results/baseline_free_metrics.json").read_text())
    verification = json.loads((ROOT / "results/validation_report.json").read_text())
    presentation = ROOT / "results/presentation"
    # Missing preparation outputs are reported with an actionable command.
    required = ["free_space_control.svg", "three_position_evidence.svg",
                "recorded_geometry.json", "close_passage_events.json"]
    if any(not (presentation / name).is_file() for name in required):
        raise SystemExit("Run python -m tools.build_presentation_figures and python -m tools.build_presentation_data first.")
    folder = ROOT / "docs"
    assets = folder / "assets"
    assets.mkdir(parents=True, exist_ok=True)
    # Media paths stay relative to docs/. Provenance and the final consistency
    # record accompany the page so the code and public evidence stay together.
    sources = {
        "all_positions.mp4": "results/three_positions/UR5e_Three_Positions.mp4",
        "comparison.mp4": "results/UR5e_MuJoCo_Comparison.mp4",
        "comparison.png": "results/UR5e_MuJoCo_Comparison.png",
        "results.png": "results/three_positions/UR5e_Three_Positions_Results.png",
        "results.pdf": "results/three_positions/UR5e_Three_Positions_Results.pdf",
        "summary.json": "results/three_positions/summary.json",
        "media_manifest.json": "results/presentation/media_manifest.json",
    }
    for case in summary["cases"]:
        for extension in ["mp4", "png"]:
            sources[f"{case['id']}.{extension}"] = (
                f"results/three_positions/{case['id']}/UR5e_MuJoCo_Comparison.{extension}"
            )
    for name, relative in sources.items():
        shutil.copyfile(ROOT / relative, assets / name)

    rows, centers, refinements, path_rows = [], [], [], []
    reference_point_gaps_mm = {}
    a, b = summary["shared_settings"]["point_a"], summary["shared_settings"]["point_b"]
    direction = [b[j] - a[j] for j in range(3)]
    denominator = sum(value * value for value in direction)
    for case in summary["cases"]:
        basic = case["metrics"]["baseline"]
        designed = case["metrics"]["avoidance"]
        refined = case["refined_avoidance_metrics"]
        x, y, z = case["obstacle_center_m"]
        name = escape(case["name"])
        # This analytic point-to-segment check uses only standard arithmetic.
        center = case["obstacle_center_m"]
        progress = max(0, min(1, sum((center[j] - a[j]) * direction[j]
                                     for j in range(3)) / denominator))
        path_gap = sum((a[j] + progress * direction[j] - center[j]) ** 2
                       for j in range(3)) ** 0.5 - summary["shared_settings"]["obstacle_radius"]
        reference_point_gaps_mm[case["id"]] = 1000 * path_gap
        path_rows.append(f'<tr><th scope="row">{name}</th><td class="numeric">'
                         f'{1000 * path_gap:.3f}</td></tr>')
        rows.append(
            f'<tr><th scope="row">{name}</th>'
            f'<td class="numeric">{basic["max_tracking_error_mm"]:.3f}</td>'
            f'<td class="numeric">{designed["max_tracking_error_mm"]:.3f}</td>'
            f'<td class="numeric">{designed["rms_tracking_error_mm"]:.3f}</td>'
            f'<td class="numeric">{designed["minimum_clearance_mm"]:.3f}</td>'
            f'<td class="numeric">{basic["obstacle_contact_physics_steps"]} / '
            f'{designed["obstacle_contact_physics_steps"]}</td></tr>'
        )
        centers.append(
            f'<tr><th scope="row">{name}</th><td>[{x:.6f}, {y:.6f}, {z:.6f}]</td>'
            f'<td>{case["first_baseline_contact_s"]:.3f}</td>'
            f'<td>{case["minimum_avoidance_clearance_time_s"]:.3f}</td></tr>'
        )
        refinements.append(
            f'<tr><th scope="row">{name}</th>'
            f'<td class="numeric">{designed["minimum_clearance_mm"]:.6f}</td>'
            f'<td class="numeric">{refined["minimum_clearance_mm"]:.6f}</td>'
            f'<td class="numeric">{abs(case["refinement_clearance_change_mm"]):.6f}</td>'
            f'<td class="numeric">{refined["max_tracking_error_mm"]:.3f}</td></tr>'
        )
    control = []
    for name, metrics in [
        ("Basic / unobstructed", free),
        ("Basic / obstacle present", original["baseline"]),
        ("Designed / same obstacle", original["avoidance"]),
    ]:
        gap = "Sphere outside workspace" if metrics is free else f'{metrics["minimum_clearance_mm"]:.3f}'
        cells = [
            f'{metrics["max_tracking_error_mm"]:.3f}',
            f'{metrics["rms_tracking_error_mm"]:.3f}',
            f'{metrics["final_tracking_error_mm"]:.3g}',
            gap, metrics["obstacle_contact_physics_steps"], metrics["torque_saturated_physics_steps"]
        ]
        control.append(f'<tr><th scope="row">{name}</th>' +
                       "".join(f"<td>{value}</td>" for value in cells) + "</tr>")
    labels = {
        "endpoint_position_m": "Flange position vs. simulator [m]",
        "endpoint_rotation": "Flange rotation matrix vs. simulator [dimensionless]",
        "body_position_m": "Body position vs. simulator [m]",
        "capsule_clearance_m": "Capsule clearance vs. engine geometry [m]",
        "gravity_torque_Nm": "Gravity holding torque vs. simulator [N m]",
        "jacobian_finite_difference_m_rad": "Position Jacobian vs. finite differences [m/rad]",
        "clearance_gradient_m_rad": "Clearance gradient vs. finite differences [m/rad]",
    }
    validation = [f'<tr><th scope="row">{escape(labels[key])}</th>'
                  f'<td class="numeric">{value:.3e}</td></tr>'
                  for key, value in verification["maximum_absolute_discrepancies"].items()]
    residual = max(case["metrics"]["avoidance"]["max_null_task_velocity_residual_m_s"]
                   for case in summary["cases"])
    validation.append('<tr><th scope="row">Maximum position-task leakage of the added term '
                      '[m/s], three nominal runs</th><td class="numeric">'
                      f'{residual:.3e}</td></tr>')
    # Escape '<' in an embedded JSON script to prevent an accidental closing
    # script tag if future datasets ever include text. Current data is numeric.
    recordings = (presentation / "recorded_geometry.json").read_text().strip().replace("<", "\\u003c")
    descriptions = {"all_positions": "All three positions, played sequentially. Each comparison keeps the desired and actual endpoint trajectories visible."}
    for case in summary["cases"]:
        metric = case["metrics"]["avoidance"]
        descriptions[case["id"]] = (f'{case["name"]}. Designed minimum gap: '
            f'{metric["minimum_clearance_mm"]:.3f} mm; maximum position error: '
            f'{metric["max_tracking_error_mm"]:.3f} mm; '
            f'{metric["obstacle_contact_physics_steps"]} obstacle contact samples.')
    metric = original["avoidance"]
    descriptions["comparison"] = (f'Original close-passage control experiment. Designed minimum gap: '
        f'{metric["minimum_clearance_mm"]:.3f} mm; maximum position error: '
        f'{metric["max_tracking_error_mm"]:.3f} mm; '
        f'{metric["obstacle_contact_physics_steps"]} obstacle contact samples.')
    replacements = {
        "@@REPOSITORY@@": REPOSITORY,
        "@@RESULT_ROWS@@": "\n".join(rows),
        "@@MAIN_COMPARISONS@@": "\n".join(control),
        "@@PATH_ROWS@@": "\n".join(path_rows),
        "@@CENTER_ROWS@@": "\n".join(centers),
        "@@REFINEMENT_ROWS@@": "\n".join(refinements),
        "@@VALIDATION_ROWS@@": "\n".join(validation),
        "@@EXPLORER_DATA@@": recordings,
        # Bundle the explorer's display code for offline inspection of docs/.
        "@@CHART_SCRIPT@@": (ROOT / "website" / "presentation_charts.js").read_text(),
        "@@NULL_RESIDUAL@@": f"{residual:.2e}",
        "@@CLIP_DESCRIPTIONS@@": json.dumps(descriptions).replace("<", "\\u003c"),
        "@@FREE_PLOT@@": inline_svg(presentation / "free_space_control.svg", "free", "Free-space control experiment: recorded position error and surface clearance"),
        "@@THREE_PLOT@@": inline_svg(presentation / "three_position_evidence.svg", "suite", "All three obstacle positions: recorded position error and surface clearance"),
    }
    # Bind the abstract and discussion to the same measurements as the table.
    cases = summary["cases"]
    designed_cases = [case["metrics"]["avoidance"] for case in cases]
    wrist = next(case for case in cases if case["id"] == "position_3")
    wrist_basic, wrist_avoid = wrist["metrics"]["baseline"], wrist["metrics"]["avoidance"]
    events = json.loads((presentation / "close_passage_events.json").read_text())
    contact_time = events["first_logged_basic_contact_s"]
    if contact_time is None:
        raise ValueError("The paper requires a recorded baseline contact in the close-passage trial.")
    headline_values = {
        "MAIN_INITIAL_GAP": events["initial_gap_mm"],
        "MAIN_FIRST_CONTACT": contact_time,
        "MAIN_TIGHT_TIME": events["minimum_designed_gap_time_s"],
        "SUITE_MAX_ERROR": max(row["max_tracking_error_mm"] for row in designed_cases),
        "SUITE_MIN_GAP": min(row["minimum_clearance_mm"] for row in designed_cases),
        "WRIST_PATH_GAP": reference_point_gaps_mm[wrist["id"]],
        "WRIST_CONTACT": wrist["first_baseline_contact_s"],
        "WRIST_BASIC": wrist_basic["max_tracking_error_mm"],
        "WRIST_AVOID": wrist_avoid["max_tracking_error_mm"],
        "WRIST_CLEARANCE": wrist_avoid["minimum_clearance_mm"],
        "FREE_CONTROL": free["max_tracking_error_mm"],
        "BLOCKED_CONTROL": original["baseline"]["max_tracking_error_mm"],
        "DESIGNED_CONTROL": original["avoidance"]["max_tracking_error_mm"],
    }
    for name, value in headline_values.items():
        replacements[f"@@{name}@@"] = f"{value:.3f}"
    replacements["@@REFINEMENT_MAX@@"] = f'{max(abs(case["refinement_clearance_change_mm"]) for case in cases):.6f}'

    page = (ROOT / "website" / "homepage_template.html").read_text()
    for key, value in replacements.items():
        page = page.replace(key, value)
    if re.search(r"@@[A-Z_]+@@", page):
        raise SystemExit("An unresolved template field remains.")
    (folder / "index.html").write_text(page)
    (folder / ".nojekyll").touch()
    print(f"Built complete mathematical presentation: {len(page.encode()):,} bytes.")


if __name__ == "__main__":
    main()
