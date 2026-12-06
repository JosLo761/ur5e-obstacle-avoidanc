"""Check that physics logs, reported metrics, media, and webpage agree.

This is an integrity check of this submitted experiment, not a substitute for
physical validation or a global safety proof. Numerical metrics are recomputed
from the raw saved trajectories. A semantic hash of arrays (dtype, shape, and
bytes) identifies each recording independently of ZIP/NPZ file timestamps.
Media is paired with those recordings only after successful rendering.
"""

import argparse
import hashlib
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parent
MANIFEST = ROOT / "results/presentation/media_manifest.json"
MODES = ["baseline", "avoidance"]
CASE_IDS = ["position_1", "position_2", "position_3"]
# The renderer consumes these physical recordings and static scene inputs.
# Website prose and orchestration scripts are excluded: editing presentation
# text does not change which physical trajectory a video represents.
PHYSICAL_SOURCES = ["controllers.py", "kinematics.py", "geometry.py", "simulate.py",
                    "render.py", "scenario.json"]
MEDIA_FILES = ["results/UR5e_MuJoCo_Comparison.mp4", "results/UR5e_MuJoCo_Comparison.png",
               "results/three_positions/UR5e_Three_Positions.mp4"]
for case_id in CASE_IDS:
    MEDIA_FILES += [f"results/three_positions/{case_id}/UR5e_MuJoCo_Comparison.{ext}"
                    for ext in ["mp4", "png"]]


def file_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def recordings_fingerprint():
    """Identify the exact saved samples and the model that gave them meaning."""
    digest = hashlib.sha256()
    paths = [ROOT / "results" / f"{mode}.npz"
             for mode in ["baseline", "avoidance", "baseline_free"]]
    for case_id in CASE_IDS:
        paths += [ROOT / "results/three_positions" / case_id / f"{mode}.npz" for mode in MODES]
    for path in paths:
        digest.update(str(path.relative_to(ROOT)).encode())
        with np.load(path, allow_pickle=False) as log:
            for key in sorted(log.files):
                array = np.ascontiguousarray(log[key])
                digest.update(key.encode())
                digest.update(array.dtype.str.encode())
                digest.update(json.dumps(array.shape).encode())
                digest.update(array.tobytes())
    sources = [ROOT / name for name in PHYSICAL_SOURCES]
    sources += sorted(path for path in (ROOT / "models").rglob("*") if path.is_file())
    sources += [ROOT / "results/three_positions" / case_id / "scenario.json" for case_id in CASE_IDS]
    for path in sources:
        digest.update(str(path.relative_to(ROOT)).encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def check_metric_file(path, metrics):
    """Recompute distance/error metrics from independently loaded raw arrays."""
    with np.load(path, allow_pickle=False) as log:
        error = 1000 * np.linalg.norm(log["desired"] - log["actual"], axis=1)
        expected = {
            "max_tracking_error_mm": float(error.max()),
            "rms_tracking_error_mm": float(np.sqrt(np.mean(error ** 2))),
            "final_tracking_error_mm": float(error[-1]),
            "minimum_clearance_mm": float(1000 * log["clearance"].min()),
            "duration_s": float(log["time"][-1]),
        }
        for key, value in expected.items():
            if not np.isclose(value, metrics[key], rtol=1e-12, atol=1e-9):
                raise ValueError(f"{path}: {key} disagrees with raw physics states.")
        if len(log["time"]) != 3001 or not np.allclose(np.diff(log["time"]), .002, atol=1e-12):
            raise ValueError(f"{path}: expected 6 s with 2 ms control logging.")
        if bool(np.any(log["contacts"] > 0)) != bool(metrics["obstacle_contact_physics_steps"]):
            raise ValueError(f"{path}: contact observations disagree with the report.")


def check_physics():
    summary = json.loads((ROOT / "results/three_positions/summary.json").read_text())
    if [case["id"] for case in summary["cases"]] != CASE_IDS:
        raise ValueError("The presentation requires the three documented placements.")
    scenario = json.loads((ROOT / "scenario.json").read_text())
    for key, value in summary["shared_settings"].items():
        if scenario[key] != value:
            raise ValueError(f"Main and three-position setup disagree: {key}.")
    # The mathematical prose describes these fixed settings. Fail visibly if
    # experiments are changed without updating the presentation's derivation.
    for key, value in {"move_duration": 5., "hold_duration": 1., "obstacle_radius": .055,
                       "activation_distance": .16, "avoid_gain": 15.}.items():
        if scenario[key] != value:
            raise ValueError(f"Update the presentation before changing {key}.")
    fixed = {"point_a": [-.6517551633642569, -.1333, .2347607966083863],
             "point_b": [-.4017551633642569, .1167, .3347607966083863],
             "q_initial": np.deg2rad([0., -60., 90., -30., 90., 0.])}
    for key, value in fixed.items():
        if not np.allclose(scenario[key], value, atol=1e-12, rtol=0):
            raise ValueError(f"The mathematical page describes the supplied {key}; update its derivation for a new task.")
    original = json.loads((ROOT / "results/comparison_metrics.json").read_text())
    for mode in MODES:
        metric = json.loads((ROOT / "results" / f"{mode}_metrics.json").read_text())
        if metric != original[mode]:
            raise ValueError("Main comparison metrics and per-run metrics disagree.")
        check_metric_file(ROOT / "results" / f"{mode}.npz", metric)
    free = json.loads((ROOT / "results/baseline_free_metrics.json").read_text())
    check_metric_file(ROOT / "results/baseline_free.npz", free)
    if free["max_tracking_error_mm"] >= .1 or free["obstacle_contact_physics_steps"]:
        raise ValueError("The unobstructed basic control no longer matches the reported result.")
    for case in summary["cases"]:
        if not case["passed"] or not all(case["checks"].values()) or not case["refinement_passed"]:
            raise ValueError(f"A physical regression failed: {case['id']}.")
        folder = ROOT / "results/three_positions" / case["id"]
        for mode in MODES:
            metric = json.loads((folder / f"{mode}_metrics.json").read_text())
            if metric != case["metrics"][mode]:
                raise ValueError(f"Summary and saved metrics disagree: {case['id']}/{mode}.")
            check_metric_file(folder / f"{mode}.npz", metric)
        safe = case["metrics"]["avoidance"]
        refined = case["refined_avoidance_metrics"]
        if not (safe["obstacle_contact_physics_steps"] == 0 and
                safe["minimum_clearance_mm"] > 5 and safe["max_tracking_error_mm"] < .29 and
                safe["self_contact_physics_steps"] == safe["floor_contact_physics_steps"] == 0 and
                safe["minimum_joint_limit_margin_rad"] > 0):
            raise ValueError("The visible website outcome claims no longer match the data.")
        if refined["obstacle_contact_physics_steps"] or abs(case["refinement_clearance_change_mm"]) >= .001:
            raise ValueError("The reported timestep-refinement result no longer holds.")
    return summary


def check_media(record=False):
    fingerprint = recordings_fingerprint()
    if record:
        # The orchestrator calls this only AFTER all media renderers succeed.
        if any(not (ROOT / name).is_file() for name in MEDIA_FILES):
            raise ValueError("A renderer did not produce every expected recording.")
        MANIFEST.parent.mkdir(parents=True, exist_ok=True)
        MANIFEST.write_text(json.dumps({"schema": 1, "recordings_fingerprint": fingerprint,
                                       "media_sha256": {name: file_hash(ROOT / name) for name in MEDIA_FILES}}, indent=2) + "\n")
    if not MANIFEST.is_file():
        raise ValueError("No media provenance manifest. Run bash run_demo.sh --complete to render matching videos.")
    manifest = json.loads(MANIFEST.read_text())
    if manifest["recordings_fingerprint"] != fingerprint:
        raise ValueError("Saved videos belong to different states/model inputs. Rerun without --no-video.")
    for name, expected in manifest["media_sha256"].items():
        if not (ROOT / name).is_file() or file_hash(ROOT / name) != expected:
            raise ValueError(f"Recorded media changed or is missing: {name}.")
    return fingerprint


class PageParser(HTMLParser):
    """Read visible result tables and the embedded numeric inspector payload."""
    def __init__(self):
        super().__init__()
        self.ids, self.references, self.tables = [], [], {}
        self.table, self.row, self.cell, self.script = None, None, None, None
        self.recorded_text = ""

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if "id" in attrs:
            self.ids.append(attrs["id"])
        if tag == "a" and attrs.get("href", "").startswith("#"):
            self.references.append(attrs["href"][1:])
        if tag == "table":
            self.table = attrs.get("id")
            if self.table:
                self.tables[self.table] = []
        if tag == "tr" and self.table:
            self.row = []
        if tag in ["td", "th"] and self.table:
            self.cell = ""
        if tag == "script":
            self.script = attrs.get("id")

    def handle_endtag(self, tag):
        if tag in ["td", "th"] and self.cell is not None:
            self.row.append(self.cell.strip())
            self.cell = None
        if tag == "tr" and self.table and self.row is not None:
            self.tables[self.table].append(self.row)
            self.row = None
        if tag == "table":
            self.table = None
        if tag == "script":
            self.script = None

    def handle_data(self, data):
        if self.cell is not None:
            self.cell += data
        if self.script == "recorded-data":
            self.recorded_text += data


def check_webpage(summary):
    path = ROOT / "docs/index.html"
    text = path.read_text()
    parser = PageParser()
    parser.feed(text)
    if len(parser.ids) != len(set(parser.ids)) or any(ref not in parser.ids for ref in parser.references):
        raise ValueError("The webpage has duplicate IDs or broken chapter references.")
    if re.search(r"@@[A-Z_]+@@", text):
        raise ValueError("The webpage contains an unresolved template field.")
    for expression in re.findall(r"<math\b.*?</math>", text, re.S):
        ET.fromstring(expression)
    rows = parser.tables["suite-results"][1:]
    if len(rows) != 3:
        raise ValueError("The visible suite table does not have all three cases.")
    for row, case in zip(rows, summary["cases"]):
        basic, safe = case["metrics"]["baseline"], case["metrics"]["avoidance"]
        expected = [case["name"], f'{basic["max_tracking_error_mm"]:.3f}',
                    f'{safe["max_tracking_error_mm"]:.3f}', f'{safe["rms_tracking_error_mm"]:.3f}',
                    f'{safe["minimum_clearance_mm"]:.3f}',
                    f'{basic["obstacle_contact_physics_steps"]} / {safe["obstacle_contact_physics_steps"]}']
        if row != expected:
            raise ValueError(f"Visible table and physical metrics disagree: {case['id']}.")
    embedded = json.loads(parser.recorded_text)
    checked = 0
    for case in summary["cases"]:
        for mode in MODES:
            frames = embedded["cases"][case["id"]][mode]["frames"]
            with np.load(ROOT / "results/three_positions" / case["id"] / f"{mode}.npz") as log:
                indices = np.arange(0, len(log["time"]), 25)
                if len(frames) != len(indices):
                    raise ValueError("Viewer frame count differs from the physical recording.")
                for frame, k in zip(frames, indices):
                    error = float(1000 * np.linalg.norm(log["desired"][k] - log["actual"][k]))
                    if not np.isclose(frame["error"], error, atol=1e-12, rtol=0):
                        raise ValueError("The viewer shows an error from another recording.")
                    if not np.isclose(frame["gap"], 1000 * log["clearance"][k], atol=1e-12, rtol=0):
                        raise ValueError("The viewer shows a clearance from another recording.")
                    if frame["contacts"] != int(log["contacts"][k]):
                        raise ValueError("The viewer contact observation is inconsistent.")
                    checked += 1
    # Confirm that copying media into docs/ did not select another run's clip.
    copies = {"all_positions.mp4": MEDIA_FILES[2],
              "comparison.mp4": MEDIA_FILES[0], "comparison.png": MEDIA_FILES[1]}
    for case_id in CASE_IDS:
        for ext in ["mp4", "png"]:
            copies[f"{case_id}.{ext}"] = f"results/three_positions/{case_id}/UR5e_MuJoCo_Comparison.{ext}"
    for name, source in copies.items():
        if file_hash(ROOT / "docs/assets" / name) != file_hash(ROOT / source):
            raise ValueError(f"The website copied stale media: {name}.")
    return checked


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--record-media", action="store_true", help="Pair freshly rendered media with these logs.")
    parser.add_argument("--check-physics", action="store_true", help="Check numeric data before website construction.")
    parser.add_argument("--check-webpage", action="store_true", help="Also verify the built HTML, tables, and viewer.")
    args = parser.parse_args()
    summary = check_physics()
    fingerprint = check_media(args.record_media)
    frames = check_webpage(summary) if args.check_webpage else 0
    result = {"status": "passed", "nominal_physical_runs": 9, "refined_avoidance_runs": 3,
              "recordings_fingerprint": fingerprint, "raw_metrics_recomputed": True,
              "media_matches_recordings": True, "webpage_checked": args.check_webpage,
              "verified_viewer_frames": frames}
    if args.check_webpage:
        report = json.dumps(result, indent=2) + "\n"
        (ROOT / "results/project_consistency.json").write_text(report)
        (ROOT / "docs/assets/project_consistency.json").write_text(report)
    print(json.dumps(result, indent=2), flush=True)


if __name__ == "__main__":
    main()
