"""Check installation, model files, and optionally offscreen video rendering.

Uses only the standard library until required dependencies are checked. Error
messages therefore remain useful even when NumPy/MuJoCo are not installed.
Run `python doctor.py --graphics` to diagnose rendering independently of control.
This script never modifies joint trajectories, scenario files, or result data.
"""

import argparse
import importlib
from importlib import metadata
import json
import os
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--graphics",
        action="store_true",
        help="Also test ffmpeg and a small offscreen frame.",
    )
    args = parser.parse_args()
    failures = []
    print(f"Python: {sys.version.split()[0]} | Platform: {sys.platform}")
    if sys.version_info < (3, 12):
        failures.append("Use Python >=3.12 (Ubuntu 24.04 supplies Python 3.12).")
    if not sys.platform.startswith("linux"):
        failures.append(
            "The course requires Ubuntu/Linux; use Ubuntu under WSL2 on Windows."
        )

    # Verify actual installed versions against the numerical environment used
    # for the delivered results. Installation does not select an untested version.
    for package, module_name, expected in [
        ("numpy", "numpy", "2.3.5"),
        ("mujoco", "mujoco", "3.3.7"),
        ("matplotlib", "matplotlib", "3.10.8"),
        ("Pillow", "PIL", "13.0.0"),
    ]:
        try:
            importlib.import_module(module_name)
            version = metadata.version(package)
            print(f"  {package}: {version}")
            if expected is not None and version != expected:
                failures.append(
                    f"{package} is {version}; requirements.txt specifies {expected}. Run bash setup.sh."
                )
        except Exception as error:
            failures.append(
                f"{package} could not be imported: {error}. Run bash setup.sh."
            )

    for relative in [
        "scenario.json",
        "models/scene.xml",
        "models/ur5e/ur5e.xml",
        "models/ur5e/LICENSE",
    ]:
        if not (ROOT / relative).is_file():
            failures.append(
                f"Missing {relative}; extract/upload the complete project, including models/."
            )
    assets = list((ROOT / "models/ur5e/assets").glob("*.obj"))
    print(f"Robot mesh assets: {len(assets)}")
    if len(assets) != 20:
        failures.append("Expected 20 bundled OBJ meshes; check models/ur5e/assets/.")
    if failures:
        for item in failures:
            print(f"FAIL: {item}", file=sys.stderr)
        return 1

    # Compiling the actual model checks paths and asset references. Nothing is
    # integrated here: the physical experiment still belongs to simulate.py.
    from simulate import load_model

    scenario = json.loads((ROOT / "scenario.json").read_text())
    try:
        model, _ = load_model(scenario)
        if model.nq != 6 or model.nu != 6:
            raise ValueError("Expected six joints and six explicit torque motors.")
        print("Model compilation: PASS (6 joints, 6 torque motors)")
    except Exception as error:
        print(f"FAIL: Model could not compile: {error}", file=sys.stderr)
        return 1

    encoder = shutil.which("ffmpeg")
    print(
        "Video encoder: "
        + (encoder or "not found; numerical --no-video mode remains available")
    )
    if args.graphics:
        if encoder is None:
            print(
                "FAIL: Install ffmpeg: sudo apt install ffmpeg. Or use --no-video.",
                file=sys.stderr,
            )
            return 1
        # The backend is selected before importing render.py/MuJoCo. The shell
        # launcher sets EGL before this process starts; direct users can set it.
        # A fresh subprocess below also protects numerical checks from native
        # rendering-library failures and guarantees backend selection precedes
        # the MuJoCo import done above.
        import subprocess

        environment = os.environ.copy()
        environment.setdefault("MUJOCO_GL", "egl")
        program = (
            "import json,mujoco;from simulate import ROOT,load_model;"
            'm,_=load_model(json.loads((ROOT/"scenario.json").read_text()));'
            "d=mujoco.MjData(m);mujoco.mj_forward(m,d);"
            "r=mujoco.Renderer(m,height=64,width=64);r.update_scene(d);"
            "im=r.render();assert im.shape==(64,64,3);r.close()"
        )
        result = subprocess.run(
            [sys.executable, "-c", program],
            cwd=ROOT,
            env=environment,
            capture_output=True,
            text=True,
        )
        if result.returncode:
            print("FAIL: Offscreen rendering did not initialize.", file=sys.stderr)
            print(result.stderr[-2000:], file=sys.stderr)
            print(
                "Try --no-video first. For EGL install libegl1 libgl1; for software rendering install libosmesa6 and set MUJOCO_GL=osmesa.",
                file=sys.stderr,
            )
            return 1
        print("Offscreen rendering: PASS (64 x 64 RGB frame)")
    print("Environment check: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
