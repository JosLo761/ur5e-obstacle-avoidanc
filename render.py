"""Render recorded MuJoCo physics states and both endpoint trajectories.

    MUJOCO_GL=egl python render.py
    python render.py --snapshot-only

For an interactive WSLg desktop leave MUJOCO_GL unset or use glfw. For a
headless machine EGL (or osmesa if installed) is required. Video encoding
uses the ffmpeg executable. Pillow adds readable labels to rendered frames.
"""

import argparse
import json
from pathlib import Path
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from simulate import ROOT, load_model
from geometry import RobotGeometry


def add_segment(scene, a, b, color, radius=0.002):
    """Add a visualization-only capsule; it cannot produce contact forces."""
    if np.linalg.norm(np.asarray(a) - b) < 1e-9:
        return
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_CAPSULE,
        np.zeros(3),
        np.zeros(3),
        np.eye(3).ravel(),
        np.array(color, dtype=np.float32),
    )
    mujoco.mjv_connector(
        geom, mujoco.mjtGeom.mjGEOM_CAPSULE, radius, np.asarray(a), np.asarray(b)
    )
    scene.ngeom += 1


def add_marker(scene, point, color, radius=0.008):
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_SPHERE,
        np.full(3, radius),
        np.asarray(point),
        np.eye(3).ravel(),
        np.array(color, dtype=np.float32),
    )
    scene.ngeom += 1


def decorate(scene, record, index, color):
    """Show the full desired path, actual history, endpoints, and target now."""
    desired = record["desired"]
    # Sparse dashed reference leaves the actual trail visually distinguishable.
    for s in range(0, len(desired) - 1, 60):
        e = min(s + 30, len(desired) - 1)
        add_segment(scene, desired[s], desired[e], [0.1, 0.22, 0.4, 1], 0.0025)
    # Draw a bounded number of trail segments to keep rendering fast.
    indices = np.unique(np.r_[np.arange(0, index + 1, 20), index])
    for a, b in zip(indices[:-1], indices[1:]):
        add_segment(scene, record["actual"][a], record["actual"][b], color, 0.003)
    add_marker(scene, desired[0], [0.12, 0.68, 0.35, 1], 0.01)
    add_marker(scene, desired[-1], [0.58, 0.18, 0.72, 1], 0.01)
    add_marker(scene, desired[index], [0.98, 0.75, 0.12, 1], 0.008)


class ComparisonRenderer:
    def __init__(self, scenario=None, results_dir=None):
        # Optional inputs let a scenario suite reuse the exact same renderer
        # without replacing the project's active scenario or previous results.
        if scenario is None:
            scenario = json.loads((ROOT / "scenario.json").read_text())
        results_dir = Path(results_dir) if results_dir is not None else ROOT / "results"
        self.title_text = "UR5e | " + scenario.get(
            "name", "Trajectory tracking with a fixed obstacle"
        )
        self.snapshot_time = float(scenario.get("snapshot_time_s", 3.5))
        self.model, self.obstacle = load_model(scenario)
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, height=600, width=800)
        self.close_renderer = mujoco.Renderer(self.model, height=300, width=800)
        self.geometry = RobotGeometry(self.model)
        self.center = np.array(scenario["obstacle_center"])
        self.radius = scenario["obstacle_radius"]
        # Preserve the real scene materials. Temporary color changes below
        # only annotate the REPLAY and never change contact geometry/physics.
        self.original_rgba = self.model.geom_rgba.copy()
        self.original_matid = self.model.geom_matid.copy()
        self.close_option = mujoco.MjvOption()
        self.close_option.geomgroup[2] = 0  # Hide decorative robot meshes.
        self.close_option.geomgroup[3] = 1  # Show actual engine collision capsules.
        self.records = [
            dict(np.load(results_dir / f"{mode}.npz"))
            for mode in ["baseline", "avoidance"]
        ]
        self.camera = mujoco.MjvCamera()
        self.camera.lookat[:] = [-0.30, -0.01, 0.36]
        self.camera.distance = 1.43
        self.camera.azimuth = 75
        self.camera.elevation = -20
        self.close_camera = mujoco.MjvCamera()
        self.close_camera.lookat[:] = self.center + [0, 0, 0.025]
        self.close_camera.distance = 0.34
        self.close_camera.azimuth = 255
        self.close_camera.elevation = -10
        self.font = ImageFont.truetype("DejaVuSans.ttf", 22)
        self.small = ImageFont.truetype("DejaVuSans.ttf", 19)
        self.title = ImageFont.truetype("DejaVuSans.ttf", 30)
        self.caption = ImageFont.truetype("DejaVuSans.ttf", 17)
        first = np.flatnonzero(self.records[0]["contacts"] > 0)
        self.first_contact_time = (
            float(self.records[0]["time"][first[0]]) if len(first) else None
        )

    def contact_information(self):
        """Return real engine contacts involving the obstacle at this state."""
        return [
            c
            for c in self.data.contact
            if self.obstacle in (int(c.geom1), int(c.geom2)) and c.dist <= 0
        ]

    def nearest_surfaces(self, q):
        """Compute the same modeled-link clearance used by the controller."""
        distances, _, capsules = self.geometry.clearance(
            q, self.center, self.radius, False
        )
        i = int(distances.argmin())
        a, b, r, _, gid = capsules[i]
        segment = b - a
        denom = segment @ segment
        t = np.clip((self.center - a) @ segment / denom, 0, 1) if denom > 0 else 0.0
        p = a + t * segment
        normal = (p - self.center) / max(np.linalg.norm(p - self.center), 1e-12)
        # Both points lie on the modeled shape surfaces, not their centers.
        return distances[i], p - r * normal, self.center + self.radius * normal, gid

    def annotate_geometry(self, contacts, closest_gid, panel):
        """Highlight only genuinely colliding bodies, or the closest safe cap."""
        self.model.geom_rgba[:] = self.original_rgba
        self.model.geom_matid[:] = self.original_matid
        if contacts:
            for contact in contacts:
                gid = (
                    int(contact.geom2)
                    if int(contact.geom1) == self.obstacle
                    else int(contact.geom1)
                )
                body = int(self.model.geom_bodyid[gid])
                # Red marks the whole contacting body's visual shell and its
                # collision primitive. Contact is determined above, not faked.
                for j in np.flatnonzero(self.model.geom_bodyid == body):
                    self.model.geom_matid[j] = -1
                    self.model.geom_rgba[j] = [0.90, 0.08, 0.06, 1]
        elif panel == 1:
            self.model.geom_matid[closest_gid] = -1
            self.model.geom_rgba[closest_gid] = [0.05, 0.65, 0.45, 1]

    def add_contact_or_gap(self, scene, contacts, surface_link, surface_obstacle):
        """Visualization-only markers for physical contact or a positive gap."""
        if contacts:
            for contact in contacts:
                add_marker(scene, contact.pos, [1.0, 0.95, 0.12, 1], 0.004)
        else:
            add_segment(
                scene, surface_link, surface_obstacle, [0.02, 0.65, 0.38, 1], 0.0008
            )
            add_marker(scene, surface_link, [0.02, 0.65, 0.38, 1], 0.0012)
            add_marker(scene, surface_obstacle, [0.02, 0.65, 0.38, 1], 0.0012)

    def project_closeup_point(self, point):
        """Project a world point into the close-up's 800 x 300 pixel image.

        The mono camera is the average of MuJoCo's two stereo cameras. A
        pinhole projection then uses its forward/up axes and near-plane
        frustum. This lets a 2-D contact ring remain visible even when the
        physical contact point lies just inside compliant collision surfaces.
        The ring is an annotation of engine contact data, never a new contact.
        """
        cameras = self.close_renderer.scene.camera
        position = (cameras[0].pos + cameras[1].pos) / 2
        forward = cameras[0].forward
        up = cameras[0].up
        right = np.cross(forward, up)
        offset = np.asarray(point) - position
        depth = float(offset @ forward)
        if depth <= 0:
            return None
        camera = cameras[0]
        half_height = (camera.frustum_top - camera.frustum_bottom) / 2
        half_width = half_height * 800 / 300
        x = (
            float(offset @ right) * camera.frustum_near / depth - camera.frustum_center
        ) / half_width
        y = (
            float(offset @ up) * camera.frustum_near / depth
            - (camera.frustum_top + camera.frustum_bottom) / 2
        ) / half_height
        pixel = (400 * (1 + x), 150 * (1 - y))
        return pixel if 0 <= pixel[0] < 800 and 0 <= pixel[1] < 300 else None

    def frame(self, t, pause_label=None):
        canvas = Image.new("RGB", (1600, 1120), (248, 250, 252))
        draw = ImageDraw.Draw(canvas)
        draw.text((28, 14), self.title_text, font=self.title, fill=(21, 39, 62))
        draw.text((1400, 19), f"t = {t:.2f} s", font=self.font, fill=(21, 39, 62))
        titles = ["Basic controller", "Designed controller: null-space avoidance"]
        colors = [np.array([0.84, 0.28, 0.10, 1]), np.array([0.02, 0.55, 0.45, 1])]
        for panel, record in enumerate(self.records):
            index = int(np.argmin(np.abs(record["time"] - t)))
            self.data.qpos[:] = record["q"][index]
            self.data.qvel[:] = record["qvel"][index]
            # Re-evaluate only for rendering the recorded physical state.
            # These frames do not replace simulate.py's actual dynamics.
            mujoco.mj_forward(self.model, self.data)
            contacts = self.contact_information()
            gap_m, surface_link, surface_obstacle, closest_gid = self.nearest_surfaces(
                self.data.qpos
            )
            self.annotate_geometry(contacts, closest_gid, panel)
            self.renderer.update_scene(self.data, camera=self.camera)
            decorate(self.renderer.scene, record, index, colors[panel])
            self.add_contact_or_gap(
                self.renderer.scene, contacts, surface_link, surface_obstacle
            )
            image = self.renderer.render()
            canvas.paste(Image.fromarray(image), (panel * 800, 180))
            # The dedicated close-up uses the exact collision primitives
            # from the physical model. This avoids confusing decorative mesh
            # surfaces with the contact geometry that actually generated force.
            self.close_renderer.update_scene(
                self.data, camera=self.close_camera, scene_option=self.close_option
            )
            self.add_contact_or_gap(
                self.close_renderer.scene, contacts, surface_link, surface_obstacle
            )
            close_image = self.close_renderer.render()
            canvas.paste(Image.fromarray(close_image), (panel * 800, 800))
            # Screen-space rings deliberately remain legible across occlusion;
            # their centers are projections of actual engine contact positions.
            for actual_contact in contacts:
                pixel = self.project_closeup_point(actual_contact.pos)
                if pixel is not None:
                    px, py = pixel[0] + panel * 800, pixel[1] + 800
                    draw.ellipse(
                        (px - 10, py - 10, px + 10, py + 10),
                        outline=(30, 30, 30),
                        width=5,
                    )
                    draw.ellipse(
                        (px - 10, py - 10, px + 10, py + 10),
                        outline=(255, 235, 25),
                        width=3,
                    )
            x = panel * 800 + 26
            rgb = tuple(int(255 * c) for c in colors[panel][:3])
            draw.text((x, 64), titles[panel], font=self.font, fill=rgb)
            error = 1000 * np.linalg.norm(
                record["desired"][index] - record["actual"][index]
            )
            gap = 1000 * gap_m
            draw.text(
                (x, 103),
                f"Tracking error: {error:.2f} mm   |   Clearance: {gap:.2f} mm",
                font=self.small,
                fill=(35, 44, 56),
            )
            contact = bool(contacts)
            state = (
                f"CONTACTS: {len(contacts)} | COLLISION"
                if contact
                else "CONTACTS: 0 | NO COLLISION"
            )
            draw.text(
                (x, 139),
                state,
                font=self.small,
                fill=(170, 42, 24) if contact else (0, 112, 80),
            )
            draw.rectangle(
                (panel * 800, 780, panel * 800 + 800, 800), fill=(230, 236, 243)
            )
            draw.text(
                (x, 781),
                "Collision-geometry close-up | "
                + (
                    "Yellow ring: real contact"
                    if contact
                    else "Green line: surface separation"
                ),
                font=self.caption,
                fill=(35, 44, 56),
            )
            if contact:
                draw.rectangle(
                    (panel * 800 + 12, 812, panel * 800 + 346, 846),
                    fill=(255, 232, 228),
                )
                draw.text(
                    (panel * 800 + 23, 818),
                    "PHYSICAL CONTACT DETECTED",
                    font=self.caption,
                    fill=(170, 25, 18),
                )
            else:
                draw.rectangle(
                    (panel * 800 + 12, 812, panel * 800 + 350, 846),
                    fill=(227, 248, 238),
                )
                draw.text(
                    (panel * 800 + 23, 818),
                    f"NO CONTACT | GAP {gap:.2f} mm",
                    font=self.caption,
                    fill=(0, 105, 72),
                )
        # A single key applies identically to both views.
        draw.line((800, 58, 800, 1120), fill=(190, 198, 208), width=2)
        draw.text(
            (30, 1101),
            "Dashed: desired | Colored: actual | Green A / Purple B | Red body: true obstacle contact",
            font=ImageFont.truetype("DejaVuSans.ttf", 16),
            fill=(25, 42, 63),
        )
        if pause_label:
            draw.rectangle((350, 177, 1250, 212), fill=(255, 246, 212))
            draw.text(
                (370, 182),
                pause_label + " (paused replay; simulation time held)",
                font=self.caption,
                fill=(85, 57, 10),
            )
        return canvas

    def close(self):
        self.renderer.close()
        self.close_renderer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot-only", action="store_true")
    parser.add_argument(
        "--scenario",
        type=Path,
        default=ROOT / "scenario.json",
        help="Scenario JSON; does not modify the active configuration.",
    )
    parser.add_argument(
        "--results-dir",
        type=Path,
        default=ROOT / "results",
        help="Directory containing baseline.npz and avoidance.npz.",
    )
    args = parser.parse_args()
    output = args.results_dir
    renderer = ComparisonRenderer(json.loads(args.scenario.read_text()), output)
    try:
        renderer.frame(renderer.snapshot_time).save(
            output / "UR5e_MuJoCo_Comparison.png"
        )
        if args.snapshot_only:
            return
        # Raw RGB frames go directly to ffmpeg. No browser or screen capture
        # is used, and the file contains both synchronized camera views.
        command = [
            "ffmpeg",
            "-y",
            "-f",
            "rawvideo",
            "-vcodec",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1600x1120",
            "-r",
            "30",
            "-i",
            "-",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "fast",
            "-crf",
            "20",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(output / "UR5e_MuJoCo_Comparison.mp4"),
        ]
        with (output / "render_encoding.log").open("w") as log:
            process = subprocess.Popen(command, stdin=subprocess.PIPE, stderr=log)
            try:
                events = {renderer.snapshot_time: "CLOSEST SAFE PASSAGE"}
                if renderer.first_contact_time is not None:
                    events[renderer.first_contact_time] = "FIRST OBSTACLE CONTACT"
                # Insert exact event times among regular video samples, so
                # each pause labels the real event rather than a later frame.
                timeline = sorted(set(np.linspace(0, 6, 181)) | set(events))
                for k, t in enumerate(timeline):
                    process.stdin.write(np.asarray(renderer.frame(float(t))).tobytes())
                    # Freeze a genuine contact state and the closest safe
                    # passage so the physical distinction is easy to inspect.
                    # Repeating frames does not modify any simulated motion.
                    label = events.get(t)
                    if label:
                        paused = np.asarray(renderer.frame(float(t), label)).tobytes()
                        for _ in range(30):
                            process.stdin.write(paused)
                    if k % 30 == 0:
                        print(
                            f"Rendered physical sample {k}/{len(timeline)}", flush=True
                        )
            finally:
                process.stdin.close()
            if process.wait() != 0:
                raise RuntimeError("ffmpeg failed; inspect results/render_encoding.log")
        print(output / "UR5e_MuJoCo_Comparison.mp4", flush=True)
    finally:
        renderer.close()


if __name__ == "__main__":
    main()
