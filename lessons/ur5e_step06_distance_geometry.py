"""Step 6: Find the clearance between a capsule and a spherical obstacle.

Run the numerical example:
    python ur5e_step06_distance_geometry.py
Optionally save a geometric illustration (requires Matplotlib):
    python ur5e_step06_distance_geometry.py --plot

All points are three-component vectors in ONE common coordinate frame.
Distances are in meters. A capsule is a line segment thickened by a radius;
it includes hemispherical ends and is an approximation to a robot link.

This step is a generic geometry primitive, not yet a whole-UR5e collision
model. Capsule centerlines/radii must be fitted to the selected robot model;
connecting DH origins without checking physical geometry is insufficient.
"""

import argparse
from pathlib import Path

import numpy as np


def _point3(value, name):
    """Normalize and validate a finite three-dimensional point."""
    point = np.asarray(value, dtype=float)
    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError(f"{name} must contain three finite coordinates.")
    return point


def closest_point_on_segment(a, b, point):
    """Return the closest segment point and its clipped interpolation factor.

    Every point on the segment is a+t*(b-a), with 0 <= t <= 1. Projection
    onto the infinite line first gives t=dot(point-a,b-a)/dot(b-a,b-a).
    Clipping t selects endpoint a or b when that projection lies outside
    the segment. Otherwise it gives the perpendicular projection.

    For a zero-length segment the closest point is a and we return t=0.
    The returned point is on the capsule's CENTERLINE, not on its surface.
    """
    a = _point3(a, "a")
    b = _point3(b, "b")
    point = _point3(point, "point")
    segment = b - a
    length_squared = float(segment @ segment)
    if length_squared == 0.0:
        return a.copy(), 0.0

    # @ between 1-D arrays is a dot product, yielding a scalar. t is
    # dimensionless because both numerator and denominator have units m^2.
    t_line = float((point - a) @ segment) / length_squared
    t = float(np.clip(t_line, 0.0, 1.0))
    closest = a + t * segment
    return closest, t


def capsule_sphere_clearance(a, b, capsule_radius, center, sphere_radius):
    """Return a signed collision margin for this pair of geometric shapes.

    clearance = distance(sphere center, closest centerline point)
                - capsule_radius - sphere_radius.

    Positive means disjoint, zero means contact, and negative means overlap.
    When the sphere center lies inside the capsule, this negative collision
    margin need not equal the minimum translation required to separate the
    bodies; it still detects overlap correctly. We do not compute a surface
    normal here, so a zero centerline distance does not divide by zero.
    """
    if not np.isfinite(capsule_radius) or capsule_radius < 0:
        raise ValueError("capsule_radius must be nonnegative and finite.")
    if not np.isfinite(sphere_radius) or sphere_radius < 0:
        raise ValueError("sphere_radius must be nonnegative and finite.")
    center = _point3(center, "center")
    closest, _ = closest_point_on_segment(a, b, center)
    return float(np.linalg.norm(center - closest) - capsule_radius - sphere_radius)


def plot_example(a, b, radius, center, obstacle_radius, output):
    """Draw an exact planar cross-section of the example capsule and sphere."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    # This illustration is specialized to the horizontal, z=0 example below.
    # The numerical functions above support arbitrary 3-D configurations.
    closest, t = closest_point_on_segment(a, b, center)
    gap = capsule_sphere_clearance(a, b, radius, center, obstacle_radius)
    fig, ax = plt.subplots(figsize=(9, 5), layout="constrained")
    plt.rcParams.update({"pdf.fonttype": 42, "ps.fonttype": 42})
    body_color = "#D8E6F3"
    edge_color = "#17365D"

    # A rectangle and two equal circles fill the horizontal capsule. Draw
    # its outline separately so interior construction edges stay invisible.
    ax.add_patch(
        Rectangle(
            (a[0], -radius),
            b[0] - a[0],
            2 * radius,
            facecolor=body_color,
            edgecolor="none",
        )
    )
    for endpoint in [a, b]:
        ax.add_patch(
            Circle(endpoint[:2], radius, facecolor=body_color, edgecolor="none")
        )
    theta_left = np.linspace(np.pi / 2, 3 * np.pi / 2, 100)
    theta_right = np.linspace(-np.pi / 2, np.pi / 2, 100)
    ax.plot(
        a[0] + radius * np.cos(theta_left),
        radius * np.sin(theta_left),
        color=edge_color,
        lw=1.6,
    )
    ax.plot(
        b[0] + radius * np.cos(theta_right),
        radius * np.sin(theta_right),
        color=edge_color,
        lw=1.6,
    )
    ax.plot([a[0], b[0]], [radius, radius], color=edge_color, lw=1.6)
    ax.plot([a[0], b[0]], [-radius, -radius], color=edge_color, lw=1.6)
    ax.plot(
        [a[0], b[0]], [0, 0], "--", color=edge_color, lw=1.1, label="Link centerline"
    )
    ax.add_patch(
        Circle(
            center[:2],
            obstacle_radius,
            facecolor="#F7D6BF",
            edgecolor="#B45416",
            lw=1.6,
            label="Spherical obstacle (section)",
        )
    )

    # The dashed normal goes from the closest centerline point to the sphere
    # center. The double arrow shows only the gap between shape surfaces.
    ax.plot(
        [closest[0], center[0]], [closest[1], center[1]], "--", color="0.35", lw=1.1
    )
    ax.scatter(
        [a[0], b[0], closest[0], center[0]],
        [a[1], b[1], closest[1], center[1]],
        s=28,
        color=edge_color,
        zorder=5,
    )
    ax.annotate("a", a[:2], xytext=(-4, -23), textcoords="offset points", fontsize=12)
    ax.annotate("b", b[:2], xytext=(-4, -23), textcoords="offset points", fontsize=12)
    ax.annotate(
        r"$p_c$", closest[:2], xytext=(8, -19), textcoords="offset points", fontsize=12
    )
    ax.annotate("c", center[:2], xytext=(8, 3), textcoords="offset points", fontsize=12)
    surface_low = closest[1] + radius
    surface_high = center[1] - obstacle_radius
    arrow_x = closest[0] - 0.035
    for height in [surface_low, surface_high]:
        ax.plot([arrow_x - 0.003, closest[0]], [height, height], color="0.5", lw=0.7)
    ax.annotate(
        "",
        xy=(arrow_x, surface_high),
        xytext=(arrow_x, surface_low),
        arrowprops={"arrowstyle": "<->", "color": "#007A57", "lw": 1.7},
    )
    ax.text(
        arrow_x - 0.01,
        (surface_high + surface_low) / 2,
        f"Clearance\n{1000*gap:.0f} mm",
        ha="right",
        va="center",
        color="#006A4D",
        fontsize=11,
    )
    ax.text(0.35, 0.18, f"Projection factor\nt = {t:.2f}", fontsize=11, ha="center")
    ax.set(
        xlim=(-0.05, 0.45),
        ylim=(-0.065, 0.255),
        xlabel="X [m]",
        ylabel="Y [m]",
        title="Closest-point geometry | Capsule and spherical obstacle",
    )
    ax.set_aspect("equal", adjustable="box")
    ax.xaxis.label.set_size(12)
    ax.yaxis.label.set_size(12)
    ax.title.set_size(13)
    ax.tick_params(labelsize=10)
    ax.grid(True, color="0.88", lw=0.6)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_linewidth(1.0)
        spine.set_color("black")
    ax.legend(loc="upper left", fontsize=9)
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=220)
    plt.close(fig)


def main():
    """Demonstrate an interior projection and a positive 50 mm clearance."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    a = np.array([0.0, 0.0, 0.0])
    b = np.array([0.4, 0.0, 0.0])
    center = np.array([0.2, 0.15, 0.0])
    radius = 0.02
    obstacle_radius = 0.08
    closest, t = closest_point_on_segment(a, b, center)
    clearance = capsule_sphere_clearance(a, b, radius, center, obstacle_radius)
    print("Closest centerline point [m]:", closest)
    print("Clipped projection factor:", t)
    print("Capsule radius [m]:", radius)
    print("Obstacle radius [m]:", obstacle_radius)
    print("Signed clearance [mm]:", 1000 * clearance)
    print("State:", "CLEAR" if clearance > 0 else "CONTACT OR OVERLAP")
    if args.plot:
        output = Path("UR5e_Closest_Point_Geometry.png")
        plot_example(a, b, radius, center, obstacle_radius, output)
        print("Figure:", output.resolve())


if __name__ == "__main__":
    main()
