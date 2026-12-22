"""Draw the images used by README.md, from the real simulation.

    python tools/make_readme_assets.py        # writes docs/assets/{banner.png,architecture.png,mission.gif}

Nothing here is a mock-up: the trajectory in the banner and in the animation is the logged run of the
standard waypoint mission (with current, the fixed seed that `run_demo.py` uses), and the diagram shows
the structure described in docs/architecture.md. The images are committed, so this only needs to be run
again when the simulation or the structure changes. Needs numpy, matplotlib and Pillow (installed with
matplotlib).
"""
import sys
from io import BytesIO
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Polygon
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from auv.scenarios import CURRENT, GUST, MISSION_SEEDS, run_mission
from auv.sim import cross_track_error

OUT = Path(__file__).resolve().parent.parent / "docs" / "assets"

BG, PANEL, EDGE = "#0b1220", "#131d33", "#2a3a5c"
TEXT, MUTED = "#e8eef8", "#8fa1bf"
BLUE, CYAN, AMBER, RED = "#4da3ff", "#3dd6c0", "#f5a524", "#ff6b6b"
plt.rcParams["font.family"] = ["Inter", "DejaVu Sans"]


def mission():
    """The logged standard mission with current, and its planned path."""
    log, path, cte, summary = run_mission(CURRENT, GUST, seed=MISSION_SEEDS["current"])
    return log, path, cte, summary


def pixel_axes(width, height, dpi=100):
    fig = plt.figure(figsize=(width / dpi, height / dpi), dpi=dpi, facecolor=BG)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, width)
    ax.set_ylim(height, 0)
    ax.axis("off")
    return fig, ax


def box(ax, x, y, w, h, fc=PANEL, ec=EDGE, lw=1.6, radius=14, ls="-", z=2):
    p = FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={radius}", fc=fc, ec=ec,
                       lw=lw, ls=ls, zorder=z)
    ax.add_patch(p)
    return p


def chips(fig, ax, x, y, labels, size=13.5, gap=12, fc=PANEL, ec=EDGE, color=TEXT):
    """A row of rounded labels starting at pixel (x, y); returns the x where the row ends."""
    renderer = fig.canvas.get_renderer()
    for label in labels:
        t = ax.text(x + 14, y, label, color=color, fontsize=size, va="center", ha="left", zorder=5)
        bb = t.get_window_extent(renderer)
        w = bb.width + 28
        box(ax, x, y - 19, w, 38, fc=fc, ec=ec, lw=1.2, radius=19, z=4)
        x += w + gap
    return x


def arrow(ax, p0, p1, color=MUTED, lw=2.2, style="-|>", ls="-", rad=0.0, z=3):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=18, color=color, lw=lw,
                                 ls=ls, connectionstyle=f"arc3,rad={rad}", zorder=z, shrinkA=0, shrinkB=0))


def banner(log, path):
    W, H = 1600, 430
    fig, ax = pixel_axes(W, H)
    # soft glow behind the figure
    ax.add_patch(Polygon([[W, 0], [W * 0.55, 0], [W, H]], fc="#10213f", ec="none", zorder=0))

    ax.text(70, 120, "MODULAR", color=TEXT, fontsize=52, fontweight="bold", va="center")
    renderer = fig.canvas.get_renderer()
    t = ax.text(70, 120, "MODULAR", fontsize=52, fontweight="bold", alpha=0)
    w = t.get_window_extent(renderer).width
    ax.text(70 + w + 22, 120, "AUV CONTROL", color=BLUE, fontsize=52, fontweight="bold", va="center")
    ax.text(72, 188, "Guidance. Navigation. Control.", color=CYAN, fontsize=25, va="center")
    ax.text(72, 240, "A control stack for a small ROV/AUV: 6-DOF simulation, a Python and C++ control core,",
            color=TEXT, fontsize=14.5, va="center")
    ax.text(72, 268, "and reproducible validation.", color=TEXT, fontsize=14.5, va="center")
    chips(fig, ax, 70, 322, ["6-DOF dynamics", "Cascaded PID", "LOS guidance"])
    chips(fig, ax, 70, 370, ["8-thruster allocation", "C++ control core"])
    ax.text(72, 410, "Simulation-stage project. Hardware integration is not implemented yet.",
            color=MUTED, fontsize=12, style="italic", va="center")

    # the real trajectory, top view: East y to the right, North x up (as in run_demo.py)
    pw, ph = 470, 380
    px, py = W - pw - 60, (H - ph) / 2
    box(ax, px, py, pw, ph, fc="#0e1730", ec=EDGE, radius=18, z=1)
    inner = fig.add_axes([(px + 40) / W, 1 - (py + ph - 34) / H, (pw - 70) / W, (ph - 80) / H], facecolor="none")
    inner.plot(path[:, 1], path[:, 0], ls="--", color=MUTED, lw=1.4, zorder=1)
    inner.plot(log["eta"][:, 1], log["eta"][:, 0], color=BLUE, lw=2.4, zorder=2)
    inner.scatter(path[1:, 1], path[1:, 0], s=70, color=AMBER, zorder=3, ec=BG, lw=1.2)
    inner.scatter(path[:1, 1], path[:1, 0], s=70, color=CYAN, zorder=3, ec=BG, lw=1.2, marker="s")
    inner.set_aspect("equal")
    inner.set_xlim(-1.5, 9.5)
    inner.set_ylim(-1.5, 9.5)
    inner.axis("off")
    ax.text(px + 22, py + 26, "Waypoint mission, top view", color=TEXT, fontsize=12.5, va="center", fontweight="bold")
    ax.text(px + pw - 22, py + 26, "real simulation run", color=MUTED, fontsize=11, va="center", ha="right")
    ax.text(px + pw / 2, py + ph - 16, "dashed: planned path   blue: trajectory (0.18 m/s current)",
            color=MUTED, fontsize=10.5, va="center", ha="center")
    fig.savefig(OUT / "banner.png", dpi=100, facecolor=BG)
    plt.close(fig)


def architecture():
    W, H = 1600, 760
    fig, ax = pixel_axes(W, H)
    ax.text(60, 52, "One control step", color=TEXT, fontsize=22, fontweight="bold", va="center")
    ax.text(60, 86, "Each part talks to the others only through small data objects (docs/architecture.md)",
            color=MUTED, fontsize=13, va="center")

    y0, h = 170, 170
    nodes = [("Guidance", "line of sight to\n3-D waypoints", 60, 240),
             ("Controller", "cascaded PID:\ndepth, heading,\nattitude, speed", 430, 270),
             ("Allocator", "pseudo-inverse,\nsaturation scaling", 830, 260)]
    for title, sub, x, w in nodes:
        box(ax, x, y0, w, h, ec=BLUE)
        ax.text(x + w / 2, y0 + 46, title, color=TEXT, fontsize=19, fontweight="bold", ha="center", va="center")
        ax.text(x + w / 2, y0 + 108, sub, color=MUTED, fontsize=13, ha="center", va="center", linespacing=1.5)
    # vehicle interface with the two implementations
    vx, vw = 1220, 320
    box(ax, vx, y0 - 30, vw, h + 60, ec=BLUE)
    ax.text(vx + vw / 2, y0 - 2 + 8, "VehicleInterface", color=TEXT, fontsize=18, fontweight="bold", ha="center", va="center")
    box(ax, vx + 22, y0 + 40, vw - 44, 52, fc="#0f3b36", ec=CYAN, radius=10, z=3)
    ax.text(vx + vw / 2, y0 + 66, "SimulatedVehicle   (done)", color=CYAN, fontsize=14, fontweight="bold", ha="center", va="center", zorder=5)
    box(ax, vx + 22, y0 + 108, vw - 44, 52, fc=BG, ec=MUTED, radius=10, ls=(0, (5, 4)), z=3)
    ax.text(vx + vw / 2, y0 + 134, "RealVehicle   (planned)", color=MUTED, fontsize=13.5, ha="center", va="center", zorder=5)

    # forward arrows with their data
    for (x0, x1, label) in [(300, 430, "Reference\ndepth, heading,\nsurge, sway"),
                            (700, 830, "\u03c4\n3 forces,\n3 moments"),
                            (1090, 1220, "u\n8 thruster\nforces [N]")]:
        arrow(ax, (x0 + 4, y0 + h / 2), (x1 - 4, y0 + h / 2), color=BLUE)
        ax.text((x0 + x1) / 2, y0 + h / 2 - 62, label, color=MUTED, fontsize=11, ha="center", va="center", linespacing=1.35)

    # feedback path through the depth Kalman filter
    ky, kh = 470, 78
    box(ax, 690, ky, 420, kh, ec=AMBER)
    ax.text(900, ky + 28, "Depth Kalman filter", color=TEXT, fontsize=16, fontweight="bold", ha="center", va="center")
    ax.text(900, ky + 56, "replaces the measured depth by the estimate", color=MUTED, fontsize=11.5, ha="center", va="center")
    fb = dict(color=AMBER, lw=2.0)
    ax.plot([1380, 1380, 1110], [y0 + h + 30, ky + kh / 2, ky + kh / 2], **fb, zorder=3)
    ax.plot([690, 180], [ky + kh / 2, ky + kh / 2], **fb, zorder=3)
    arrow(ax, (565, ky + kh / 2), (565, y0 + h + 4), color=AMBER, lw=2.0)
    arrow(ax, (180, ky + kh / 2), (180, y0 + h + 4), color=AMBER, lw=2.0)
    ax.text(1245, ky + kh / 2 - 52, "Measurement\nt, position and angles,\nbody velocities", color=AMBER, fontsize=11,
            ha="center", va="center", linespacing=1.35)

    # implementation tags under each box
    def tag(x, y, text, cpp=True):
        ec, fc, col = (CYAN, "#0f3b36", CYAN) if cpp else (AMBER, "#3b2a0a", AMBER)
        w = 22 + 8.4 * len(text)
        box(ax, x - w / 2, y - 14, w, 28, fc=fc, ec=ec, lw=1.2, radius=14, z=4)
        ax.text(x, y, text, color=col, fontsize=11, ha="center", va="center", zorder=5, fontweight="bold")
    for x in (180, 565, 960):
        tag(x, y0 + h + 62 if False else y0 - 24, "Python + C++")
    tag(900, ky + kh + 26, "Python only (not yet in C++)", cpp=False)
    tag(vx + vw / 2 + 60, y0 + h + 52, "Python simulator", cpp=False)

    # parity band
    box(ax, 60, 625, 1480, 95, fc="#0e1730", ec=EDGE, radius=16)
    ax.text(90, 654, "Two implementations, one behaviour", color=TEXT, fontsize=15.5, fontweight="bold", va="center")
    ax.text(90, 690, "Python and C++ replay the same logged inputs and must agree to 1e-9 (measured: about 1e-14); "
                     "over 20 seeds the closed loops agree to rounding error.", color=MUTED, fontsize=12.5, va="center")
    fig.savefig(OUT / "architecture.png", dpi=100, facecolor=BG)
    plt.close(fig)


def mission_gif(log, path, step=10, fps=25):
    t = log["t"]
    eta = log["eta"]
    cte = cross_track_error(eta[:, :2], path[:, :2])
    idx = list(range(0, len(t), step)) + [len(t) - 1]
    size = 6.0
    frames = []
    for k in idx:
        fig = plt.figure(figsize=(size, size), dpi=90, facecolor=BG)
        ax = fig.add_axes([0.1, 0.15, 0.84, 0.70], facecolor=PANEL)
        for s in ax.spines.values():
            s.set_color(EDGE)
        ax.tick_params(colors=MUTED, labelsize=8)
        ax.grid(color=EDGE, alpha=0.5, lw=0.6)
        ax.plot(path[:, 1], path[:, 0], ls="--", color=MUTED, lw=1.3, zorder=1)
        ax.plot(eta[: k + 1, 1], eta[: k + 1, 0], color=BLUE, lw=2.2, zorder=2)
        ax.scatter(path[1:, 1], path[1:, 0], s=60, color=AMBER, zorder=3, ec=BG, lw=1)
        for n, (x, y) in enumerate(path[1:, :2], start=1):
            ax.text(y + 0.28, x + 0.28, str(n), color=AMBER, fontsize=9, fontweight="bold")
        ax.scatter(path[:1, 1], path[:1, 0], s=110, marker="s", color="none", ec=CYAN, lw=1.4, zorder=3)
        ax.text(path[0, 1] + 0.28, path[0, 0] - 0.75, "start", color=CYAN, fontsize=8.5)
        psi = eta[k, 5]
        body = np.array([[0.55, 0.0], [-0.35, 0.28], [-0.2, 0.0], [-0.35, -0.28]])  # (forward, right)
        east = eta[k, 1] + body[:, 0] * np.sin(psi) + body[:, 1] * np.cos(psi)
        north = eta[k, 0] + body[:, 0] * np.cos(psi) - body[:, 1] * np.sin(psi)
        ax.add_patch(Polygon(np.column_stack([east, north]), fc=CYAN, ec=BG, lw=0.8, zorder=4))
        ax.set_aspect("equal")
        ax.set_xlim(-1.5, 9.5)
        ax.set_ylim(-1.5, 9.5)
        ax.set_xlabel("East y [m]", color=MUTED, fontsize=9)
        ax.set_ylabel("North x [m]", color=MUTED, fontsize=9)
        fig.text(0.1, 0.93, "Waypoint mission, top view", color=TEXT, fontsize=13, fontweight="bold")
        fig.text(0.1, 0.885, f"t = {t[k]:5.1f} s     cross-track error = {cte[k]:.2f} m     depth = {eta[k, 2]:.2f} m",
                 color=CYAN, fontsize=10, family="DejaVu Sans Mono")
        fig.text(0.1, 0.02, "Python simulation, 0.18 m/s current + gusts + sensor noise, 5x speed",
                 color=MUTED, fontsize=8.5, style="italic")
        buf = BytesIO()
        fig.savefig(buf, format="png", facecolor=BG)
        plt.close(fig)
        buf.seek(0)
        frames.append(Image.open(buf).convert("RGB"))
    pal = [f.quantize(colors=48, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE) for f in frames]
    durations = [int(1000 / fps)] * (len(pal) - 1) + [2500]   # hold the last frame
    pal[0].save(OUT / "mission.gif", save_all=True, append_images=pal[1:], duration=durations, loop=0,
                optimize=True, disposal=1)
    return len(pal)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    log, path, cte, summary = mission()
    print("mission:", {k: round(v, 3) for k, v in summary.items()})
    banner(log, path)
    architecture()
    n = mission_gif(log, path)
    for f in ("banner.png", "architecture.png", "mission.gif"):
        print(f"{f}: {(OUT / f).stat().st_size / 1024:.0f} KiB")
    print("gif frames:", n)
