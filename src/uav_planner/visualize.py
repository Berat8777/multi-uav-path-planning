"""Filo planlarının animasyonu ve önce/sonra karşılaştırma görseli."""

from __future__ import annotations

import itertools
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.axes import Axes
from matplotlib.patches import Circle, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from uav_planner.multi_uav import FleetPlan
from uav_planner.world import Box, Cylinder, FloatArray, World

UAV_COLORS = ("#257de0", "#f47230", "#00b894", "#6a4ce2", "#ee7fac")
BUILDING, ZONE, TERRAIN = "#8b929c", "#d64545", "Greens"
INK, MUTED, GRID = "#191919", "#666666", "#e5e5e5"


def animate(
    world: World, plan: FleetPlan, path: Path, title: str, frames: int = 110, fps: int = 14
) -> None:
    """Uçuşu GIF olarak yazar: solda 3 boyutlu görünüm, sağda üstten görünüm."""
    end = max((p.trajectory.arrival_time for p in plan.plans if p.trajectory), default=0.0)
    times = np.linspace(0.0, end, frames)
    tracks = [None if p.trajectory is None else p.trajectory.positions(times) for p in plan.plans]

    figure = plt.figure(figsize=(11, 5.4), facecolor="white")
    # computed_zorder=False: yollar ve engeller, arazinin arkasında kaybolmadan verilen
    # sırayla çizilir.
    space = figure.add_axes((-0.02, -0.02, 0.60, 0.95), projection="3d", computed_zorder=False)
    top = figure.add_axes((0.625, 0.11, 0.365, 0.76))
    _draw_world_3d(space, world)
    _draw_world_from_above(top, world)

    artists = []
    for uav, color, track in zip(plan.plans, itertools.cycle(UAV_COLORS), tracks, strict=False):
        if track is None:
            continue
        goal = uav.trajectory.points[-1]
        space.plot(*goal[:, None], "*", color=color, markersize=12, zorder=10)
        top.plot(*goal[:2], "*", color=color, markersize=14, markeredgecolor="white", zorder=5)
        artists.append(
            (
                track,
                space.plot([], [], [], color=color, linewidth=2, zorder=10)[0],
                space.plot([], [], [], "o", color=color, markersize=8, zorder=11)[0],
                space.plot([], [], [], color=color, linewidth=0.8, alpha=0.6, zorder=9)[0],
                top.plot([], [], color=color, linewidth=2, zorder=4)[0],
                top.plot([], [], "o", color=color, markersize=9, markeredgecolor="white",
                         zorder=6, label=uav.name)[0],
            )
        )  # fmt: skip
    top.legend(loc="lower right", fontsize=9, framealpha=0.9)
    figure.text(0.02, 0.95, f"Senaryo: {title}", fontsize=13, color=INK, weight="bold", va="center")
    status = figure.text(0.98, 0.95, "", fontsize=11, color=MUTED, ha="right", va="center")
    separations = _separation_over_time(plan, times)

    def update(frame: int) -> None:
        for track, trail, body, stem, trail_top, body_top in artists:
            flown, here = track[: frame + 1], track[frame]
            trail.set_data_3d(*flown.T)
            body.set_data_3d(*here[:, None])
            ground = 0.0 if world.terrain is None else float(world.terrain.height_at(*here[:2]))
            stem.set_data_3d([here[0]] * 2, [here[1]] * 2, [ground, here[2]])
            trail_top.set_data(*flown[:, :2].T)
            body_top.set_data(*here[:2, None])
        text = f"t = {times[frame]:.0f} s"
        if math.isfinite(separations[frame]):
            text += f"   en yakın iki İHA arası {separations[frame]:.0f} m"
        status.set_text(text)

    # Son kare biraz ekranda kalsın.
    sequence = [*range(frames), *[frames - 1] * fps]
    animation = FuncAnimation(figure, update, frames=sequence, blit=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    animation.save(path, writer=PillowWriter(fps=fps), dpi=80)
    plt.close(figure)


def compare(
    world: World, before: FleetPlan, after: FleetPlan, min_separation: float, path: Path
) -> None:
    """Habersiz ve rezervasyonlu planı, en tehlikeli anda yan yana çizer."""
    end = max(p.trajectory.arrival_time for f in (before, after) for p in f.plans if p.trajectory)
    times = np.arange(0.0, end + 0.05, 0.05)
    distances = [_separation_over_time(plan, times) for plan in (before, after)]
    moment = times[int(np.nanargmin(distances[0]))]

    figure = plt.figure(figsize=(12, 10.5), facecolor="white")
    grid = figure.add_gridspec(3, 2, height_ratios=(3.4, 1.2, 1.5), hspace=0.38, wspace=0.16)
    for column, (plan, name) in enumerate(
        ((before, "Önce: her İHA habersiz planlandı"), (after, "Sonra: zaman-uzay rezervasyonu"))
    ):
        top, side = figure.add_subplot(grid[0, column]), figure.add_subplot(grid[1, column])
        _draw_world_from_above(top, world)
        for uav, color in zip(plan.plans, itertools.cycle(UAV_COLORS), strict=False):
            if uav.trajectory is None:
                continue
            points, here = uav.trajectory.points, uav.trajectory.positions([moment])[0]
            for axis, vertical in ((top, 1), (side, 2)):
                axis.plot(points[:, 0], points[:, vertical], color=color, linewidth=2, zorder=4)
                axis.plot(
                    here[0], here[vertical], "o", color=color, markersize=11,
                    markeredgecolor="white", markeredgewidth=2, zorder=6, label=uav.name,
                )  # fmt: skip
        smallest = f"{plan.min_separation:.1f}".replace(".", ",")
        top.set_title(
            f"{name}\nuçuş boyunca en küçük mesafe {smallest} m", loc="left", fontsize=12, color=INK
        )
        top.legend(loc="lower right", fontsize=9)
        side.set(
            xlim=(world.lower[0], world.upper[0]), ylim=(world.lower[2] - 5, world.upper[2] + 5)
        )
        side.set_title("Yandan: irtifa", loc="left", fontsize=10, color=MUTED)
        _style(side, "x (m)", "irtifa (m)")

    chart = figure.add_subplot(grid[2, :])
    for values, color, name in zip(distances, (ZONE, "#257de0"), ("önce", "sonra"), strict=True):
        chart.plot(times, values, color=color, linewidth=2, label=name)
    chart.axhline(min_separation, color=MUTED, linewidth=1.5, linestyle=(0, (6, 4)))
    chart.text(
        times[-1], min_separation + 4, f"izin verilen en küçük: {min_separation:g} m",
        ha="right", color=MUTED, fontsize=10,
    )  # fmt: skip
    chart.axvline(moment, color=GRID, linewidth=2, zorder=0)
    chart.set(xlim=(0, times[-1]), ylim=(0, None))
    when = f"{moment:.1f}".replace(".", ",")
    chart.set_title(
        f"En yakın iki İHA arasındaki mesafe (üstteki görüntüler t = {when} s anıdır)",
        loc="left", fontsize=12, color=INK,
    )  # fmt: skip
    chart.legend(loc="upper center", fontsize=10)
    _style(chart, "zaman (s)", "mesafe (m)")
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=90, bbox_inches="tight")
    plt.close(figure)


def _separation_over_time(plan: FleetPlan, times: FloatArray) -> FloatArray:
    """Her anda havadaki en yakın iki İHA arasındaki uzaklık. İki İHA yoksa sonsuz."""
    tracks = [p.trajectory.positions(times) for p in plan.plans if p.trajectory is not None]
    smallest = np.full(len(times), np.inf)
    for a, b in itertools.combinations(tracks, 2):
        smallest = np.fmin(smallest, np.linalg.norm(a - b, axis=1))
    return smallest


# --- Çizim parçaları -------------------------------------------------------


def _draw_world_from_above(axis: Axes, world: World) -> None:
    width, depth = world.upper[:2]
    if world.terrain is not None:
        x, y = np.linspace(0, width, 151), np.linspace(0, depth, 151)
        heights = world.terrain.height_at(*np.meshgrid(x, y, indexing="ij"))
        levels = np.linspace(5, max(10.0, float(heights.max())), 8)
        axis.contourf(x, y, heights.T, levels=levels, cmap=TERRAIN, alpha=0.6, zorder=1)
    for obstacle in world.obstacles:
        if isinstance(obstacle, Box):
            corner, size = obstacle.lower[:2], np.subtract(obstacle.upper, obstacle.lower)
            axis.add_patch(Rectangle(corner, size[0], size[1], color=BUILDING, zorder=2))
        else:
            axis.add_patch(
                Circle(obstacle.center, obstacle.radius, facecolor=ZONE, alpha=0.35, zorder=2)
            )
    axis.set(xlim=(0, width), ylim=(0, depth), aspect="equal")
    _style(axis, "x (m)", "y (m)")


def _style(axis: Axes, x_label: str, y_label: str) -> None:
    axis.set_xlabel(x_label, color=MUTED)
    axis.set_ylabel(y_label, color=MUTED)
    axis.tick_params(colors=MUTED, labelsize=9)
    axis.grid(color=GRID, linewidth=1)
    axis.set_axisbelow(True)
    for name, spine in axis.spines.items():
        spine.set_visible(name in ("left", "bottom"))
        spine.set_color("#d0d0d0")


def _draw_world_3d(axis, world: World) -> None:
    width, depth, ceiling = world.upper
    if world.terrain is not None:
        x, y = np.linspace(0, width, 41), np.linspace(0, depth, 41)
        grid_x, grid_y = np.meshgrid(x, y, indexing="ij")
        heights = world.terrain.height_at(grid_x, grid_y)
        axis.plot_surface(
            grid_x, grid_y, heights, cmap=TERRAIN, vmin=-15, vmax=heights.max() * 1.4,
            linewidth=0, antialiased=False, alpha=1.0, rcount=40, ccount=40, zorder=1,
        )  # fmt: skip
    for obstacle in world.obstacles:
        color, alpha = (BUILDING, 0.8) if isinstance(obstacle, Box) else (ZONE, 0.18)
        axis.add_collection3d(
            Poly3DCollection(_faces(obstacle, ceiling), facecolor=color, alpha=alpha, zorder=3)
        )
    axis.set(xlim=(0, width), ylim=(0, depth), zlim=(0, ceiling))
    axis.set_box_aspect((width, depth, 0.32 * max(width, depth)), zoom=1.08)
    axis.view_init(elev=38, azim=-62)
    axis.tick_params(colors=MUTED, labelsize=7)
    axis.set_xlabel("x (m)", color=MUTED, fontsize=8)
    axis.set_ylabel("y (m)", color=MUTED, fontsize=8)
    axis.set_zticks([z for z in (0, 50, 100, 150) if z <= ceiling])
    note = "dikey eksen: irtifa (m)"
    axis.text2D(0.04, 0.82, note, transform=axis.transAxes, color=MUTED, fontsize=8)


def _faces(obstacle: Box | Cylinder, ceiling: float) -> list[list[tuple[float, float, float]]]:
    """Engelin yan yüzleri ve üst yüzü. Uçuş tavanından yukarısı çizilmez."""
    if isinstance(obstacle, Box):
        (x0, y0, low), (x1, y1, high) = obstacle.lower, obstacle.upper
        ring = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    else:
        (cx, cy), low, high = obstacle.center, obstacle.z_min, obstacle.z_max
        angles = np.linspace(0, 2 * math.pi, 33)[:-1]
        ring = [
            (cx + obstacle.radius * math.cos(a), cy + obstacle.radius * math.sin(a)) for a in angles
        ]
    high = min(high, ceiling)
    sides = [
        [(*p, low), (*q, low), (*q, high), (*p, high)]
        for p, q in zip(ring, ring[1:] + ring[:1], strict=True)
    ]
    return [*sides, [(*p, high) for p in ring]]
