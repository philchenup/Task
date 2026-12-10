#!/usr/bin/env python3
"""Multilayer weld design for a V-groove.

Python port of the Octave planner written by Maggie XU, 29 Oct 2020.
The layer count and the side-to-center bead order follow that script.
Bead cross-sections are parallelograms on the groove walls and a
trapezoid in the middle. Each layer is welded from the left wall toward
the center, then from the right wall toward the center, then the center.

The groove is symmetric. ``beta`` is the half-angle in degrees, so the
included angle is ``2 * beta``. The root gap ``g`` is the opening at
y = 0, from x = -g/2 to x = g/2.

Requires numpy and matplotlib.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon


LEFT_COLOR = "#4C78A8"
RIGHT_COLOR = "#F58518"
CENTER_COLOR = "#54A24B"
GROOVE_COLOR = "#222222"


@dataclass(frozen=True)
class WeldPoint:
    """One torch aim in weld order.

    ``(x, y)`` is the aim on the surface the bead is laid onto, in mm.
    ``(dx, dy)`` is the pose arrow, also in mm. It is not a unit vector:
    its length is half the nominal bead width, matching the Octave plot.
    """

    sequence: int
    layer: int
    side: str
    x: float
    y: float
    dx: float
    dy: float

    @property
    def angle_from_vertical_deg(self) -> float:
        """Positive when the torch leans toward +x."""
        return math.degrees(math.atan2(self.dx, self.dy))


@dataclass(frozen=True)
class Bead:
    layer: int
    side: str
    polygon: tuple[tuple[float, float], ...]
    aim_x: float
    aim_y: float
    dx: float
    dy: float


@dataclass(frozen=True)
class WeldPlan:
    thickness: float
    half_angle_deg: float
    root_gap: float
    bead_thickness: float
    bead_width: float
    layer_count: int
    beads_per_layer: tuple[int, ...]
    points: tuple[WeldPoint, ...]
    beads: tuple[Bead, ...]

    def pose_array(self) -> np.ndarray:
        """Weld-order poses, shape (n, 4): x, y, dx, dy."""
        if not self.points:
            return np.zeros((0, 4))
        return np.array(
            [[p.x, p.y, p.dx, p.dy] for p in self.points], dtype=float
        )


def matlab_round(value: float) -> int:
    """Round half away from zero, as MATLAB and Octave do."""
    if value >= 0.0:
        return int(math.floor(value + 0.5))
    return int(math.ceil(value - 0.5))


def _layer_width(layer_index: int, tan_beta: float, bead_thickness: float, root_gap: float) -> float:
    """Groove width at the top of ``layer_index``. Index 0 is the root gap."""
    return 2.0 * tan_beta * bead_thickness * layer_index + root_gap


def _bead_count(layer_index: int, tan_beta: float, bead_thickness: float, root_gap: float) -> int:
    """Beads in one layer: mean of this width and the width below, over the root bead."""
    denom = _layer_width(1, tan_beta, bead_thickness, root_gap) + root_gap
    numer = _layer_width(layer_index, tan_beta, bead_thickness, root_gap)
    numer += _layer_width(layer_index - 1, tan_beta, bead_thickness, root_gap)
    return matlab_round(numer / denom)


def _pose_vectors(half_angle_deg: float, arrow_length: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Left, right, and center torch arrows.

    Left leans toward +x and right toward -x, each by ``45 - beta/2``
    degrees from vertical. The center pass points straight up.
    """
    left = arrow_length * np.array(
        [
            math.sin(math.radians(45.0 - half_angle_deg / 2.0)),
            math.cos(math.radians(45.0 - half_angle_deg / 2.0)),
        ]
    )
    right = arrow_length * np.array(
        [
            -math.cos(math.radians(45.0 + half_angle_deg / 2.0)),
            math.sin(math.radians(45.0 + half_angle_deg / 2.0)),
        ]
    )
    up = np.array([0.0, arrow_length])
    return left, right, up


def plan_weld(
    thickness: float = 16.0,
    half_angle_deg: float = 30.0,
    root_gap: float = 1.0,
    layer_divisions: int = 7,
) -> WeldPlan:
    """Plan layers and the weld sequence for a V-groove.

    ``layer_divisions`` is the original simplification ``t = h / 7``.
    The script first writes a wire-feed bead area, then replaces it
    with this thickness, so the wire-feed terms do not affect the plan.
    """
    if thickness <= 0.0:
        raise ValueError("thickness must be positive")
    if not 0.0 < half_angle_deg < 90.0:
        raise ValueError("half-angle must be between 0 and 90 degrees")
    if root_gap < 0.0:
        raise ValueError("root gap must be non-negative")
    if layer_divisions < 1:
        raise ValueError("layer_divisions must be at least 1")

    tan_beta = math.tan(math.radians(half_angle_deg))
    bead_thickness = thickness / layer_divisions
    layer_count = int(math.floor(thickness / bead_thickness))
    # S = (tan(beta) * t + g) * t, and the bead width is S / t.
    bead_width = tan_beta * bead_thickness + root_gap
    arrow_length = bead_width / 2.0
    left_dir, right_dir, up_dir = _pose_vectors(half_angle_deg, arrow_length)
    wall_dx = tan_beta * bead_thickness

    beads: list[Bead] = []
    counts: list[int] = []
    for layer in range(1, layer_count + 1):
        y_top = layer * bead_thickness
        y_base = (layer - 1) * bead_thickness
        x_right_top = tan_beta * y_top + root_gap / 2.0
        x_left_top = -x_right_top
        x_right_base = tan_beta * y_base + root_gap / 2.0
        x_left_base = -x_right_base
        count = _bead_count(layer, tan_beta, bead_thickness, root_gap)
        counts.append(count)
        beads.extend(
            _layer_beads(
                layer=layer,
                count=count,
                y_top=y_top,
                y_base=y_base,
                x_left_top=x_left_top,
                x_right_top=x_right_top,
                x_left_base=x_left_base,
                x_right_base=x_right_base,
                bead_width=bead_width,
                wall_dx=wall_dx,
                left_dir=left_dir,
                right_dir=right_dir,
                up_dir=up_dir,
            )
        )

    points = tuple(
        WeldPoint(
            sequence=index,
            layer=bead.layer,
            side=bead.side,
            x=bead.aim_x,
            y=bead.aim_y,
            dx=bead.dx,
            dy=bead.dy,
        )
        for index, bead in enumerate(beads, start=1)
    )
    return WeldPlan(
        thickness=thickness,
        half_angle_deg=half_angle_deg,
        root_gap=root_gap,
        bead_thickness=bead_thickness,
        bead_width=bead_width,
        layer_count=layer_count,
        beads_per_layer=tuple(counts),
        points=points,
        beads=tuple(beads),
    )


def _layer_beads(
    layer: int,
    count: int,
    y_top: float,
    y_base: float,
    x_left_top: float,
    x_right_top: float,
    x_left_base: float,
    x_right_base: float,
    bead_width: float,
    wall_dx: float,
    left_dir: np.ndarray,
    right_dir: np.ndarray,
    up_dir: np.ndarray,
) -> list[Bead]:
    """Side parallelograms first, center trapezoid last.

    A single bead (the root pass in the sample) is aimed at the origin,
    which is the center of the root face. Two or more beads are aimed
    at the outer toe of each side parallelogram, on the layer base, and
    the center aim is the midpoint of the metal still left between them.
    """
    if count <= 0:
        return []
    if count == 1:
        polygon = (
            (x_left_top, y_top),
            (x_right_top, y_top),
            (x_right_base, y_base),
            (x_left_base, y_base),
        )
        return [
            Bead(
                layer=layer,
                side="center",
                polygon=polygon,
                aim_x=0.0,
                aim_y=0.0,
                dx=float(up_dir[0]),
                dy=float(up_dir[1]),
            )
        ]

    left_count = count // 2
    right_count = count - left_count - 1
    beads: list[Bead] = []

    for index in range(1, left_count + 1):
        top_left = x_left_top + (index - 1) * bead_width
        top_right = x_left_top + index * bead_width
        polygon = (
            (top_left, y_top),
            (top_right, y_top),
            (top_right + wall_dx, y_base),
            (top_left + wall_dx, y_base),
        )
        beads.append(
            Bead(
                layer=layer,
                side="left",
                polygon=polygon,
                aim_x=top_left + wall_dx,
                aim_y=y_base,
                dx=float(left_dir[0]),
                dy=float(left_dir[1]),
            )
        )

    # Outside-in. The Octave right-hand loop counts k down so the first
    # right bead is the one against the wall, not the one near the center.
    for rank in range(1, right_count + 1):
        top_right = x_right_top - (rank - 1) * bead_width
        top_left = x_right_top - rank * bead_width
        polygon = (
            (top_left, y_top),
            (top_right, y_top),
            (top_right - wall_dx, y_base),
            (top_left - wall_dx, y_base),
        )
        beads.append(
            Bead(
                layer=layer,
                side="right",
                polygon=polygon,
                aim_x=top_right - wall_dx,
                aim_y=y_base,
                dx=float(right_dir[0]),
                dy=float(right_dir[1]),
            )
        )

    if left_count and right_count:
        aim_x = (beads[left_count - 1].aim_x + beads[-1].aim_x) / 2.0
        aim_y = y_base
    elif count == 2:
        # With one left bead and no right bead, that midpoint is l/2.
        aim_x = bead_width / 2.0
        aim_y = y_base
    else:
        aim_x = 0.0
        aim_y = y_base

    center_top_left = x_left_top + left_count * bead_width
    center_top_right = x_right_top - right_count * bead_width
    center_base_left = center_top_left + wall_dx
    center_base_right = center_top_right - wall_dx
    beads.append(
        Bead(
            layer=layer,
            side="center",
            polygon=(
                (center_top_left, y_top),
                (center_top_right, y_top),
                (center_base_right, y_base),
                (center_base_left, y_base),
            ),
            aim_x=aim_x,
            aim_y=aim_y,
            dx=float(up_dir[0]),
            dy=float(up_dir[1]),
        )
    )
    return beads


def _groove_corners(plan: WeldPlan) -> np.ndarray:
    tan_beta = math.tan(math.radians(plan.half_angle_deg))
    half_gap = plan.root_gap / 2.0
    top = plan.thickness * tan_beta + half_gap
    return np.array(
        [
            [-half_gap, 0.0],
            [half_gap, 0.0],
            [top, plan.thickness],
            [-top, plan.thickness],
        ]
    )


def _draw_groove(ax, plan: WeldPlan, fill: str | None = None) -> None:
    corners = _groove_corners(plan)
    if fill is not None:
        ax.add_patch(
            Polygon(
                corners,
                closed=True,
                facecolor=fill,
                edgecolor="none",
                zorder=0,
            )
        )
    root_left, root_right, top_right, top_left = corners
    stroke = {"color": GROOVE_COLOR, "lw": 1.3, "zorder": 3}
    ax.plot([root_left[0], root_right[0]], [root_left[1], root_right[1]], **stroke)
    ax.plot([root_right[0], top_right[0]], [root_right[1], top_right[1]], **stroke)
    ax.plot([top_right[0], top_left[0]], [top_right[1], top_left[1]], **stroke)
    ax.plot([top_left[0], root_left[0]], [top_left[1], root_left[1]], **stroke)


def _draw_layers(ax, plan: WeldPlan) -> None:
    tan_beta = math.tan(math.radians(plan.half_angle_deg))
    for layer in range(1, plan.layer_count + 1):
        y = layer * plan.bead_thickness
        x_right = tan_beta * y + plan.root_gap / 2.0
        ax.plot([-x_right, x_right], [y, y], color=GROOVE_COLOR, lw=0.8, zorder=2)


def _draw_beads(ax, plan: WeldPlan, fill: bool) -> None:
    colors = {"left": LEFT_COLOR, "right": RIGHT_COLOR, "center": CENTER_COLOR}
    for bead in plan.beads:
        color = colors[bead.side]
        ax.add_patch(
            Polygon(
                bead.polygon,
                closed=True,
                facecolor=color if fill else "none",
                edgecolor=color,
                alpha=0.55 if fill else 1.0,
                lw=0.9,
                zorder=2,
            )
        )


def _style_axis(ax, plan: WeldPlan) -> None:
    corners = _groove_corners(plan)
    xs = list(corners[:, 0])
    ys = list(corners[:, 1])
    for point in plan.points:
        xs.extend((point.x, point.x + point.dx))
        ys.extend((point.y, point.y + point.dy))
    for bead in plan.beads:
        for x_coord, y_coord in bead.polygon:
            xs.append(x_coord)
            ys.append(y_coord)
    x_span = max(xs) - min(xs)
    y_span = max(ys) - min(ys)
    ax.set_xlim(min(xs) - 0.08 * x_span, max(xs) + 0.08 * x_span)
    ax.set_ylim(min(ys) - 0.06 * y_span, max(ys) + 0.14 * y_span)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.grid(True, lw=0.3, alpha=0.35)
    ax.set_axisbelow(True)


def _draw_points(ax, plan: WeldPlan, numbers: bool, arrows: bool, path: bool) -> None:
    if path and len(plan.points) > 1:
        ax.plot(
            [p.x for p in plan.points],
            [p.y for p in plan.points],
            color="#3d3d3d",
            lw=0.7,
            ls="--",
            zorder=3,
        )
    # Numbers sit inside the bead, above the aim point on the layer base,
    # so labels from adjacent layers do not land on each other.
    label_lift = 0.48 * plan.bead_thickness
    for point in plan.points:
        ax.plot(point.x, point.y, "o", color="#1f4e79", ms=4.5, zorder=4)
        if arrows:
            ax.annotate(
                "",
                xy=(point.x + point.dx, point.y + point.dy),
                xytext=(point.x, point.y),
                arrowprops={
                    "arrowstyle": "-|>",
                    "color": "#c0392b",
                    "lw": 1.2,
                    "mutation_scale": 9,
                },
                zorder=5,
            )
        if numbers:
            ax.text(
                point.x,
                point.y + label_lift,
                str(point.sequence),
                ha="center",
                va="center",
                fontsize=7.5,
                color="#1a1a1a",
                zorder=6,
                bbox={
                    "boxstyle": "round,pad=0.12",
                    "fc": "white",
                    "ec": "none",
                    "alpha": 0.85,
                },
            )


def plot_plan(plan: WeldPlan, output: str) -> None:
    """Draw the five planning stages and the parameter summary."""
    fig, axes = plt.subplots(2, 3, figsize=(16.5, 9.2), constrained_layout=True)
    fig.suptitle("Multilayer weld design — V-groove", fontsize=16)

    panels = (
        (axes[0, 0], "1. V-shape groove", False, False, False, False, False),
        (axes[0, 1], "2. Plan the layers", True, False, False, False, False),
        (axes[1, 0], "3. Segmentation", True, True, False, False, False),
        (axes[1, 1], "4. Sequence planning", True, True, True, False, True),
        (axes[1, 2], "5. Weld-point pose", True, True, False, True, False),
    )
    for ax, title, layers, beads, numbers, arrows, path in panels:
        _draw_groove(ax, plan, fill="#f3f3f3")
        if layers:
            _draw_layers(ax, plan)
        if beads:
            _draw_beads(ax, plan, fill=True)
        if numbers or arrows or path:
            _draw_points(ax, plan, numbers=numbers, arrows=arrows, path=path)
        _style_axis(ax, plan)
        ax.set_title(title, fontsize=13)

    info = axes[0, 2]
    info.set_axis_off()
    summary = "\n".join(
        [
            "V-groove parameters",
            "",
            f"Thickness:  {plan.thickness:g} mm",
            f"Half-angle:  {plan.half_angle_deg:g} deg",
            f"Included:  {2 * plan.half_angle_deg:g} deg",
            f"Root gap:  {plan.root_gap:g} mm",
            f"Bead thickness:  {plan.bead_thickness:.4f} mm",
            f"Bead width:  {plan.bead_width:.4f} mm",
            f"Layers:  {plan.layer_count}",
            f"Weld points:  {len(plan.points)}",
            "",
            "Blue left, orange right,",
            "green center.",
            "Each layer: left side,",
            "then right side, then center.",
            "Red arrow: torch pose.",
            "Dashed line: weld order.",
        ]
    )
    info.text(
        0.0,
        1.0,
        summary,
        va="top",
        ha="left",
        fontsize=11,
        family="DejaVu Sans",
        linespacing=1.28,
        transform=info.transAxes,
        clip_on=False,
        bbox={"boxstyle": "round,pad=0.45", "fc": "#f7f7f7", "ec": "#cccccc"},
    )

    fig.savefig(output, dpi=140)
    plt.close(fig)


def format_report(plan: WeldPlan) -> str:
    """Text table of every weld point, in weld order."""
    lines = [
        f"Layers: {plan.layer_count}",
        f"Bead thickness t: {plan.bead_thickness:.6f} mm",
        f"Bead width l: {plan.bead_width:.6f} mm",
        f"Beads per layer: {list(plan.beads_per_layer)}",
        f"Weld points: {len(plan.points)}",
        "",
        f"{'seq':>4} {'layer':>5} {'side':>6} {'x':>9} {'y':>9} {'dx':>9} {'dy':>9} {'lean':>8}",
        f"{'':>4} {'':>5} {'':>6} {'(mm)':>9} {'(mm)':>9} {'(mm)':>9} {'(mm)':>9} {'(deg)':>8}",
    ]
    for point in plan.points:
        lines.append(
            f"{point.sequence:4d} {point.layer:5d} {point.side:>6} "
            f"{point.x:9.3f} {point.y:9.3f} {point.dx:9.3f} {point.dy:9.3f} "
            f"{point.angle_from_vertical_deg:8.2f}"
        )
    return "\n".join(lines)


def _check_plan(plan: WeldPlan) -> None:
    """Geometry that the sample groove must satisfy."""
    if plan.layer_count != 7:
        raise AssertionError(f"expected 7 layers, got {plan.layer_count}")
    if plan.beads_per_layer != (1, 2, 3, 4, 6, 7, 8):
        raise AssertionError(f"unexpected bead counts: {plan.beads_per_layer}")
    if len(plan.points) != 31:
        raise AssertionError(f"expected 31 weld points, got {len(plan.points)}")

    tan_beta = math.tan(math.radians(plan.half_angle_deg))
    by_layer: dict[int, list[WeldPoint]] = {}
    for point in plan.points:
        by_layer.setdefault(point.layer, []).append(point)

    for layer, points in by_layer.items():
        y_base = (layer - 1) * plan.bead_thickness
        left_wall = -(tan_beta * y_base + plan.root_gap / 2.0)
        right_wall = -left_wall
        lefts = [p for p in points if p.side == "left"]
        rights = [p for p in points if p.side == "right"]
        if lefts:
            if abs(lefts[0].x - left_wall) > 1e-8 or abs(lefts[0].y - y_base) > 1e-8:
                raise AssertionError("first left bead is not on the left wall")
        if rights:
            if abs(rights[0].x - right_wall) > 1e-8 or abs(rights[0].y - y_base) > 1e-8:
                raise AssertionError("first right bead is not on the right wall")
        if layer == 1:
            if abs(points[0].x) > 1e-8 or abs(points[0].y) > 1e-8:
                raise AssertionError("root pass is not at the origin")
        if len(points) == 2 and abs(points[1].x - plan.bead_width / 2.0) > 1e-8:
            raise AssertionError("two-bead layer center is not at l/2")

    sequences = [p.sequence for p in plan.points]
    if sequences != list(range(1, len(plan.points) + 1)):
        raise AssertionError("sequence is not 1..n in weld order")


def main() -> None:
    parser = argparse.ArgumentParser(description="Plan multilayer V-groove weld beads.")
    parser.add_argument("--thickness", type=float, default=16.0, help="plate thickness h, mm")
    parser.add_argument("--angle", type=float, default=30.0, help="groove half-angle beta, degrees")
    parser.add_argument("--gap", type=float, default=1.0, help="root gap g, mm")
    parser.add_argument(
        "--divisions",
        type=int,
        default=7,
        help="bead thickness is h/divisions (the original uses 7)",
    )
    parser.add_argument(
        "--output",
        default="multilayer_weld_result.png",
        help="where to write the figure",
    )
    args = parser.parse_args()

    plan = plan_weld(args.thickness, args.angle, args.gap, args.divisions)
    if (args.thickness, args.angle, args.gap, args.divisions) == (16.0, 30.0, 1.0, 7):
        _check_plan(plan)
    print(format_report(plan))
    plot_plan(plan, args.output)
    print(f"\nFigure written to {args.output}")


if __name__ == "__main__":
    main()
