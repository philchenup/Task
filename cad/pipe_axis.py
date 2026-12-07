"""Find the centerline of a straight pipe in a STEP model with OpenCASCADE.

The kernel is OpenCASCADE via the OCP bindings shipped with CadQuery.
A pipe here is a straight tube: one or more coaxial cylindrical faces,
trimmed by planar ends. The centerline is the shared cylinder axis,
bounded by the two end planes.

Circles on the end edges and the analytic cylinder axes are read back
from the B-rep. The numbers used to build a sample solid are not reused
as the answer.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Cylinder, GeomAbs_Plane
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

# Straight tube matching the attached render: open ends, constant wall,
# length about ten outside diameters. The screenshot has no scale or datum,
# so these millimeters are the reconstruction, not a measured part.
SAMPLE_OUTER_RADIUS = 25.0
SAMPLE_INNER_RADIUS = 18.0
SAMPLE_LENGTH = 500.0
SAMPLE_ORIGIN = (0.0, 0.0, 0.0)
SAMPLE_DIRECTION = (1.0, 0.0, 0.0)

_UNIT_PREFIX_TO_MM = {
    "": 1e3,
    ".MILLI.": 1.0,
    ".CENTI.": 10.0,
    ".MICRO.": 1e-3,
    ".KILO.": 1e6,
}
_UNIT_NAME = {
    "": "m",
    ".MILLI.": "mm",
    ".CENTI.": "cm",
    ".MICRO.": "um",
    ".KILO.": "km",
}


@dataclass
class CircleEdge:
    center: np.ndarray
    direction: np.ndarray
    radius: float


@dataclass
class CylinderFace:
    origin: np.ndarray
    direction: np.ndarray
    radius: float
    vertex_params: list[float] = field(default_factory=list)


@dataclass
class EndPlane:
    point: np.ndarray
    normal: np.ndarray
    vertices: list[np.ndarray]


@dataclass
class PipeAxis:
    start: np.ndarray
    end: np.ndarray
    direction: np.ndarray
    length: float
    radii: list[float]
    circle_count: int
    cylinder_count: int

    @property
    def inner_radius(self) -> float | None:
        if len(self.radii) >= 2:
            return self.radii[0]
        return None

    @property
    def outer_radius(self) -> float | None:
        if not self.radii:
            return None
        return self.radii[-1]

    @property
    def wall_thickness(self) -> float | None:
        if self.inner_radius is None or self.outer_radius is None:
            return None
        return self.outer_radius - self.inner_radius

    def to_dict(self) -> dict:
        return {
            "start": _vec(self.start),
            "end": _vec(self.end),
            "direction": _vec(self.direction),
            "length": _num(self.length),
            "inner_radius": None if self.inner_radius is None else _num(self.inner_radius),
            "outer_radius": None if self.outer_radius is None else _num(self.outer_radius),
            "wall_thickness": None if self.wall_thickness is None else _num(self.wall_thickness),
            "radii": [_num(r) for r in self.radii],
            "circle_count": self.circle_count,
            "cylinder_count": self.cylinder_count,
        }


def _vec(value: np.ndarray) -> list[float]:
    return [_num(v) for v in np.asarray(value, dtype=float).reshape(3)]


def _num(value: float) -> float:
    number = float(value)
    if abs(number) < 1e-9:
        return 0.0
    return number


def _unit(vector: np.ndarray) -> np.ndarray:
    array = np.asarray(vector, dtype=float).reshape(3)
    norm = np.linalg.norm(array)
    if norm < 1e-15:
        raise ValueError("direction vector has zero length")
    return array / norm


def canonical_direction(direction: np.ndarray) -> np.ndarray:
    """Flip a unit vector so its largest component is positive."""
    direction = _unit(direction)
    index = int(np.argmax(np.abs(direction)))
    if direction[index] < 0.0:
        return -direction
    return direction


def point_line_distance(point: np.ndarray, origin: np.ndarray, direction: np.ndarray) -> float:
    offset = np.asarray(point, dtype=float) - np.asarray(origin, dtype=float)
    direction = _unit(direction)
    return float(np.linalg.norm(offset - np.dot(offset, direction) * direction))


def _parallel(a: np.ndarray, b: np.ndarray, angle_tol: float) -> bool:
    return abs(float(np.dot(_unit(a), _unit(b)))) >= math.cos(angle_tol)


def _unique_sorted(values: list[float], tol: float) -> list[float]:
    ordered: list[float] = []
    for value in sorted(float(v) for v in values):
        if not ordered or abs(value - ordered[-1]) > tol:
            ordered.append(value)
    return ordered


@contextmanager
def _quiet_opencascade():
    """STEP transfer writes a statistics banner to stdout. Hide it."""
    sys.stdout.flush()
    saved = os.dup(1)
    devnull = os.open(os.devnull, os.O_WRONLY)
    try:
        os.dup2(devnull, 1)
        yield
    finally:
        os.dup2(saved, 1)
        os.close(saved)
        os.close(devnull)


def make_straight_pipe(
    outer_radius: float,
    inner_radius: float,
    length: float,
    origin: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 0.0),
    direction: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 1.0),
):
    """Hollow cylinder. The inner tool is longer than the tube so both ends stay open."""
    if not (0.0 < inner_radius < outer_radius):
        raise ValueError("inner radius must be positive and smaller than the outer radius")
    if length <= 0.0:
        raise ValueError("length must be positive")
    start = np.asarray(origin, dtype=float).reshape(3)
    axis = _unit(np.asarray(direction, dtype=float))
    pad = max(length * 1e-3, 1.0)
    outer = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(*start), gp_Dir(*axis)), float(outer_radius), float(length)
    ).Shape()
    inner_start = start - pad * axis
    inner = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(*inner_start), gp_Dir(*axis)),
        float(inner_radius),
        float(length + 2.0 * pad),
    ).Shape()
    cut = BRepAlgoAPI_Cut(outer, inner)
    if not cut.IsDone():
        raise RuntimeError("boolean cut of the pipe bore failed")
    return cut.Shape()


def make_compound(shapes: list):
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    for shape in shapes:
        builder.Add(compound, shape)
    return compound


def write_step(shape, path: Path) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    writer = STEPControl_Writer()
    with _quiet_opencascade():
        transferred = writer.Transfer(shape, STEPControl_AsIs)
        written = writer.Write(str(path))
    if transferred != IFSelect_RetDone:
        raise RuntimeError(f"STEP transfer failed: {path}")
    if written != IFSelect_RetDone:
        raise RuntimeError(f"STEP write failed: {path}")


def read_step(path: Path):
    reader = STEPControl_Reader()
    with _quiet_opencascade():
        status = reader.ReadFile(str(path))
        if status == IFSelect_RetDone:
            reader.TransferRoots()
    if status != IFSelect_RetDone:
        raise RuntimeError(f"STEP read failed: {path}")
    return reader.OneShape()


def read_length_unit(path: Path) -> tuple[str, float]:
    """Return (unit name, millimeters per file unit) from the STEP header."""
    text = Path(path).read_text(errors="ignore")
    match = re.search(r"SI_UNIT\(\s*(\.\w+\.)?\s*,\s*\.METRE\.\s*\)", text)
    if not match:
        return "unknown", 1.0
    prefix = match.group(1) or ""
    return _UNIT_NAME.get(prefix, prefix or "m"), _UNIT_PREFIX_TO_MM.get(prefix, 1.0)


def _collect_circles(shape) -> list[CircleEdge]:
    circles: list[CircleEdge] = []
    explorer = TopExp_Explorer(shape, TopAbs_EDGE)
    while explorer.More():
        edge = TopoDS.Edge_s(explorer.Current())
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() == GeomAbs_Circle:
            circle = curve.Circle()
            center = circle.Location()
            direction = circle.Axis().Direction()
            circles.append(
                CircleEdge(
                    center=np.array([center.X(), center.Y(), center.Z()]),
                    direction=canonical_direction(
                        np.array([direction.X(), direction.Y(), direction.Z()])
                    ),
                    radius=float(circle.Radius()),
                )
            )
        explorer.Next()
    return circles


def _face_vertex_points(face) -> list[np.ndarray]:
    points: list[np.ndarray] = []
    explorer = TopExp_Explorer(face, TopAbs_VERTEX)
    while explorer.More():
        vertex = TopoDS.Vertex_s(explorer.Current())
        point = BRep_Tool.Pnt_s(vertex)
        points.append(np.array([point.X(), point.Y(), point.Z()]))
        explorer.Next()
    return points


def _collect_cylinders(shape) -> list[CylinderFace]:
    cylinders: list[CylinderFace] = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() == GeomAbs_Cylinder:
            cylinder = surface.Cylinder()
            origin = cylinder.Location()
            direction = cylinder.Axis().Direction()
            axis = canonical_direction(np.array([direction.X(), direction.Y(), direction.Z()]))
            origin_point = np.array([origin.X(), origin.Y(), origin.Z()])
            params = [float(np.dot(point - origin_point, axis)) for point in _face_vertex_points(face)]
            cylinders.append(
                CylinderFace(
                    origin=origin_point,
                    direction=axis,
                    radius=float(cylinder.Radius()),
                    vertex_params=params,
                )
            )
        explorer.Next()
    return cylinders


def _collect_end_planes(shape) -> list[EndPlane]:
    planes: list[EndPlane] = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() == GeomAbs_Plane:
            plane = surface.Plane()
            origin = plane.Location()
            normal = plane.Axis().Direction()
            planes.append(
                EndPlane(
                    point=np.array([origin.X(), origin.Y(), origin.Z()]),
                    normal=canonical_direction(np.array([normal.X(), normal.Y(), normal.Z()])),
                    vertices=_face_vertex_points(face),
                )
            )
        explorer.Next()
    return planes


def _cluster_by_axis(items, angle_tol: float, linear_tol: float) -> list[list]:
    clusters: list[dict] = []
    for item in items:
        placed = False
        for cluster in clusters:
            if _parallel(item.direction, cluster["direction"], angle_tol) and (
                point_line_distance(item.center if hasattr(item, "center") else item.origin,
                                    cluster["origin"],
                                    cluster["direction"])
                <= linear_tol
            ):
                cluster["items"].append(item)
                placed = True
                break
        if not placed:
            anchor = item.center if hasattr(item, "center") else item.origin
            clusters.append(
                {
                    "direction": canonical_direction(item.direction),
                    "origin": np.array(anchor, dtype=float),
                    "items": [item],
                }
            )
    return clusters


def _segment_from_params(origin: np.ndarray, direction: np.ndarray, params: list[float]):
    direction = canonical_direction(direction)
    low = float(min(params))
    high = float(max(params))
    start = origin + low * direction
    end = origin + high * direction
    return start, end, direction, high - low


def _end_plane_params(
    planes: list[EndPlane],
    origin: np.ndarray,
    direction: np.ndarray,
    angle_tol: float,
    linear_tol: float,
    max_radius: float,
) -> list[float]:
    """Axial stations where this pipe's end faces meet the axis.

    A plane counts only when its vertices sit on the annulus around the
    intersection. Parallel pipes share a normal, and their end planes would
    otherwise cut this axis as well.
    """
    params: list[float] = []
    direction = _unit(direction)
    for plane in planes:
        if not plane.vertices or not _parallel(plane.normal, direction, angle_tol):
            continue
        denom = float(np.dot(direction, plane.normal))
        if abs(denom) < 1e-12:
            continue
        parameter = float(np.dot(plane.point - origin, plane.normal) / denom)
        center = origin + parameter * direction
        distances = [float(np.linalg.norm(vertex - center)) for vertex in plane.vertices]
        axial = [abs(float(np.dot(vertex - center, direction))) for vertex in plane.vertices]
        if min(distances) > max_radius + linear_tol:
            continue
        if max(distances) > max_radius * 1.05 + linear_tol:
            continue
        if max(axial) > max(linear_tol * 10.0, 1e-3):
            continue
        params.append(parameter)
    return params


def find_pipe_axes(
    shape,
    angle_tol: float = 1e-6,
    linear_tol: float = 1e-4,
) -> list[PipeAxis]:
    """Group coaxial circles and cylinders into one centerline per straight pipe."""
    circles = _collect_circles(shape)
    cylinders = _collect_cylinders(shape)
    planes = _collect_end_planes(shape)
    if not circles and not cylinders:
        return []

    circle_groups = _cluster_by_axis(circles, angle_tol, linear_tol)
    cylinder_groups = _cluster_by_axis(cylinders, angle_tol, linear_tol)
    used_cylinders: set[int] = set()
    pipes: list[PipeAxis] = []

    def take_cylinders(origin: np.ndarray, direction: np.ndarray) -> list[CylinderFace]:
        matched: list[CylinderFace] = []
        for index, group in enumerate(cylinder_groups):
            if index in used_cylinders:
                continue
            if _parallel(group["direction"], direction, angle_tol) and (
                point_line_distance(group["origin"], origin, direction) <= linear_tol
            ):
                used_cylinders.add(index)
                matched.extend(group["items"])
        return matched

    def build(origin, direction, radii, params, circle_count, cylinder_count) -> PipeAxis | None:
        max_radius = max(radii) if radii else 0.0
        plane_params = _end_plane_params(
            planes, origin, direction, angle_tol, linear_tol, max_radius
        )
        # End planes bound the tube. Circle centers and seam vertices describe
        # the same span on a square-cut pipe; planes win when both exist.
        span = plane_params if len(plane_params) >= 2 else params
        if len(span) < 2:
            return None
        start, end, direction, length = _segment_from_params(origin, direction, span)
        if length <= linear_tol:
            return None
        unique_radii = _unique_sorted(radii, linear_tol)
        return PipeAxis(
            start=start,
            end=end,
            direction=direction,
            length=length,
            radii=unique_radii,
            circle_count=circle_count,
            cylinder_count=cylinder_count,
        )

    for group in circle_groups:
        matched = take_cylinders(group["origin"], group["direction"])
        radii = [item.radius for item in group["items"]] + [item.radius for item in matched]
        params = [
            float(np.dot(item.center - group["origin"], group["direction"])) for item in group["items"]
        ]
        for cylinder in matched:
            params.extend(
                float(np.dot(cylinder.origin - group["origin"], group["direction"])) + t
                for t in cylinder.vertex_params
            )
        pipe = build(
            group["origin"],
            group["direction"],
            radii,
            params,
            circle_count=len(group["items"]),
            cylinder_count=len(matched),
        )
        if pipe is not None:
            pipes.append(pipe)

    for index, group in enumerate(cylinder_groups):
        if index in used_cylinders:
            continue
        params: list[float] = []
        for cylinder in group["items"]:
            params.extend(
                float(np.dot(cylinder.origin - group["origin"], group["direction"])) + t
                for t in cylinder.vertex_params
            )
        pipe = build(
            group["origin"],
            group["direction"],
            [item.radius for item in group["items"]],
            params,
            circle_count=0,
            cylinder_count=len(group["items"]),
        )
        if pipe is not None:
            pipes.append(pipe)

    pipes.sort(key=lambda pipe: (float(pipe.start[0]), float(pipe.start[1]), float(pipe.start[2]), -pipe.length))
    return pipes


def analyze_step(path: Path, angle_tol: float = 1e-6, linear_tol: float = 1e-4) -> dict:
    path = Path(path)
    unit, mm_per_unit = read_length_unit(path)
    shape = read_step(path)
    pipes = find_pipe_axes(shape, angle_tol=angle_tol, linear_tol=linear_tol)
    return {
        "file": str(path),
        "unit": unit,
        "millimeters_per_unit": mm_per_unit,
        "pipe_count": len(pipes),
        "pipes": [pipe.to_dict() for pipe in pipes],
    }


def point_in_solid(shape, point: np.ndarray, tol: float = 1e-6) -> bool:
    classifier = BRepClass3d_SolidClassifier(shape)
    probe = np.asarray(point, dtype=float).reshape(3)
    classifier.Perform(gp_Pnt(*probe), tol)
    return classifier.State() == TopAbs_IN


def mesh_triangles(shape, deflection: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    """Return (points [N,3], triangles [M,3]) in world coordinates."""
    BRepMesh_IncrementalMesh(shape, deflection)
    points: list[tuple[float, float, float]] = []
    triangles: list[tuple[int, int, int]] = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        location = TopLoc_Location()
        triangulation = BRep_Tool.Triangulation_s(face, location)
        if triangulation is not None:
            transform = location.Transformation()
            base = len(points)
            for index in range(1, triangulation.NbNodes() + 1):
                node = triangulation.Node(index).Transformed(transform)
                points.append((node.X(), node.Y(), node.Z()))
            for index in range(1, triangulation.NbTriangles() + 1):
                i1, i2, i3 = triangulation.Triangle(index).Get()
                triangles.append((base + i1 - 1, base + i2 - 1, base + i3 - 1))
        explorer.Next()
    if not points:
        return np.zeros((0, 3)), np.zeros((0, 3), dtype=int)
    return np.asarray(points, dtype=float), np.asarray(triangles, dtype=int)


def render_axes(shape, pipes: list[PipeAxis], path: Path, title: str = "管道中轴线") -> None:
    """Draw the solid and its centerline. The second panel looks along the axis."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.collections import PolyCollection
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    font_path = Path("/usr/share/fonts/truetype/wqy/wqy-microhei.ttc")
    if font_path.is_file():
        font_manager.fontManager.addfont(str(font_path))
        plt.rcParams["font.family"] = "WenQuanYi Micro Hei"
    plt.rcParams["axes.unicode_minus"] = False

    points, triangles = mesh_triangles(shape, deflection=1.5)
    figure = plt.figure(figsize=(12.5, 5.2), dpi=140)
    axis3d = figure.add_subplot(1, 2, 1, projection="3d")
    section = figure.add_subplot(1, 2, 2)

    if len(triangles):
        faces = points[triangles]
        collection = Poly3DCollection(
            faces,
            alpha=0.55,
            facecolor="#c5ccd3",
            edgecolor="none",
            linewidths=0.0,
        )
        axis3d.add_collection3d(collection)

    for pipe in pipes:
        axis3d.plot(
            [pipe.start[0], pipe.end[0]],
            [pipe.start[1], pipe.end[1]],
            [pipe.start[2], pipe.end[2]],
            color="#c62828",
            linewidth=2.4,
            solid_capstyle="round",
        )
        axis3d.scatter(
            [pipe.start[0], pipe.end[0]],
            [pipe.start[1], pipe.end[1]],
            [pipe.start[2], pipe.end[2]],
            color="#c62828",
            s=18,
            depthshade=False,
        )

    if len(points):
        low = points.min(axis=0)
        high = points.max(axis=0)
        span = np.maximum(high - low, 1.0)
        pad = np.maximum(span * 0.08, 4.0)
        low = low - pad
        high = high + pad
        axis3d.set_xlim(low[0], high[0])
        axis3d.set_ylim(low[1], high[1])
        axis3d.set_zlim(low[2], high[2])
        axis3d.set_box_aspect(high - low)
    axis3d.view_init(elev=20, azim=-58)
    axis3d.grid(False)
    for pane in (axis3d.xaxis.pane, axis3d.yaxis.pane, axis3d.zaxis.pane):
        pane.fill = False
        pane.set_edgecolor((1, 1, 1, 0))
    axis3d.xaxis.set_major_locator(plt.MaxNLocator(3))
    axis3d.set_yticks([])
    axis3d.set_zticks([])
    axis3d.set_title(title)
    axis3d.set_xlabel("")
    axis3d.set_ylabel("")
    axis3d.set_zlabel("")

    if pipes:
        pipe = pipes[0]
        direction = pipe.direction
        helper = np.array([1.0, 0.0, 0.0]) if abs(direction[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        u_axis = np.cross(direction, helper)
        u_axis = u_axis / np.linalg.norm(u_axis)
        v_axis = np.cross(direction, u_axis)
        if len(points) and len(triangles):
            relative = points - pipe.start
            projected = np.column_stack((relative @ u_axis, relative @ v_axis))
            section.add_collection(
                PolyCollection(
                    projected[triangles],
                    facecolor="#b0b7c0",
                    edgecolor="none",
                    alpha=0.9,
                )
            )
        section.plot(0.0, 0.0, "o", color="#c62828", markersize=7, zorder=5)
        theta = np.linspace(0.0, 2.0 * math.pi, 256)
        for radius, style in (
            (pipe.inner_radius, (0, (3, 2))),
            (pipe.outer_radius, (0, (1, 0))),
        ):
            if radius is None:
                continue
            section.plot(
                radius * np.cos(theta),
                radius * np.sin(theta),
                linestyle=style,
                color="#c62828",
                linewidth=1.1,
            )
        limit = (pipe.outer_radius or 1.0) * 1.35
        section.set_xlim(-limit, limit)
        section.set_ylim(-limit, limit)
        section.set_aspect("equal")
        section.set_title("沿中轴线看（红点为轴）")
        section.set_xlabel("径向 U")
        section.set_ylabel("径向 V")
        section.grid(True, linewidth=0.4, alpha=0.5)

    figure.tight_layout()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, bbox_inches="tight", facecolor="white")
    plt.close(figure)


def format_report(result: dict) -> str:
    unit = result["unit"]
    lines = [
        f"文件: {result['file']}",
        f"单位: {unit}",
        f"管道数: {result['pipe_count']}",
    ]
    if result["pipe_count"] == 0:
        lines.append("没有找到圆柱面或端面圆，不能确定中轴线。")
        return "\n".join(lines)
    for index, pipe in enumerate(result["pipes"], start=1):
        lines.append(f"管道 {index}")
        lines.append(f"  起点: ({pipe['start'][0]:.6f}, {pipe['start'][1]:.6f}, {pipe['start'][2]:.6f}) {unit}")
        lines.append(f"  终点: ({pipe['end'][0]:.6f}, {pipe['end'][1]:.6f}, {pipe['end'][2]:.6f}) {unit}")
        lines.append(
            "  方向: "
            f"({pipe['direction'][0]:.6f}, {pipe['direction'][1]:.6f}, {pipe['direction'][2]:.6f})"
        )
        lines.append(f"  长度: {pipe['length']:.6f} {unit}")
        if pipe["inner_radius"] is None:
            lines.append(f"  半径: {pipe['outer_radius']:.6f} {unit}")
        else:
            lines.append(f"  内半径: {pipe['inner_radius']:.6f} {unit}")
            lines.append(f"  外半径: {pipe['outer_radius']:.6f} {unit}")
            lines.append(f"  壁厚: {pipe['wall_thickness']:.6f} {unit}")
    return "\n".join(lines)


def build_sample(path: Path):
    shape = make_straight_pipe(
        SAMPLE_OUTER_RADIUS,
        SAMPLE_INNER_RADIUS,
        SAMPLE_LENGTH,
        SAMPLE_ORIGIN,
        SAMPLE_DIRECTION,
    )
    write_step(shape, path)
    return shape


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="用 OpenCASCADE 从管道 STEP 中提取中轴线")
    parser.add_argument("step", nargs="?", type=Path, help="要分析的 STEP 文件")
    parser.add_argument("--make", type=Path, help="生成示例直管 STEP 后退出（可再分析）")
    parser.add_argument("--json", action="store_true", help="以 JSON 打印结果")
    parser.add_argument("--render", type=Path, help="把管道和中轴线画成 PNG")
    parser.add_argument("--angle-tol", type=float, default=1e-6, help="轴线平行的角度容差（弧度）")
    parser.add_argument("--linear-tol", type=float, default=1e-4, help="共线距离容差（文件单位）")
    args = parser.parse_args(argv)

    if args.make is not None:
        build_sample(args.make)
        if args.step is None:
            print(f"已写入 {args.make}")
            return 0

    if args.step is None:
        parser.error("请提供 STEP 文件")

    result = analyze_step(args.step, angle_tol=args.angle_tol, linear_tol=args.linear_tol)
    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        print(format_report(result))

    if args.render is not None:
        shape = read_step(args.step)
        pipes = find_pipe_axes(shape, angle_tol=args.angle_tol, linear_tol=args.linear_tol)
        render_axes(shape, pipes, args.render)
        print(f"已写入 {args.render}")

    return 0 if result["pipe_count"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
