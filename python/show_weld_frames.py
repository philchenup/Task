"""用 Open3D 显示基座原点和焊缝两端的 TCP 坐标系。

红轴是 X，绿轴是 Y，蓝轴是 Z。起点和终点的 X 轴从起点指向终点。
直接运行会打开交互窗口；加上 --save 目录则写出总览和近景图片。

    python3 python/show_weld_frames.py
    python3 python/show_weld_frames.py --save /tmp/weld_frames
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from front_weld_endpoints import kuka_pose_to_matrix

# 本次算出的两端 TCP，XYZ 为毫米，ABC 为度。
DEFAULT_START = (
    654.7011477580714,
    -637.0581666153516,
    1513.5518576998243,
    90.42148077903926,
    0.37753304747554556,
    -110.29434898395537,
)
DEFAULT_END = (
    652.1692380511973,
    -292.87847733621413,
    1511.2838965244143,
    90.42148077903926,
    0.37753304747554556,
    -110.29434898395537,
)

_BASE_COLOR = (0.62, 0.62, 0.62)
_START_COLOR = (0.95, 0.45, 0.05)
_END_COLOR = (0.55, 0.15, 0.75)
_FONT = "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"


def build_geometries(
    start_kuka,
    end_kuka,
    *,
    tcp_size: float = 160.0,
    origin_size: float = 400.0,
    marker_radius: float = 28.0,
    include_origin: bool = True,
    with_grid: bool = True,
):
    """起点 TCP、终点 TCP，以及两点之间的焊缝线段。include_origin 时加上基座原点。"""
    import open3d as o3d

    start_pose = kuka_pose_to_matrix(*start_kuka)
    end_pose = kuka_pose_to_matrix(*end_kuka)
    start = o3d.geometry.TriangleMesh.create_coordinate_frame(size=tcp_size)
    end = o3d.geometry.TriangleMesh.create_coordinate_frame(size=tcp_size)
    start.transform(start_pose)
    end.transform(end_pose)

    start_point = start_pose[:3, 3]
    end_point = end_pose[:3, 3]
    geometries = [
        start,
        end,
        _marker(start_point, marker_radius, _START_COLOR),
        _marker(end_point, marker_radius, _END_COLOR),
        _segment(start_point, end_point, (0.15, 0.15, 0.15)),
    ]
    if include_origin:
        origin = o3d.geometry.TriangleMesh.create_coordinate_frame(size=origin_size)
        geometries = [
            origin,
            _marker(np.zeros(3), marker_radius * 0.85, _BASE_COLOR),
            *geometries,
        ]
    if with_grid:
        geometries.append(_floor_grid())
    return geometries


def show_weld_frames(start_kuka=DEFAULT_START, end_kuka=DEFAULT_END) -> None:
    """打开 Open3D 窗口。滚轮缩放，左键旋转，坐标系可一起查看。"""
    import open3d as o3d

    _print_summary(start_kuka, end_kuka)
    geometries = build_geometries(start_kuka, end_kuka)
    center = _scene_center(start_kuka, end_kuka)
    o3d.visualization.draw_geometries(
        geometries,
        window_name="基座原点 / 起点 TCP / 终点 TCP    红X 绿Y 蓝Z",
        width=1440,
        height=900,
        lookat=center,
        front=_overview_front(center),
        up=np.array([0.0, 0.0, 1.0]),
        zoom=0.55,
    )


def save_weld_frames(directory, start_kuka=DEFAULT_START, end_kuka=DEFAULT_END) -> tuple[Path, Path]:
    """写出总览和焊缝近景两张图。总览含基座原点，近景只看两端 TCP。"""
    import open3d as o3d

    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    overview_path = directory / "weld_frames_overview.png"
    closeup_path = directory / "weld_frames_closeup.png"

    overview = build_geometries(
        start_kuka, end_kuka, tcp_size=320.0, origin_size=480.0, marker_radius=40.0
    )
    center = _scene_center(start_kuka, end_kuka)
    eye = center + np.array([1250.0, 700.0, 1450.0])
    _render(overview, overview_path, center, eye, width=1500, height=980, fov=48.0)

    close = build_geometries(
        start_kuka,
        end_kuka,
        tcp_size=130.0,
        marker_radius=16.0,
        include_origin=False,
        with_grid=False,
    )
    midpoint = _midpoint(start_kuka, end_kuka)
    close_eye = midpoint + np.array([560.0, -260.0, 620.0])
    _render(close, closeup_path, midpoint, close_eye, width=1400, height=900, fov=40.0)

    length = _seam_length(start_kuka, end_kuka)
    _add_legend(
        overview_path,
        [
            "灰点：基座原点    橙点：起点 TCP    紫点：终点 TCP",
            "坐标轴：红 X，绿 Y，蓝 Z。两端的 X 轴都从起点指向终点。",
            f"焊缝长度 {length:.1f} mm",
        ],
    )
    _add_legend(
        closeup_path,
        [
            "近景：橙点是起点 TCP，紫点是终点 TCP。",
            "红轴沿焊缝从起点指向终点，绿轴是 Y，蓝轴是 Z。",
        ],
    )
    return overview_path, closeup_path


def _render(geometries, path: Path, center, eye, *, width: int, height: int, fov: float) -> None:
    import open3d as o3d

    renderer = o3d.visualization.rendering.OffscreenRenderer(width, height)
    renderer.scene.set_background([0.94, 0.94, 0.93, 1.0])
    mesh_material = o3d.visualization.rendering.MaterialRecord()
    mesh_material.shader = "defaultUnlit"
    line_material = o3d.visualization.rendering.MaterialRecord()
    line_material.shader = "unlitLine"
    line_material.line_width = 3.0
    for index, geometry in enumerate(geometries):
        material = line_material if isinstance(geometry, o3d.geometry.LineSet) else mesh_material
        renderer.scene.add_geometry(f"g{index}", geometry, material)
    renderer.setup_camera(fov, center.tolist(), np.asarray(eye, dtype=float).tolist(), [0.0, 0.0, 1.0])
    image = renderer.render_to_image()
    o3d.io.write_image(str(path), image)


def _marker(center, radius: float, color) -> object:
    import open3d as o3d

    sphere = o3d.geometry.TriangleMesh.create_sphere(radius=radius, resolution=20)
    sphere.paint_uniform_color(color)
    sphere.compute_vertex_normals()
    sphere.translate(np.asarray(center, dtype=float))
    return sphere


def _segment(start, end, color) -> object:
    import open3d as o3d

    line = o3d.geometry.LineSet()
    line.points = o3d.utility.Vector3dVector([start, end])
    line.lines = o3d.utility.Vector2iVector([[0, 1]])
    line.colors = o3d.utility.Vector3dVector([color])
    return line


def _floor_grid() -> object:
    import open3d as o3d

    xs = np.arange(-400.0, 801.0, 200.0)
    ys = np.arange(-800.0, 401.0, 200.0)
    points = []
    lines = []
    for y in ys:
        begin = len(points)
        points.append([-400.0, float(y), 0.0])
        points.append([800.0, float(y), 0.0])
        lines.append([begin, begin + 1])
    for x in xs:
        begin = len(points)
        points.append([float(x), -800.0, 0.0])
        points.append([float(x), 400.0, 0.0])
        lines.append([begin, begin + 1])
    grid = o3d.geometry.LineSet()
    grid.points = o3d.utility.Vector3dVector(points)
    grid.lines = o3d.utility.Vector2iVector(lines)
    grid.colors = o3d.utility.Vector3dVector([[0.78, 0.78, 0.76]] * len(lines))
    return grid


def _scene_center(start_kuka, end_kuka) -> np.ndarray:
    points = np.vstack([np.zeros(3), np.asarray(start_kuka[:3]), np.asarray(end_kuka[:3])])
    return (points.min(axis=0) + points.max(axis=0)) * 0.5


def _midpoint(start_kuka, end_kuka) -> np.ndarray:
    return (np.asarray(start_kuka[:3]) + np.asarray(end_kuka[:3])) * 0.5


def _seam_length(start_kuka, end_kuka) -> float:
    return float(np.linalg.norm(np.asarray(end_kuka[:3]) - np.asarray(start_kuka[:3])))


def _overview_front(center: np.ndarray) -> np.ndarray:
    eye = center + np.array([1250.0, 700.0, 1450.0])
    return (eye - center) / np.linalg.norm(eye - center)


def _print_summary(start_kuka, end_kuka) -> None:
    pose = kuka_pose_to_matrix(*start_kuka)
    length = _seam_length(start_kuka, end_kuka)
    print(f"起点 TCP  XYZ ({start_kuka[0]:.3f}, {start_kuka[1]:.3f}, {start_kuka[2]:.3f})")
    print(f"终点 TCP  XYZ ({end_kuka[0]:.3f}, {end_kuka[1]:.3f}, {end_kuka[2]:.3f})")
    print(f"X 轴 [{pose[0, 0]: .3f}, {pose[1, 0]: .3f}, {pose[2, 0]: .3f}]  长度 {length:.1f} mm")
    print("灰点是基座原点，橙点是起点，紫点是终点。红 X，绿 Y，蓝 Z。")


def _add_legend(path: Path, lines: list[str]) -> None:
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        return
    image = Image.open(path).convert("RGB")
    font = ImageFont.truetype(_FONT, 22) if Path(_FONT).is_file() else ImageFont.load_default()
    legend_height = 30 * len(lines) + 18
    canvas = Image.new("RGB", (image.width, image.height + legend_height), (245, 245, 243))
    canvas.paste(image, (0, 0))
    draw = ImageDraw.Draw(canvas)
    top = image.height + 10
    for line in lines:
        draw.text((18, top), line, fill=(28, 28, 28), font=font)
        top += 30
    canvas.save(path)


def main() -> None:
    parser = argparse.ArgumentParser(description="用 Open3D 显示基座原点和两端 TCP 坐标系")
    parser.add_argument("--save", type=Path, help="保存总览和近景 PNG 的目录，不打开窗口")
    parser.add_argument("--start", nargs=6, type=float, metavar=("X", "Y", "Z", "A", "B", "C"))
    parser.add_argument("--end", nargs=6, type=float, metavar=("X", "Y", "Z", "A", "B", "C"))
    args = parser.parse_args()
    start = tuple(args.start) if args.start is not None else DEFAULT_START
    end = tuple(args.end) if args.end is not None else DEFAULT_END
    if args.save is not None:
        overview, closeup = save_weld_frames(args.save, start, end)
        print(overview)
        print(closeup)
        return
    show_weld_frames(start, end)


if __name__ == "__main__":
    main()
