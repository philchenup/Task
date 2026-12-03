"""用四次线扫求正面焊缝两端 TCP，并按 KUKA 姿态显示。

输出的 ABC 按 KUKA 解码才是焊缝方向：

    R = Rz(A) @ Ry(B) @ Rx(C)

R = Rx(A) @ Ry(B) @ Rz(C) 会把焊缝放到 Z 轴上，Open3D 里就是蓝轴沿着焊缝。
显示时用 kuka_pose_to_matrix，红轴从起点指向终点。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from front_weld_endpoints import compute_front_weld_endpoints, kuka_pose_to_matrix

# TCP 相对于法兰，来自工具标定 XYZABC。
TFLANGE_ABC = (13.04, -225.73, 448.35, -101.1, 41.4, -159.97)

# 线扫相对于法兰。
TCAM = np.array(
    [
        [-0.988425, -0.145039, -0.0444844, -114.381],
        [0.106407, -0.871807, 0.478152, 67.5917],
        [-0.108132, 0.467885, 0.87715, 71.9878],
        [0.0, 0.0, 0.0, 1.0],
    ]
)

# 四次测量时的 TCP 位姿，顺序 p1、p2、p3、p4。
TCP_ABC = (
    (773.84, -810.18, 1945.11, -9.3, -5.52, -119.42),
    (882.12, -571.15, 1927.15, 78.29, -7.81, -109.94),
    (882.12, -354.72, 1927.15, 78.29, -7.81, -109.94),
    (623.04, -188.64, 1973.74, 169.69, 2.07, -125.87),
)

# 线扫坐标系下的点 (0, y, z)。
LASER_POINTS = (
    (0.0, -13.15, -147.82),
    (0.0, 6.6, -181.02),
    (0.0, 4.45, -181.02),
    (0.0, 5.57, -77.52),
)


def compute_measured_seam():
    flange = kuka_pose_to_matrix(*TFLANGE_ABC)
    poses = [kuka_pose_to_matrix(*abc) for abc in TCP_ABC]
    return compute_front_weld_endpoints(*LASER_POINTS, *poses, TCAM, flange)


def show_measured_seam(result=None) -> None:
    """打开窗口。红轴沿焊缝，从起点指向终点。"""
    import open3d as o3d

    if result is None:
        result = compute_measured_seam()
    _print_axes(result)
    frames = _frames(result, origin_size=100.0, tcp_size=80.0)
    o3d.visualization.draw_geometries(
        frames,
        window_name="红X为焊缝方向，从起点指向终点",
        width=1280,
        height=800,
    )


def save_measured_seam(path, result=None) -> Path:
    """按侧视保存两端 TCP。红轴应与两点连线重合。"""
    import open3d as o3d

    if result is None:
        result = compute_measured_seam()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    frames = _frames(result, origin_size=40.0, tcp_size=120.0)
    midpoint = (result.start_point + result.end_point) * 0.5
    eye = midpoint + np.array([900.0, -80.0, 420.0])
    renderer = o3d.visualization.rendering.OffscreenRenderer(1280, 720)
    renderer.scene.set_background([1.0, 1.0, 1.0, 1.0])
    material = o3d.visualization.rendering.MaterialRecord()
    material.shader = "defaultUnlit"
    line_material = o3d.visualization.rendering.MaterialRecord()
    line_material.shader = "unlitLine"
    line_material.line_width = 2.0
    for index, geometry in enumerate(frames):
        chosen = line_material if isinstance(geometry, o3d.geometry.LineSet) else material
        renderer.scene.add_geometry(f"g{index}", geometry, chosen)
    renderer.setup_camera(32.0, midpoint.tolist(), eye.tolist(), [0.0, 0.0, 1.0])
    o3d.io.write_image(str(path), renderer.render_to_image())
    return path


def _frames(result, origin_size: float, tcp_size: float):
    import open3d as o3d

    origin = o3d.geometry.TriangleMesh.create_coordinate_frame(size=origin_size)
    start = o3d.geometry.TriangleMesh.create_coordinate_frame(size=tcp_size)
    end = o3d.geometry.TriangleMesh.create_coordinate_frame(size=tcp_size)
    start.transform(kuka_pose_to_matrix(*result.start_kuka))
    end.transform(kuka_pose_to_matrix(*result.end_kuka))
    seam = o3d.geometry.LineSet()
    seam.points = o3d.utility.Vector3dVector([result.start_point, result.end_point])
    seam.lines = o3d.utility.Vector2iVector([[0, 1]])
    seam.colors = o3d.utility.Vector3dVector([[0.75, 0.15, 0.15]])
    return [origin, start, end, seam]


def _print_axes(result) -> None:
    travel = result.end_point - result.start_point
    travel = travel / np.linalg.norm(travel)
    print(result)
    print("焊缝方向", np.array2string(travel, precision=4))
    print("起点 X  ", np.array2string(result.T_start[:3, 0], precision=4), "点积", float(np.dot(result.T_start[:3, 0], travel)))
    print("起点 Y  ", np.array2string(result.T_start[:3, 1], precision=4))
    print("起点 Z  ", np.array2string(result.T_start[:3, 2], precision=4))


def main() -> None:
    parser = argparse.ArgumentParser(description="求正面焊缝两端点，并按 KUKA 姿态显示 X 沿焊缝")
    parser.add_argument("--save", type=Path, help="保存侧视图，不打开窗口")
    args = parser.parse_args()
    result = compute_measured_seam()
    if args.save is not None:
        _print_axes(result)
        print(save_measured_seam(args.save, result))
        return
    show_measured_seam(result)


if __name__ == "__main__":
    main()
