"""正面平角焊缝两端点。

四次线扫和对应的机械臂 TCP 位姿：

- p1、T1：左侧红色竖直板与下方平板的平角焊缝点
- p2、T2 和 p3、T3：正面绿色平角焊缝上的两个测量点
- p4、T4：右侧黄色竖直板与下方平板的平角焊缝点

线扫点在传感器坐标系里是 (0, y, z)。Tcam 是线扫相对于法兰的位姿，
Tflange 是 TCP 相对于法兰的位姿，T1..T4 是 TCP 在同一基座标下的位姿。
这三组位姿直接传 KUKA XYZABC，或传 4x4 矩阵。函数内部按
R = Rz(A) Ry(B) Rx(C) 转成矩阵。点变到基座标：

    P = T_tcp @ inv(Tflange) @ Tcam @ [0, y, z, 1]^T

正面焊缝直线由 P2、P3 确定。侧板与正面焊缝垂直时，侧板上任意一点
到这条直线的垂足就是角点，所以起点取 P1 的垂足，终点取 P4 的垂足。
两端姿态的 X 轴都从起点指向终点。

坐标单位与机器人位姿一致，KUKA 上为毫米。四个 TCP 必须在同一个基座标，
四次测量之间变位机不动。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

_MIN_LENGTH = 1e-6
_SINGULAR = 1e-8

_FALLBACK_Z = (
    np.array([0.0, 0.0, 1.0]),
    np.array([0.0, 1.0, 0.0]),
    np.array([1.0, 0.0, 0.0]),
)


@dataclass
class FrontWeldEndpoints:
    """正面焊缝两端点。起点在红色板一侧，终点在黄色板一侧。"""

    start_point: np.ndarray
    end_point: np.ndarray
    T_start: np.ndarray
    T_end: np.ndarray
    x_axis: np.ndarray
    length: float
    start_kuka: tuple[float, float, float, float, float, float]
    end_kuka: tuple[float, float, float, float, float, float]
    base_points: dict[str, np.ndarray]
    p1_distance: float
    p4_distance: float

    def __repr__(self) -> str:
        s = self.start_kuka
        e = self.end_kuka
        return (
            "FrontWeldEndpoints("
            f"start=({s[0]:.3f}, {s[1]:.3f}, {s[2]:.3f}, "
            f"A={s[3]:.3f}, B={s[4]:.3f}, C={s[5]:.3f}), "
            f"end=({e[0]:.3f}, {e[1]:.3f}, {e[2]:.3f}, "
            f"A={e[3]:.3f}, B={e[4]:.3f}, C={e[5]:.3f}), "
            f"length={self.length:.3f})"
        )


def kuka_pose_to_matrix(
    x: float, y: float, z: float, a: float, b: float, c: float
) -> np.ndarray:
    """KUKA XYZABC（毫米、度）转为 4x4。R = Rz(A) Ry(B) Rx(C)。"""
    ra, rb, rc = np.radians((a, b, c))
    ca, sa = math.cos(ra), math.sin(ra)
    cb, sb = math.cos(rb), math.sin(rb)
    cc, sc = math.cos(rc), math.sin(rc)
    pose = np.eye(4)
    pose[:3, :3] = (
        (ca * cb, ca * sb * sc - sa * cc, ca * sb * cc + sa * sc),
        (sa * cb, sa * sb * sc + ca * cc, sa * sb * cc - ca * sc),
        (-sb, cb * sc, cb * cc),
    )
    pose[:3, 3] = (x, y, z)
    return pose


def matrix_to_kuka_pose(
    pose: np.ndarray,
) -> tuple[float, float, float, float, float, float]:
    """4x4 转为 KUKA XYZABC，角度范围 [-180, 180] 度。"""
    rotation = np.asarray(pose, dtype=float)[:3, :3]
    sy = math.hypot(rotation[0, 0], rotation[1, 0])
    if sy > _SINGULAR:
        angle_a = math.atan2(rotation[1, 0], rotation[0, 0])
        angle_b = math.atan2(-rotation[2, 0], sy)
        angle_c = math.atan2(rotation[2, 1], rotation[2, 2])
    else:
        # B = ±90° 时 A 与 C 绕同一轴，A 取 0，转角并进 C。
        angle_a = 0.0
        angle_b = math.atan2(-rotation[2, 0], sy)
        angle_c = math.atan2(-rotation[1, 2], rotation[1, 1])
    return (
        float(pose[0, 3]),
        float(pose[1, 3]),
        float(pose[2, 3]),
        math.degrees(angle_a),
        math.degrees(angle_b),
        math.degrees(angle_c),
    )


def transform_laser_point(
    point: np.ndarray,
    T_tcp: np.ndarray,
    Tflange: np.ndarray,
    Tcam: np.ndarray,
) -> np.ndarray:
    """线扫点 (0, y, z) 变到 TCP 所在的基座标。"""
    laser = _as_laser_point(point)
    tcp = _as_rigid(T_tcp, "T_tcp")
    flange = _as_rigid(Tflange, "Tflange")
    cam = _as_rigid(Tcam, "Tcam")
    homogeneous = np.array([laser[0], laser[1], laser[2], 1.0])
    base = tcp @ np.linalg.inv(flange) @ cam @ homogeneous
    return base[:3]


def project_point_to_line(
    point: np.ndarray, origin: np.ndarray, direction: np.ndarray
) -> tuple[np.ndarray, float]:
    """点到直线的垂足。direction 必须是单位向量，返回 (垂足, 点到直线距离)。"""
    offset = np.asarray(point, dtype=float) - np.asarray(origin, dtype=float)
    foot = np.asarray(origin, dtype=float) + float(np.dot(offset, direction)) * direction
    return foot, float(np.linalg.norm(point - foot))


def pose_with_x_axis(
    origin: np.ndarray, x_axis: np.ndarray, z_hint: np.ndarray
) -> np.ndarray:
    """构造姿态：X 沿给定方向，Z 取 z_hint 在垂直于 X 的平面上的投影。"""
    x_unit = _unit(np.asarray(x_axis, dtype=float), "焊缝 X 方向")
    hint = np.asarray(z_hint, dtype=float).reshape(3)
    if not np.all(np.isfinite(hint)):
        raise ValueError("z_hint 含有非有限数值")
    z_unit = _perpendicular_z(hint, x_unit)
    y_unit = _unit(np.cross(z_unit, x_unit), "焊缝 Y 方向")
    z_unit = np.cross(x_unit, y_unit)
    pose = np.eye(4)
    pose[:3, 0] = x_unit
    pose[:3, 1] = y_unit
    pose[:3, 2] = z_unit
    pose[:3, 3] = np.asarray(origin, dtype=float)
    return pose


def compute_front_weld_endpoints(
    p1,
    p2,
    p3,
    p4,
    T1,
    T2,
    T3,
    T4,
    Tcam,
    Tflange,
    z_hint: np.ndarray | None = None,
) -> FrontWeldEndpoints:
    """求正面绿色平角焊缝的起点和终点。

    p1..p4 为线扫坐标，长度为 2 时按 (y, z) 处理并补 x = 0，
    长度为 3 时按传感器坐标系下的 (x, y, z)。
    T1..T4、Tcam、Tflange 传 KUKA (X, Y, Z, A, B, C)，或传 4x4 矩阵。
    XYZABC 在函数内按 R = Rz(A) Ry(B) Rx(C) 转成矩阵。
    不传 z_hint 时，用 T2、T3 的 TCP Z 轴平均值保留焊枪倾角。
    焊接方向相反时，对调 (p1, T1) 与 (p4, T4)。
    """
    T1 = _as_pose(T1, "T1")
    T2 = _as_pose(T2, "T2")
    T3 = _as_pose(T3, "T3")
    T4 = _as_pose(T4, "T4")
    Tcam = _as_pose(Tcam, "Tcam")
    Tflange = _as_pose(Tflange, "Tflange")
    base_points = {
        "P1": transform_laser_point(p1, T1, Tflange, Tcam),
        "P2": transform_laser_point(p2, T2, Tflange, Tcam),
        "P3": transform_laser_point(p3, T3, Tflange, Tcam),
        "P4": transform_laser_point(p4, T4, Tflange, Tcam),
    }
    start_side = base_points["P1"]
    line_from = base_points["P2"]
    line_to = base_points["P3"]
    end_side = base_points["P4"]

    span = line_to - line_from
    if float(np.linalg.norm(span)) < _MIN_LENGTH:
        raise ValueError("p2 与 p3 距离过近，无法确定正面焊缝直线")
    line_direction = span / np.linalg.norm(span)
    start_point, p1_distance = project_point_to_line(
        start_side, line_from, line_direction
    )
    end_point, p4_distance = project_point_to_line(
        end_side, line_from, line_direction
    )
    travel = end_point - start_point
    if float(np.linalg.norm(travel)) < _MIN_LENGTH:
        raise ValueError("两个端点重合，无法确定从起点指向终点的 X 方向")

    if z_hint is None:
        z_hint = _average_tcp_z(T2, T3)
    start_pose = pose_with_x_axis(start_point, travel, z_hint)
    end_pose = pose_with_x_axis(end_point, travel, z_hint)
    return FrontWeldEndpoints(
        start_point=start_point,
        end_point=end_point,
        T_start=start_pose,
        T_end=end_pose,
        x_axis=start_pose[:3, 0].copy(),
        length=float(np.linalg.norm(travel)),
        start_kuka=matrix_to_kuka_pose(start_pose),
        end_kuka=matrix_to_kuka_pose(end_pose),
        base_points=base_points,
        p1_distance=p1_distance,
        p4_distance=p4_distance,
    )


def _as_laser_point(point) -> np.ndarray:
    values = np.asarray(point, dtype=float).reshape(-1)
    if values.size == 2:
        laser = np.array([0.0, values[0], values[1]])
    elif values.size == 3:
        laser = values.astype(float, copy=True)
    else:
        raise ValueError(f"线扫点必须是 (y, z) 或 (x, y, z)，当前长度 {values.size}")
    if not np.all(np.isfinite(laser)):
        raise ValueError("线扫点含有非有限数值")
    return laser


def _as_pose(pose, name: str) -> np.ndarray:
    """4x4 原样使用。KUKA XYZABC 六个值按 Rz(A) Ry(B) Rx(C) 转成矩阵。"""
    values = np.asarray(pose, dtype=float)
    if values.shape == (4, 4):
        return _as_rigid(values, name)
    flat = values.reshape(-1)
    if flat.size == 6:
        return kuka_pose_to_matrix(*flat)
    raise ValueError(f"{name} 需要 4x4 矩阵或 KUKA XYZABC，当前形状 {values.shape}")


def _as_rigid(pose: np.ndarray, name: str) -> np.ndarray:
    matrix = np.asarray(pose, dtype=float)
    if matrix.shape != (4, 4):
        raise ValueError(f"{name} 必须是 4x4 齐次矩阵，当前形状 {matrix.shape}")
    if not np.all(np.isfinite(matrix)):
        raise ValueError(f"{name} 含有非有限数值")
    determinant = float(np.linalg.det(matrix[:3, :3]))
    if abs(determinant - 1.0) > 1e-3:
        raise ValueError(f"{name} 的旋转部分行列式应为 1，当前 {determinant:.6f}")
    return matrix


def _unit(vector: np.ndarray, name: str) -> np.ndarray:
    length = float(np.linalg.norm(vector))
    if length < _MIN_LENGTH:
        raise ValueError(f"{name} 的长度过小 ({length:.3e})")
    return np.asarray(vector, dtype=float) / length


def _perpendicular_z(z_hint: np.ndarray, x_unit: np.ndarray) -> np.ndarray:
    candidates = (np.asarray(z_hint, dtype=float), *_FALLBACK_Z)
    for candidate in candidates:
        projected = candidate - float(np.dot(candidate, x_unit)) * x_unit
        if float(np.linalg.norm(projected)) >= _MIN_LENGTH:
            return projected / np.linalg.norm(projected)
    raise ValueError("无法由 z_hint 构成与 X 垂直的 Z 轴")


def _average_tcp_z(T2: np.ndarray, T3: np.ndarray) -> np.ndarray:
    z2 = _tcp_z(T2, "T2")
    z3 = _tcp_z(T3, "T3")
    averaged = z2 + z3
    if float(np.linalg.norm(averaged)) < _MIN_LENGTH:
        return z2
    return averaged


def _tcp_z(pose: np.ndarray, name: str) -> np.ndarray:
    matrix = _as_rigid(pose, name)
    return _unit(matrix[:3, 2], f"{name} 的 Z 轴")


def _demo() -> None:
    # 法兰到 TCP 沿 Z 100 mm，线扫原点在法兰 (10, 20, 30) mm。
    # 基座标下正面焊缝在 X 轴上，从 (0, 0, 0) 到 (50, 0, 0)。
    # TCP 平移已扣掉标定，使线扫点 (0, 0, 0) 落到下面的基座标点。
    world = (
        np.array([0.0, -30.0, 0.0]),
        np.array([10.0, 0.0, 0.0]),
        np.array([40.0, 0.0, 0.0]),
        np.array([50.0, 20.0, 0.0]),
    )
    poses = [
        (point[0] - 10.0, point[1] - 20.0, point[2] + 70.0, 0.0, 0.0, 0.0)
        for point in world
    ]
    result = compute_front_weld_endpoints(
        (0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0),
        *poses,
        (10, 20, 30, 0, 0, 0),
        (0, 0, 100, 0, 0, 0),
    )
    print(result)
    print("start", result.start_kuka)
    print("end", result.end_kuka)


if __name__ == "__main__":
    _demo()
