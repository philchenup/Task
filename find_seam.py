#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""正面平角焊缝两端点。

六次线扫和对应的机械臂 TCP 位姿：

- p1、T1 与 p2、T2：左侧焊缝上的两个测量点
- p3、T3 与 p4、T4：正面焊缝上的两个测量点
- p5、T5 与 p6、T6：右侧焊缝上的两个测量点

线扫点在传感器坐标系里是 (0, y, z)。Tcam 是线扫相对于法兰的位姿，
Tflange 是 TCP 相对于法兰的位姿，T1..T6 是 TCP 在同一基座标下的位姿。
点变到基座标：

    P = T_tcp @ inv(Tflange) @ Tcam @ [0, y, z, 1]^T

左侧焊缝直线由 P1、P2 确定，正面焊缝直线由 P3、P4 确定，右侧焊缝直线由
P5、P6 确定。起点是左侧直线与正面直线的交点，终点是右侧直线与正面直线的
交点。两条直线异面时，交点取公垂线段的中点。
P1..P6 拟合底面。两端姿态的 X 轴从起点指向终点，Z 轴与向上的底面法向量成
45°，Y 轴由右手定则确定。

KUKA 的 ABC 是 R = Rz(A) Ry(B) Rx(C)。显示或下发这组角度时必须用同一套
旋转。若改成 Rx(A) Ry(B) Rz(C)，同一组 ABC 的 X 轴会离开焊缝。

坐标单位与机器人位姿一致，KUKA 上为毫米。六次 TCP 必须在同一个基座标，
六次测量之间变位机不动。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation as R
from utils import matrix_to_euler

_MIN_LENGTH = 1e-6
_SINGULAR = 1e-8

_FALLBACK_Z = (
    np.array([0.0, 0.0, 1.0]),
    np.array([0.0, 1.0, 0.0]),
    np.array([1.0, 0.0, 0.0]),
)


@dataclass
class FrontWeldEndpoints:
    """正面焊缝两端点。起点在左侧焊缝一侧，终点在右侧焊缝一侧。"""

    start_point: np.ndarray
    end_point: np.ndarray
    T_start: np.ndarray
    T_end: np.ndarray
    x_axis: np.ndarray
    length: float
    start_kuka: tuple[float, float, float, float, float, float]
    end_kuka: tuple[float, float, float, float, float, float]
    base_points: dict[str, np.ndarray]
    left_gap: float
    right_gap: float

    def __repr__(self) -> str:
        s = self.start_kuka
        e = self.end_kuka
        return (
            "FrontWeldEndpoints("
            f"start=({s[0]:.3f}, {s[1]:.3f}, {s[2]:.3f}, "
            f"A={s[3]:.3f}, B={s[4]:.3f}, C={s[5]:.3f}), "
            f"end=({e[0]:.3f}, {e[1]:.3f}, {e[2]:.3f}, "
            f"A={e[3]:.3f}, B={e[4]:.3f}, C={e[5]:.3f}), "
            f"length={self.length:.3f}, "
            f"left_gap={self.left_gap:.3f}, right_gap={self.right_gap:.3f})"
        )


def kuka_pose_to_matrix(
    x: float, y: float, z: float, a: float, b: float, c: float
) -> np.ndarray:
    """
    KUKA XYZABC（毫米、度）转为 4x4 齐次变换矩阵。
    对应旋转顺序为 R = Rz(A) * Ry(B) * Rx(C)。
    """
    # 1. 创建 4x4 单位矩阵
    pose = np.eye(4)
    
    # 2. 使用 scipy 将欧拉角转换为旋转矩阵
    # 'ZYX' 表示外旋顺序，等价于内旋 'XYZ'
    # degrees=True 表示输入角度为度
    rot_matrix = R.from_euler('ZYX', [a, b, c], degrees=True).as_matrix()
    
    # 3. 填入旋转部分和平移部分
    pose[:3, :3] = rot_matrix
    pose[:3, 3] = [x, y, z]
    
    return pose

def transform_laser_point(
    point: np.ndarray,
    T_tcp: np.ndarray,
    Tflange: np.ndarray,
    Tcam: np.ndarray,
    tcp_name: str = "T_tcp",
) -> np.ndarray:
    """线扫点 (0, y, z) 变到 TCP 所在的基座标。"""
    laser = _as_laser_point(point)
    tcp = _as_rigid(T_tcp, tcp_name)
    flange = _as_rigid(Tflange, "Tflange")
    #cam = _as_rigid(Tcam, "Tcam")
    cam = Tcam
    homogeneous = np.array([laser[0], laser[1], laser[2], 1.0])
    base = tcp @ np.linalg.inv(flange) @ cam @ homogeneous
    return base[:3]


def intersect_lines(
    point_a: np.ndarray,
    point_b: np.ndarray,
    point_c: np.ndarray,
    point_d: np.ndarray,
    line_ab: str,
    line_cd: str,
) -> tuple[np.ndarray, float]:
    """直线 AB 与直线 CD 的交点。

    返回 (交点, 公垂线距离)。两线相交时距离为 0。
    异面时交点取公垂线段的中点，该点到两条直线的距离平方和最小。
    """
    origin_a = np.asarray(point_a, dtype=float).reshape(3)
    origin_c = np.asarray(point_c, dtype=float).reshape(3)
    direction_a = _unit(np.asarray(point_b, dtype=float).reshape(3) - origin_a, line_ab)
    direction_c = _unit(np.asarray(point_d, dtype=float).reshape(3) - origin_c, line_cd)
    parallel = float(np.dot(direction_a, direction_c))
    denom = 1.0 - parallel * parallel
    if denom < _SINGULAR:
        raise ValueError(f"{line_ab}与{line_cd}近似平行，无法确定交点")
    offset = origin_a - origin_c
    along_a = float(np.dot(direction_a, offset))
    along_c = float(np.dot(direction_c, offset))
    step_a = (parallel * along_c - along_a) / denom
    step_c = (along_c - parallel * along_a) / denom
    closest_a = origin_a + step_a * direction_a
    closest_c = origin_c + step_c * direction_c
    return 0.5 * (closest_a + closest_c), float(np.linalg.norm(closest_a - closest_c))


def _fit_bottom_normal(base_points: dict[str, np.ndarray]) -> np.ndarray:
    """用 P1..P6 的最佳拟合平面求底面法向量，方向尚未区分正反。"""
    cloud = np.stack(
        [np.asarray(base_points[name], dtype=float) for name in ("P1", "P2", "P3", "P4", "P5", "P6")]
    )
    centered = cloud - cloud.mean(axis=0)
    _, singular, vh = np.linalg.svd(centered, full_matrices=False)
    if float(singular[1]) < _MIN_LENGTH:
        raise ValueError("P1 到 P6 近似共线，无法拟合底面法向量")
    return np.asarray(vh[-1], dtype=float)


def _upward_normal(normal: np.ndarray, up: np.ndarray) -> np.ndarray:
    direction = _unit(normal, "底面法向量")
    if float(np.dot(direction, up)) < 0.0:
        return -direction
    return direction


def _z_from_bottom_normal(
    travel: np.ndarray, normal: np.ndarray, up: np.ndarray
) -> np.ndarray:
    """焊缝 Z 轴：与向上的底面法向量成 45°，并且垂直于焊缝方向。

    满足该夹角的方向有两个。取更朝上的一个；二者一样朝上时，绕焊缝 X 轴
    按右手方向转 45°。
    """
    x_unit = _unit(travel, "焊缝 X 方向")
    up = _unit(up, "向上方向")
    upward = _upward_normal(normal, up)
    perpendicular = upward - float(np.dot(upward, x_unit)) * x_unit
    span = float(np.linalg.norm(perpendicular))
    cosine_target = math.cos(math.radians(45.0))
    if span < cosine_target:
        raise ValueError("底面法向量与焊缝方向太接近，无法使 Z 轴与法向量成 45°")
    n_perp = perpendicular / span
    side = np.cross(x_unit, n_perp)
    cos_phi = cosine_target / span
    sin_phi = math.sqrt(max(0.0, 1.0 - cos_phi * cos_phi))
    tilted_positive = cos_phi * n_perp + sin_phi * side
    tilted_negative = cos_phi * n_perp - sin_phi * side
    if float(np.dot(tilted_negative, up)) > float(np.dot(tilted_positive, up)):
        return tilted_negative
    return tilted_positive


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
    p5,
    p6,
    T1: np.ndarray,
    T2: np.ndarray,
    T3: np.ndarray,
    T4: np.ndarray,
    T5: np.ndarray,
    T6: np.ndarray,
    Tcam: np.ndarray,
    Tflange: np.ndarray,
    z_hint: np.ndarray | None = None,
) -> FrontWeldEndpoints:
    """求正面焊缝的起点和终点。

    p1、p2 为左侧焊缝两点，p5、p6 为右侧焊缝两点，p3、p4 为正面焊缝两点。
    线扫坐标长度为 2 时按 (y, z) 处理并补 x = 0，
    长度为 3 时按传感器坐标系下的 (x, y, z)。
    P1..P6 拟合底面。X 从起点指向终点，Z 与向上的底面法向量成 45°，
    Y 由右手定则确定。不传 z_hint 时，向上方向取基座标 +Z。
    焊接方向相反时，对调左侧 (p1, T1)、(p2, T2) 与右侧 (p5, T5)、(p6, T6)。
    """
    samples = (
        (p1, T1, "P1", "T1"),
        (p2, T2, "P2", "T2"),
        (p3, T3, "P3", "T3"),
        (p4, T4, "P4", "T4"),
        (p5, T5, "P5", "T5"),
        (p6, T6, "P6", "T6"),
    )
    base_points = {
        name: transform_laser_point(point, pose, Tflange, Tcam, tcp_name)
        for point, pose, name, tcp_name in samples
    }
    start_point, left_gap = intersect_lines(
        base_points["P1"],
        base_points["P2"],
        base_points["P3"],
        base_points["P4"],
        "左侧焊缝直线",
        "正面焊缝直线",
    )
    end_point, right_gap = intersect_lines(
        base_points["P5"],
        base_points["P6"],
        base_points["P3"],
        base_points["P4"],
        "右侧焊缝直线",
        "正面焊缝直线",
    )
    travel = end_point - start_point
    if float(np.linalg.norm(travel)) < _MIN_LENGTH:
        raise ValueError("两个端点重合，无法确定从起点指向终点的 X 方向")

    if z_hint is None:
        z_hint = np.array([0.0, 0.0, 1.0])
    z_axis = _z_from_bottom_normal(travel, _fit_bottom_normal(base_points), z_hint)
    start_pose = pose_with_x_axis(start_point, travel, z_axis)
    end_pose = pose_with_x_axis(end_point, travel, z_axis)
    return FrontWeldEndpoints(
        start_point=start_point,
        end_point=end_point,
        T_start=start_pose,
        T_end=end_pose,
        x_axis=start_pose[:3, 0].copy(),
        length=float(np.linalg.norm(travel)),
        start_kuka=matrix_to_euler(start_pose),
        end_kuka=matrix_to_euler(end_pose),
        base_points=base_points,
        left_gap=left_gap,
        right_gap=right_gap,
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


def xyz_abc_to_matrix(x, y, z, A, B, C, degrees=True):
    """XYZABC 转为 4x4。旋转与 KUKA 一致：R = Rz(A) Ry(B) Rx(C)。

    A、B、C 分别绕 Z、Y、X。这样矩阵第一列仍是焊缝方向。
    degrees 为 False 时，A、B、C 按弧度读入。
    """
    if not degrees:
        A, B, C = (math.degrees(A), math.degrees(B), math.degrees(C))
    return kuka_pose_to_matrix(float(x), float(y), float(z), float(A), float(B), float(C))


def _x_angle_to_seam(pose: np.ndarray, travel: np.ndarray) -> float:
    """姿态 X 轴与焊缝方向的夹角，单位度。焊缝方向为单位向量。"""
    cosine = float(np.clip(np.dot(pose[:3, 0], travel), -1.0, 1.0))
    return math.degrees(math.acos(cosine))


def _raise_if_far(actual, expected, label: str, atol: float = 1e-6) -> None:
    difference = np.asarray(actual, dtype=float) - np.asarray(expected, dtype=float)
    if not np.allclose(actual, expected, atol=atol):
        raise RuntimeError(f"{label} 偏差 {float(np.linalg.norm(difference)):.6e}")


def _unit_direction(vector: np.ndarray) -> np.ndarray:
    direction = np.asarray(vector, dtype=float)
    return direction / np.linalg.norm(direction)


def _check_known_intersection() -> None:
    """共面直线交于已知点，异面直线交点在公垂线中点。"""
    corner = np.array([1.0, 2.0, 3.0])
    left_dir = _unit_direction(np.array([1.0, 1.0, 0.0]))
    front_dir = _unit_direction(np.array([0.0, 1.0, 1.0]))
    point, gap = intersect_lines(
        corner + 2.0 * left_dir,
        corner + 5.0 * left_dir,
        corner - front_dir,
        corner + 4.0 * front_dir,
        "左侧焊缝直线",
        "正面焊缝直线",
    )
    _raise_if_far(point, corner, "共面交点")
    if gap > 1e-8:
        raise RuntimeError(f"共面直线的公垂线距离应为 0，当前 {gap:.3e}")

    reversed_point, _ = intersect_lines(
        corner + 5.0 * left_dir,
        corner + 2.0 * left_dir,
        corner + 4.0 * front_dir,
        corner - front_dir,
        "左侧焊缝直线",
        "正面焊缝直线",
    )
    _raise_if_far(reversed_point, corner, "对调测点后的交点")

    skew_point, skew_gap = intersect_lines(
        np.array([0.0, -10.0, 0.0]),
        np.array([0.0, 10.0, 0.0]),
        np.array([10.0, 0.0, 4.0]),
        np.array([20.0, 0.0, 4.0]),
        "左侧焊缝直线",
        "正面焊缝直线",
    )
    _raise_if_far(skew_point, np.array([0.0, 0.0, 2.0]), "异面交点")
    if abs(skew_gap - 4.0) > 1e-8:
        raise RuntimeError(f"异面公垂线距离应为 4，当前 {skew_gap:.6f}")

    try:
        intersect_lines(
            np.array([0.0, 0.0, 0.0]),
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, 1.0, 0.0]),
            np.array([1.0, 1.0, 0.0]),
            "左侧焊缝直线",
            "正面焊缝直线",
        )
    except ValueError as exc:
        if "近似平行" not in str(exc):
            raise
        return
    raise RuntimeError("平行焊缝直线没有报错")


def _weld_on_lines(start: np.ndarray, end: np.ndarray, left_dir: np.ndarray, right_dir: np.ndarray):
    front_dir = end - start
    return (
        start - 40.0 * left_dir,
        start + 25.0 * left_dir,
        start + 0.2 * front_dir,
        start + 0.75 * front_dir,
        end - 35.0 * right_dir,
        end + 45.0 * right_dir,
    )


def _check_eye_calibration() -> None:
    """传感器坐标直接等于基座标时，端点仍是两侧直线与正面直线的交点。"""
    eye = np.eye(4)
    start = np.array([10.0, -20.0, 30.0])
    front_dir = _unit_direction(np.array([3.0, 1.0, 0.5]))
    end = start + 250.0 * front_dir
    points = _weld_on_lines(
        start,
        end,
        _unit_direction(np.array([-0.2, 2.0, 0.1])),
        _unit_direction(np.array([0.3, -1.5, 0.4])),
    )
    result = compute_front_weld_endpoints(*points, *([eye] * 6), eye, eye)
    _raise_if_far(result.start_point, start, "单位标定起点")
    _raise_if_far(result.end_point, end, "单位标定终点")
    if result.left_gap > 1e-8 or result.right_gap > 1e-8:
        raise RuntimeError("共面焊缝的交点间隙不为 0")
    if abs(result.length - 250.0) > 1e-6:
        raise RuntimeError(f"焊缝长度应为 250，当前 {result.length:.6f}")
    _check_travel_axis(result)


def _check_preserved_calibration(Tflange: np.ndarray, Tcam: np.ndarray) -> FrontWeldEndpoints:
    """用保留的 Tflange、Tlaser 把已知交点变到线扫坐标，再求回来。"""
    start = np.array([500.0, -200.0, 1800.0])
    front_dir = _unit_direction(np.array([3.0, 1.0, 0.5]))
    end = start + 250.0 * front_dir
    base_points = _weld_on_lines(
        start,
        end,
        _unit_direction(np.array([-0.2, 2.0, 0.1])),
        _unit_direction(np.array([0.3, -1.5, 0.4])),
    )
    tcp_values = (
        (100.0, -50.0, 400.0, 10.0, -20.0, 30.0),
        (120.0, -40.0, 410.0, -15.0, 25.0, 40.0),
        (140.0, -20.0, 420.0, 90.0, -35.0, 180.0),
        (160.0, 0.0, 430.0, 80.0, -35.0, 170.0),
        (180.0, 20.0, 440.0, -90.0, -30.0, -160.0),
        (200.0, 40.0, 450.0, -80.0, -25.0, -150.0),
    )
    poses = [kuka_pose_to_matrix(*values) for values in tcp_values]
    laser_points = [
        _base_to_laser(base, pose, Tflange, Tcam)
        for base, pose in zip(base_points, poses)
    ]
    result = compute_front_weld_endpoints(*laser_points, *poses, Tcam, Tflange)
    _raise_if_far(result.start_point, start, "标定链起点", atol=1e-4)
    _raise_if_far(result.end_point, end, "标定链终点", atol=1e-4)
    if result.left_gap > 1e-4 or result.right_gap > 1e-4:
        raise RuntimeError(
            f"标定链交点间隙过大 left={result.left_gap:.3e} right={result.right_gap:.3e}"
        )
    for label, pose in (("start", result.T_start), ("end", result.T_end)):
        restored = xyz_abc_to_matrix(*result.start_kuka if label == "start" else result.end_kuka)
        if not np.allclose(restored, pose, atol=1e-6):
            raise RuntimeError(f"{label} 的 KUKA 转角不能还原焊缝姿态")
    _check_travel_axis(result)
    return result


def _base_to_laser(base_point, T_tcp, Tflange, Tcam) -> np.ndarray:
    """transform_laser_point 的逆变换，只用于自检构造线扫坐标。"""
    base_h = np.array([base_point[0], base_point[1], base_point[2], 1.0])
    laser_h = np.linalg.inv(Tcam) @ Tflange @ np.linalg.inv(T_tcp) @ base_h
    return laser_h[:3]


def _check_travel_axis(result: FrontWeldEndpoints) -> None:
    travel = result.end_point - result.start_point
    travel = travel / np.linalg.norm(travel)
    upward = _upward_normal(_fit_bottom_normal(result.base_points), np.array([0.0, 0.0, 1.0]))
    for label, pose in (("start", result.T_start), ("end", result.T_end)):
        angle = _x_angle_to_seam(pose, travel)
        if angle > 1e-4:
            raise RuntimeError(f"{label} 的 X 轴没有沿焊缝方向，夹角 {angle:.6f} deg")
        z_angle = math.degrees(
            math.acos(float(np.clip(np.dot(pose[:3, 2], upward), -1.0, 1.0)))
        )
        if abs(z_angle - 45.0) > 1e-4:
            raise RuntimeError(f"{label} 的 Z 轴与底面法向量夹角 {z_angle:.6f} deg")
        if not np.allclose(np.cross(pose[:3, 0], pose[:3, 1]), pose[:3, 2], atol=1e-6):
            raise RuntimeError(f"{label} 的 Y 轴不满足右手定则")


def _check_flat_bottom() -> None:
    """水平底板上，Z 为绕焊缝方向右手转 45° 后的朝上方向。"""
    eye = np.eye(4)
    result = compute_front_weld_endpoints(
        (0.0, -40.0, 0.0),
        (0.0, 25.0, 0.0),
        (30.0, 0.0, 0.0),
        (70.0, 0.0, 0.0),
        (100.0, -15.0, 0.0),
        (100.0, 35.0, 0.0),
        *([eye] * 6),
        eye,
        eye,
    )
    _raise_if_far(result.start_point, np.array([0.0, 0.0, 0.0]), "平板起点")
    _raise_if_far(result.end_point, np.array([100.0, 0.0, 0.0]), "平板终点")
    cosine = math.cos(math.radians(45.0))
    sine = math.sin(math.radians(45.0))
    _raise_if_far(result.T_start[:3, 0], np.array([1.0, 0.0, 0.0]), "平板 X 轴")
    _raise_if_far(result.T_start[:3, 2], np.array([0.0, -sine, cosine]), "平板 Z 轴")
    _raise_if_far(result.T_start[:3, 1], np.array([0.0, cosine, sine]), "平板 Y 轴")
    _raise_if_far(result.T_end[:3, 2], result.T_start[:3, 2], "终点 Z 轴")


def _self_check(Tflange: np.ndarray, Tcam: np.ndarray) -> FrontWeldEndpoints:
    _check_known_intersection()
    _check_flat_bottom()
    _check_eye_calibration()
    return _check_preserved_calibration(Tflange, Tcam)


def _demo() -> None:
    # 法兰到 TCP 沿 Z 100 mm，线扫原点在法兰 (10, 20, 30) mm。
    Tflange = kuka_pose_to_matrix(14.62, -226.63,  443.88, 0.47,1.56,-137.13)
    print(Tflange)

    Tlaser = np.array([
    [-0.0123892,  0.999774, 0.0172757, -8.29194 ],
    [0.999107, 0.0130752,  -0.040177,   -113.507],
    [0.0403939, -0.0167625,  0.999043,   58.319],
    [ 0.0,       0.0,       0.0,         1.0   ]])

    Tcam = Tflange @ Tlaser
    _self_check(Tflange, Tcam)
    print("直线交点与 45° 姿态自检通过")

    # P1、P2 左侧焊缝，P3、P4 正面焊缝，P5、P6 右侧焊缝。
    # 正面两点是原先的两次正面扫描。左右原先各只有一个点，另一个先与它重复。
    robot = {
        "P1": np.array([751.86, -757.23, 1961.39, 137.81, -45.70, -172.67]),
        "P2": np.array([751.86, -757.23, 1961.39, 137.81, -45.70, -172.67]),
        "P3": np.array([831.01, -599.0, 1940.66, -179.91, -39.77, 179.714]),
        "P4": np.array([831.01, -352.91, 1923.77, -179.91, -39.77, 179.71]),
        "P5": np.array([654.37, -253.00, 1910.76, -96.7, -40.03, 176.92]),
        "P6": np.array([654.37, -253.00, 1910.76, -96.7, -40.03, 176.92]),
    }

    poses = []
    for point in robot.values():
        poses.append(
            kuka_pose_to_matrix(
                point[0], point[1], point[2], point[3], point[4], point[5]
            )
        )
    if np.allclose(robot["P1"], robot["P2"]) or np.allclose(robot["P5"], robot["P6"]):
        raise ValueError("左侧 P1、P2 和右侧 P5、P6 都需要两个不同的测点")
    result = compute_front_weld_endpoints(
        (0.0, -1.65, -101.29),
        (0.0, -1.65, -101.29),
        (0.0, 1.64, -135.54),
        (0.0, 6.72, -149.08),
        (0.0, 0.2, -175.47),
        (0.0, 0.2, -175.47),
        *poses,
        Tcam,
        Tflange,
    )
    print(result)
    print("start", result.start_kuka)
    print("end", result.end_kuka)

    travel = result.end_point - result.start_point
    travel = travel / np.linalg.norm(travel)
    # 显示用的矩阵必须由 KUKA 转角还原，X 才沿着起点指向终点。
    t1 = xyz_abc_to_matrix(*result.start_kuka)
    t2 = xyz_abc_to_matrix(*result.end_kuka)
    for label, pose, source in (
        ("start", t1, result.T_start),
        ("end", t2, result.T_end),
    ):
        angle = _x_angle_to_seam(pose, travel)
        print(f"{label} X 与焊缝夹角 {angle:.6f} deg")
        if angle > 1e-4 or not np.allclose(pose, source, atol=1e-6):
            raise RuntimeError(f"{label} 的 X 轴没有沿焊缝方向")

    weld_start = matrix_to_euler(t1, "ZYX")
    weld_end = matrix_to_euler(t2, "ZYX")
    print("焊缝起点姿态: ", weld_start)
    print("焊缝终点姿态: ", weld_end)

    import open3d as o3d

    world_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=200, origin=[0, 0, 0])
    p1_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=100, origin=[0, 0, 0])
    p1_frame.transform(t1)

    p2_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=100, origin=[0, 0, 0])
    p2_frame.transform(t2)

    # tcp位姿
    frame_t3 = o3d.geometry.TriangleMesh.create_coordinate_frame(size=50, origin=[0, 0, 0])
    T3tcp = kuka_pose_to_matrix(822.15,-354.72,1927.15,78.29,-7.81,-109.94)
    frame_t3.transform(T3tcp)

    # 法兰位姿
    frame_flange = o3d.geometry.TriangleMesh.create_coordinate_frame(size=80, origin=[0, 0, 0])
    Tf = T3tcp @ np.linalg.inv(Tflange)
    frame_flange.transform(Tf)

    # 激光
    frame_laser = o3d.geometry.TriangleMesh.create_coordinate_frame(size=50, origin=[0, 0, 0])
    Tlaser = Tcam
    frame_laser.transform(Tlaser)

    seam = o3d.geometry.LineSet()
    seam.points = o3d.utility.Vector3dVector([result.start_point, result.end_point])
    seam.lines = o3d.utility.Vector2iVector([[0, 1]])
    seam.colors = o3d.utility.Vector3dVector([[1.0, 0.4, 0.0]])

    o3d.visualization.draw_geometries(
        [world_frame, p1_frame, p2_frame],
        window_name="Open3D 坐标系与位姿显示",
        width=1024,
        height=768
    )

if __name__ == "__main__":
    _demo()
