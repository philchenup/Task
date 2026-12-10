#!/usr/bin/env python3
"""把一个 PLY 点云分成两簇，拟合每簇的最大平面，并计算外接圆直径。

分割：沿第一主成分找最大间隙。两团点像图里那样明显分开时，间隙就是分界；
没有明显间隙时改用 K-Means，仍然分成两簇。

最大平面：在距离阈值内包含点数最多的平面（RANSAC 采样，再用 SVD 精修）。
点已经共面时直接用最小二乘平面。

外接圆：把用于计算的点正交投影到该平面，求能盖住这些投影点的最小圆
（最小外接圆）。报告的直径就是这个圆的直径，单位与点云坐标一致。
点云测量里说的外接圆直径，指的就是这个值。

示例：
    python scripts/fit_plane_circles.py scan.ply
    python scripts/fit_plane_circles.py scan.ply --distance 0.2 --json
    python scripts/fit_plane_circles.py scan.ply --visualize
    python scripts/fit_plane_circles.py scan.ply --save-view result.png

可视化使用 Open3D。窗口里簇 1 是暗红色点、黄色外接圆，簇 2 是蓝色点、青色外接圆，
离群点是黄色。圆带和辐线画在拟合平面上，箭头沿平面法向。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np


class PlyError(ValueError):
    """PLY 文件无法按点云读取。"""


_PLY_TYPES: dict[str, tuple[str, int]] = {
    "char": ("i1", 1),
    "int8": ("i1", 1),
    "uchar": ("u1", 1),
    "uint8": ("u1", 1),
    "short": ("i2", 2),
    "int16": ("i2", 2),
    "ushort": ("u2", 2),
    "uint16": ("u2", 2),
    "int": ("i4", 4),
    "int32": ("i4", 4),
    "uint": ("u4", 4),
    "uint32": ("u4", 4),
    "float": ("f4", 4),
    "float32": ("f4", 4),
    "double": ("f8", 8),
    "float64": ("f8", 8),
}

_METHOD_GAP = "principal-gap"
_METHOD_KMEANS = "k-means"
_METHOD_LABELS = {
    _METHOD_GAP: "主方向最大间隙",
    _METHOD_KMEANS: "K-Means（两团点没有明显间隙）",
}


@dataclass
class ClusterResult:
    index: int
    point_count: int
    inlier_count: int
    normal: np.ndarray
    d: float
    threshold: float
    diameter: float
    radius: float
    center: np.ndarray
    centroid: np.ndarray
    points: np.ndarray | None = None
    inlier_mask: np.ndarray | None = None

    def to_dict(self) -> dict:
        return {
            "index": self.index,
            "point_count": self.point_count,
            "inlier_count": self.inlier_count,
            "inlier_ratio": self.inlier_count / self.point_count,
            "plane": {
                "normal": [float(v) for v in self.normal],
                "d": self.d,
                "equation": format_plane(self.normal, self.d),
            },
            "distance_threshold": self.threshold,
            "circle": {
                "diameter": self.diameter,
                "radius": self.radius,
                "center": [float(v) for v in self.center],
            },
            "centroid": [float(v) for v in self.centroid],
        }


@dataclass
class Analysis:
    point_count: int
    removed_non_finite: int
    split_method: str
    circle_points: str
    clusters: list[ClusterResult]

    def to_dict(self) -> dict:
        return {
            "point_count": self.point_count,
            "removed_non_finite": self.removed_non_finite,
            "split_method": self.split_method,
            "circle_points": self.circle_points,
            "clusters": [cluster.to_dict() for cluster in self.clusters],
        }


def read_ply(path: str | Path) -> np.ndarray:
    """读取 PLY 顶点的 x/y/z，返回形状 (N, 3) 的 float64 数组。

    支持 ASCII、小端二进制、大端二进制。顶点可以带颜色、法向等标量属性。
    """
    data = Path(path).read_bytes()
    if data.startswith(b"\xef\xbb\xbf"):
        data = data[3:]
    if not data.startswith(b"ply"):
        raise PlyError(f"不是 PLY 文件: {path}")

    marker = data.find(b"end_header")
    if marker < 0:
        raise PlyError("PLY 头里没有 end_header")
    header = data[:marker].decode("latin-1")
    body_start = marker + len(b"end_header")
    if data[body_start : body_start + 2] == b"\r\n":
        body_start += 2
    elif body_start < len(data) and data[body_start : body_start + 1] in (b"\n", b"\r"):
        body_start += 1
    body = data[body_start:]

    file_format, elements = _parse_ply_header(header)
    vertex = next((item for item in elements if item["name"] == "vertex"), None)
    if vertex is None:
        raise PlyError("PLY 中没有 vertex 元素")

    names = [prop[0] for prop in vertex["props"]]
    lowered = [name.lower() for name in names]
    try:
        ix, iy, iz = lowered.index("x"), lowered.index("y"), lowered.index("z")
    except ValueError as exc:
        raise PlyError("vertex 元素缺少 x/y/z 属性") from exc

    if file_format == "ascii":
        return _read_ascii_vertices(body, elements, vertex, (ix, iy, iz))
    endian = "<" if file_format == "binary_little_endian" else ">"
    return _read_binary_vertices(body, elements, vertex, endian, (names[ix], names[iy], names[iz]))


def _parse_ply_header(header: str) -> tuple[str, list[dict]]:
    file_format = None
    elements: list[dict] = []
    current: dict | None = None
    for raw_line in header.splitlines():
        line = raw_line.strip()
        if not line or line == "ply" or line.startswith("comment") or line.startswith("obj_info"):
            continue
        parts = line.split()
        key = parts[0]
        if key == "format":
            if len(parts) < 2 or parts[1] not in {
                "ascii",
                "binary_little_endian",
                "binary_big_endian",
            }:
                raise PlyError(f"不支持的 PLY format: {line}")
            file_format = parts[1]
        elif key == "element":
            if len(parts) != 3:
                raise PlyError(f"无法解析元素行: {line}")
            current = {"name": parts[1], "count": int(parts[2]), "props": []}
            elements.append(current)
        elif key == "property":
            if current is None:
                raise PlyError("property 出现在 element 之前")
            if len(parts) >= 2 and parts[1] == "list":
                current["props"].append(("list", parts[1:]))
            elif len(parts) == 3:
                if parts[1] not in _PLY_TYPES:
                    raise PlyError(f"不支持的属性类型: {parts[1]}")
                current["props"].append((parts[2], parts[1]))
            else:
                raise PlyError(f"无法解析属性行: {line}")
        else:
            continue
    if file_format is None:
        raise PlyError("PLY 头里没有 format")
    return file_format, elements


def _read_ascii_vertices(
    body: bytes,
    elements: list[dict],
    vertex: dict,
    xyz_index: tuple[int, int, int],
) -> np.ndarray:
    lines = body.decode("latin-1").splitlines()
    cursor = 0
    vertex_lines: list[str] | None = None
    for element in elements:
        count = element["count"]
        chunk = lines[cursor : cursor + count]
        if len(chunk) < count:
            raise PlyError(
                f"PLY 数据行不足，读取 {element['name']} 时期望 {count} 行，实际 {len(chunk)} 行"
            )
        cursor += count
        if element is vertex:
            vertex_lines = chunk
            break
    if vertex_lines is None:
        raise PlyError("PLY 中没有 vertex 元素")

    ix, iy, iz = xyz_index
    needed = max(ix, iy, iz) + 1
    points = np.empty((len(vertex_lines), 3), dtype=np.float64)
    for row, line in enumerate(vertex_lines):
        values = line.split()
        if len(values) < needed:
            raise PlyError(f"第 {row + 1} 个顶点字段不足: {line}")
        try:
            points[row, 0] = float(values[ix])
            points[row, 1] = float(values[iy])
            points[row, 2] = float(values[iz])
        except ValueError as exc:
            raise PlyError(f"第 {row + 1} 个顶点坐标无法解析: {line}") from exc
    return points


def _read_binary_vertices(
    body: bytes,
    elements: list[dict],
    vertex: dict,
    endian: str,
    xyz_names: tuple[str, str, str],
) -> np.ndarray:
    if any(prop[0] == "list" for prop in vertex["props"]):
        raise PlyError("暂不支持带 list 属性的 vertex 元素")

    offset = 0
    for element in elements:
        if element is vertex:
            break
        if any(prop[0] == "list" for prop in element["props"]):
            raise PlyError(f"vertex 之前的元素 {element['name']} 含 list 属性，无法跳过")
        offset += element["count"] * _stride(element["props"])

    names: list[str] = []
    formats: list[str] = []
    offsets: list[int] = []
    cursor = 0
    for name, type_name in vertex["props"]:
        code, size = _PLY_TYPES[type_name]
        names.append(name)
        formats.append(endian + code)
        offsets.append(cursor)
        cursor += size
    stride = cursor
    count = vertex["count"]
    need = count * stride
    if len(body) < offset + need:
        raise PlyError(
            f"二进制顶点数据不够: 需要 {need} 字节，实际 {max(0, len(body) - offset)} 字节"
        )

    record = np.dtype(
        {"names": names, "formats": formats, "offsets": offsets, "itemsize": stride}
    )
    raw = np.frombuffer(body, dtype=record, count=count, offset=offset)
    x_name, y_name, z_name = xyz_names
    return np.column_stack((raw[x_name], raw[y_name], raw[z_name])).astype(np.float64, copy=False)


def _stride(props: list[tuple]) -> int:
    total = 0
    for name, type_name in props:
        if name == "list":
            raise PlyError("无法计算 list 属性的固定长度")
        total += _PLY_TYPES[type_name][1]
    return total


def split_two_clusters(
    points: np.ndarray,
    seed: int = 0,
) -> tuple[list[np.ndarray], str]:
    """把点云分成两簇。

    先投影到第一主成分。如果最大空隙同时不小于正向间距中位数的 5 倍、
    也不小于投影全长的 5%，就从空隙切开；否则用 K-Means。
    返回的两簇按投影均值从小到大排列。
    """
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) < 2:
        raise ValueError("至少需要 2 个点才能分成两部分")
    if float(np.max(pts.max(axis=0) - pts.min(axis=0))) <= 1e-15:
        raise ValueError("所有点重合，无法分成两部分")

    center = pts.mean(axis=0)
    _, _, vh = np.linalg.svd(pts - center, full_matrices=False)
    axis = vh[0]
    projection = (pts - center) @ axis
    order = np.argsort(projection, kind="mergesort")
    projected = projection[order]
    gaps = np.diff(projected)
    span = float(projected[-1] - projected[0])
    positive = gaps[gaps > 0]
    median_gap = float(np.median(positive)) if len(positive) else 0.0
    gap_index = int(np.argmax(gaps))
    max_gap = float(gaps[gap_index])
    separated = span > 0 and max_gap >= max(5.0 * median_gap, 0.05 * span)
    if separated:
        left = order[: gap_index + 1]
        right = order[gap_index + 1 :]
        clusters = [pts[left].copy(), pts[right].copy()]
        method = _METHOD_GAP
    else:
        clusters = _kmeans2(pts, seed=seed)
        method = _METHOD_KMEANS

    means = [float((cluster.mean(axis=0) - center) @ axis) for cluster in clusters]
    clusters = [clusters[i] for i in np.argsort(means)]
    return clusters, method


def _kmeans2(points: np.ndarray, seed: int, iterations: int = 40) -> list[np.ndarray]:
    """用相距最远的两个点初始化，把点分成两簇。"""
    rng = np.random.default_rng(seed)
    start = int(rng.integers(len(points)))
    first = points[start]
    second = points[int(np.argmax(np.sum((points - first) ** 2, axis=1)))]
    first = points[int(np.argmax(np.sum((points - second) ** 2, axis=1)))]
    for _ in range(iterations):
        dist_first = np.sum((points - first) ** 2, axis=1)
        dist_second = np.sum((points - second) ** 2, axis=1)
        mask = dist_first <= dist_second
        if not mask.any() or mask.all():
            break
        next_first = points[mask].mean(axis=0)
        next_second = points[~mask].mean(axis=0)
        if np.allclose(next_first, first) and np.allclose(next_second, second):
            first, second = next_first, next_second
            break
        first, second = next_first, next_second

    dist_first = np.sum((points - first) ** 2, axis=1)
    dist_second = np.sum((points - second) ** 2, axis=1)
    mask = dist_first <= dist_second
    if not mask.any() or mask.all():
        projection = points @ _principal_axis(points)
        median = np.median(projection)
        mask = projection <= median
        if not mask.any() or mask.all():
            mask = np.zeros(len(points), dtype=bool)
            mask[: len(points) // 2] = True
    return [points[mask].copy(), points[~mask].copy()]


def _principal_axis(points: np.ndarray) -> np.ndarray:
    centered = points - points.mean(axis=0)
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    return vh[0]


def fit_dominant_plane(
    points: np.ndarray,
    distance: float | None = None,
    iterations: int = 1000,
    seed: int = 0,
) -> tuple[np.ndarray, float, np.ndarray, float]:
    """拟合点数最多的平面。

    返回单位法向、平面偏移 d（法向 · x + d = 0）、内点掩码、实际使用的距离阈值。
    点到平面的距离不超过阈值时算作内点。未指定阈值时，取该簇包围盒对角线的 1%。
    """
    pts = np.asarray(points, dtype=np.float64)
    count = len(pts)
    if count < 3:
        raise ValueError(f"拟合平面至少需要 3 个点，当前只有 {count} 个")
    span = pts.max(axis=0) - pts.min(axis=0)
    if float(np.max(span)) <= 1e-15:
        raise ValueError("点全部重合，无法拟合平面")
    if distance is None:
        distance = max(float(np.linalg.norm(span)) * 0.01, 1e-9)
    if distance <= 0:
        raise ValueError("距离阈值必须为正数")

    normal, plane_d = _fit_svd_plane(pts)
    residual = np.abs(pts @ normal + plane_d)
    if float(residual.max()) <= distance:
        return _refine_plane(pts, np.ones(count, dtype=bool), distance)

    best_inliers = residual <= distance
    best_count = int(best_inliers.sum())
    rng = np.random.default_rng(seed)
    for _ in range(iterations):
        chosen = rng.choice(count, size=3, replace=False)
        plane = _plane_from_three(pts[chosen[0]], pts[chosen[1]], pts[chosen[2]])
        if plane is None:
            continue
        candidate_normal, candidate_d = plane
        dist = np.abs(pts @ candidate_normal + candidate_d)
        inlier_count = int(np.count_nonzero(dist <= distance))
        if inlier_count > best_count:
            best_count = inlier_count
            best_inliers = dist <= distance
            if best_count == count:
                break
    if best_count < 3:
        raise ValueError("找不到包含至少 3 个点的平面")
    return _refine_plane(pts, best_inliers, distance)


def _fit_svd_plane(points: np.ndarray) -> tuple[np.ndarray, float]:
    centroid = points.mean(axis=0)
    _, _, vh = np.linalg.svd(points - centroid, full_matrices=False)
    normal = np.asarray(vh[-1], dtype=np.float64)
    length = float(np.linalg.norm(normal))
    if length == 0.0:
        raise ValueError("无法确定平面法向")
    normal = normal / length
    dominant = int(np.argmax(np.abs(normal)))
    if normal[dominant] < 0.0:
        normal = -normal
    return normal, -float(normal @ centroid)


def _plane_from_three(
    first: np.ndarray,
    second: np.ndarray,
    third: np.ndarray,
) -> tuple[np.ndarray, float] | None:
    normal = np.cross(second - first, third - first)
    length = float(np.linalg.norm(normal))
    if length < 1e-12:
        return None
    normal = normal / length
    dominant = int(np.argmax(np.abs(normal)))
    if normal[dominant] < 0.0:
        normal = -normal
    return normal, -float(normal @ first)


def _refine_plane(
    points: np.ndarray,
    inliers: np.ndarray,
    distance: float,
) -> tuple[np.ndarray, float, np.ndarray, float]:
    inliers = np.asarray(inliers, dtype=bool).copy()
    normal: np.ndarray | None = None
    plane_d: float | None = None
    for _ in range(6):
        if int(inliers.sum()) < 3:
            break
        normal, plane_d = _fit_svd_plane(points[inliers])
        updated = np.abs(points @ normal + plane_d) <= distance
        if int(updated.sum()) < 3 or np.array_equal(updated, inliers):
            break
        inliers = updated
    if normal is None or plane_d is None or int(inliers.sum()) < 3:
        raise ValueError("平面拟合失败")
    return normal, plane_d, inliers, float(distance)


def project_to_plane(
    points: np.ndarray,
    normal: np.ndarray,
    plane_d: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """把点正交投影到平面，返回平面坐标、平面原点、以及平面内的两个单位轴。"""
    origin = points.mean(axis=0)
    origin = origin - (float(origin @ normal) + plane_d) * normal
    tangent, bitangent = _plane_basis(normal)
    relative = points - origin
    coords = np.column_stack((relative @ tangent, relative @ bitangent))
    return coords, origin, tangent, bitangent


def _plane_basis(normal: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    reference = (
        np.array([1.0, 0.0, 0.0])
        if abs(float(normal[0])) < 0.9
        else np.array([0.0, 1.0, 0.0])
    )
    tangent = np.cross(normal, reference)
    tangent = tangent / np.linalg.norm(tangent)
    bitangent = np.cross(normal, tangent)
    return tangent, bitangent


def min_enclosing_circle(points: np.ndarray, seed: int = 0) -> tuple[np.ndarray, float]:
    """返回覆盖全部二维点的最小圆的圆心和半径。"""
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) == 0:
        raise ValueError("没有点，无法计算外接圆")
    hull = _convex_hull_2d(pts)
    if len(hull) == 1:
        return hull[0].copy(), 0.0
    if len(hull) == 2:
        return _diametral(hull[0], hull[1])

    first, second = _max_distance_pair(hull)
    center, radius = _diametral(first, second)
    if _encloses(center, radius, hull):
        return center, radius

    center, radius = _welzl_circle(hull, seed=seed)
    distances = np.linalg.norm(hull - center, axis=1)
    radius = max(radius, float(distances.max()))
    return center, radius


def enclosing_circle_diameter(points: np.ndarray, seed: int = 0) -> float:
    """最小外接圆的直径。"""
    _, radius = min_enclosing_circle(points, seed=seed)
    return 2.0 * radius


def _convex_hull_2d(points: np.ndarray) -> np.ndarray:
    unique = np.unique(points, axis=0)
    if len(unique) <= 1:
        return unique
    order = np.lexsort((unique[:, 1], unique[:, 0]))
    ordered = unique[order]

    def build(sequence: np.ndarray) -> list[np.ndarray]:
        chain: list[np.ndarray] = []
        for point in sequence:
            while len(chain) >= 2 and _cross_2d(chain[-2], chain[-1], point) <= 0.0:
                chain.pop()
            chain.append(point)
        return chain

    lower = build(ordered)
    upper = build(ordered[::-1])
    hull = lower[:-1] + upper[:-1]
    return np.asarray(hull, dtype=np.float64)


def _cross_2d(origin: np.ndarray, first: np.ndarray, second: np.ndarray) -> float:
    return float(
        (first[0] - origin[0]) * (second[1] - origin[1])
        - (first[1] - origin[1]) * (second[0] - origin[0])
    )


def _diametral(first: np.ndarray, second: np.ndarray) -> tuple[np.ndarray, float]:
    center = (first + second) / 2.0
    radius = float(np.linalg.norm(first - second) / 2.0)
    return center, radius


def _contains(center: np.ndarray, radius: float, point: np.ndarray) -> bool:
    if not np.isfinite(radius) or radius < 0.0:
        return False
    delta = point - center
    distance_sq = float(delta @ delta)
    radius_sq = radius * radius
    tolerance = 1e-10 * max(1.0, radius_sq) + 1e-14
    return distance_sq <= radius_sq + tolerance


def _encloses(center: np.ndarray, radius: float, points: np.ndarray) -> bool:
    return all(_contains(center, radius, point) for point in points)


def _mec_three(first: np.ndarray, second: np.ndarray, third: np.ndarray) -> tuple[np.ndarray, float]:
    """三个点的最小外接圆。钝角或直角时用最长边作直径。"""
    side_c = float(np.sum((second - first) ** 2))
    side_b = float(np.sum((third - first) ** 2))
    side_a = float(np.sum((third - second) ** 2))
    if side_c + side_b <= side_a:
        return _diametral(second, third)
    if side_c + side_a <= side_b:
        return _diametral(first, third)
    if side_b + side_a <= side_c:
        return _diametral(first, second)
    return _circumcircle(first, second, third)


def _circumcircle(first: np.ndarray, second: np.ndarray, third: np.ndarray) -> tuple[np.ndarray, float]:
    system = np.vstack((second - first, third - first))
    rhs = 0.5 * np.array(
        [
            float(second @ second - first @ first),
            float(third @ third - first @ first),
        ]
    )
    try:
        center = np.linalg.solve(system, rhs)
    except np.linalg.LinAlgError:
        sides = (
            (_diametral(first, second), float(np.sum((first - second) ** 2))),
            (_diametral(first, third), float(np.sum((first - third) ** 2))),
            (_diametral(second, third), float(np.sum((second - third) ** 2))),
        )
        circle, _ = max(sides, key=lambda item: item[1])
        return circle
    radius = float(np.linalg.norm(center - first))
    return center, radius


def _welzl_circle(hull: np.ndarray, seed: int) -> tuple[np.ndarray, float]:
    """随机增量构造凸包点的最小外接圆，期望时间与凸包顶点数成正比。"""
    rng = np.random.default_rng(seed)
    pts = hull[rng.permutation(len(hull))]
    center = pts[0].copy()
    radius = -1.0
    for i in range(len(pts)):
        if _contains(center, radius, pts[i]):
            continue
        center = pts[i].copy()
        radius = 0.0
        for j in range(i):
            if _contains(center, radius, pts[j]):
                continue
            center, radius = _diametral(pts[i], pts[j])
            for k in range(j):
                if _contains(center, radius, pts[k]):
                    continue
                center, radius = _mec_three(pts[i], pts[j], pts[k])
    return center, radius


def _max_distance_pair(hull: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """旋转卡壳求凸包上相距最远的两个顶点。"""
    count = len(hull)
    if count < 2:
        raise ValueError("凸包至少需要 2 个顶点")
    if count == 2:
        return hull[0], hull[1]

    far = 1
    best_d2 = -1.0
    pair = (hull[0], hull[1])
    for index in range(count):
        nxt = (index + 1) % count
        steps = 0
        while steps < count:
            ahead = (far + 1) % count
            current = abs(_cross_2d(hull[index], hull[nxt], hull[far]))
            following = abs(_cross_2d(hull[index], hull[nxt], hull[ahead]))
            if following > current:
                far = ahead
                steps += 1
            else:
                break
        for end in (index, nxt):
            delta = hull[end] - hull[far]
            distance_sq = float(delta @ delta)
            if distance_sq > best_d2:
                best_d2 = distance_sq
                pair = (hull[end], hull[far])
    return pair


def circle_of_cluster(
    points: np.ndarray,
    normal: np.ndarray,
    plane_d: float,
    inliers: np.ndarray,
    circle_points: str,
    seed: int,
) -> tuple[np.ndarray, float]:
    """在拟合平面上计算最小外接圆，返回三维圆心和半径。"""
    if circle_points == "inliers":
        selected = points[inliers]
    elif circle_points == "all":
        selected = points
    else:
        raise ValueError("circle_points 只能是 inliers 或 all")
    coords, origin, tangent, bitangent = project_to_plane(selected, normal, plane_d)
    center_2d, radius = min_enclosing_circle(coords, seed=seed)
    center = origin + center_2d[0] * tangent + center_2d[1] * bitangent
    return center, radius


def analyze_points(
    points: np.ndarray,
    distance: float | None = None,
    iterations: int = 1000,
    seed: int = 0,
    circle_points: str = "inliers",
) -> Analysis:
    """分割、拟合最大平面，并计算每簇的最小外接圆直径。"""
    if circle_points not in {"inliers", "all"}:
        raise ValueError("circle_points 只能是 inliers 或 all")
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError("点云必须是 N×3 的坐标数组")
    finite = np.isfinite(pts).all(axis=1)
    removed = int((~finite).sum())
    pts = pts[finite]
    if len(pts) < 6:
        raise ValueError(f"有效点只有 {len(pts)} 个，不够分成两个可拟合平面的点云")

    clusters, method = split_two_clusters(pts, seed=seed)
    results: list[ClusterResult] = []
    for index, cluster in enumerate(clusters, start=1):
        normal, plane_d, inliers, threshold = fit_dominant_plane(
            cluster,
            distance=distance,
            iterations=iterations,
            seed=seed + index,
        )
        center, radius = circle_of_cluster(
            cluster,
            normal,
            plane_d,
            inliers,
            circle_points,
            seed=seed + index,
        )
        results.append(
            ClusterResult(
                index=index,
                point_count=int(len(cluster)),
                inlier_count=int(inliers.sum()),
                normal=normal,
                d=plane_d,
                threshold=threshold,
                diameter=2.0 * radius,
                radius=radius,
                center=center,
                centroid=cluster.mean(axis=0),
                points=cluster,
                inlier_mask=inliers,
            )
        )
    return Analysis(
        point_count=int(len(pts)),
        removed_non_finite=removed,
        split_method=method,
        circle_points=circle_points,
        clusters=results,
    )


def analyze_ply(
    path: str | Path,
    distance: float | None = None,
    iterations: int = 1000,
    seed: int = 0,
    circle_points: str = "inliers",
) -> Analysis:
    return analyze_points(
        read_ply(path),
        distance=distance,
        iterations=iterations,
        seed=seed,
        circle_points=circle_points,
    )


def format_plane(normal: np.ndarray, plane_d: float) -> str:
    terms = [f"{coef:+.6f} {axis}" for coef, axis in zip(normal, "xyz")]
    return " ".join(terms) + f" {plane_d:+.6f} = 0"


def format_xyz(point: np.ndarray) -> str:
    return f"({point[0]:.6f}, {point[1]:.6f}, {point[2]:.6f})"


def format_report(analysis: Analysis, source: str | None = None) -> str:
    lines: list[str] = []
    if source is not None:
        lines.append(f"文件: {source}")
    lines.append(f"点数: {analysis.point_count}")
    if analysis.removed_non_finite:
        lines.append(f"已忽略非有限坐标: {analysis.removed_non_finite}")
    lines.append(f"分割方式: {_METHOD_LABELS.get(analysis.split_method, analysis.split_method)}")
    if analysis.circle_points == "inliers":
        lines.append("外接圆使用平面内点。直径是覆盖这些点的最小外接圆直径。")
    else:
        lines.append("外接圆使用该簇全部点在最大平面上的投影。")
    for cluster in analysis.clusters:
        ratio = 100.0 * cluster.inlier_count / cluster.point_count
        lines.append("")
        lines.append(f"簇 {cluster.index}")
        lines.append(f"  点数: {cluster.point_count}")
        lines.append(f"  质心: {format_xyz(cluster.centroid)}")
        lines.append(f"  最大平面: {format_plane(cluster.normal, cluster.d)}")
        lines.append(
            f"  内点: {cluster.inlier_count} / {cluster.point_count} ({ratio:.2f}%)"
        )
        lines.append(f"  距离阈值: {cluster.threshold:.6f}")
        lines.append(f"  外接圆直径: {cluster.diameter:.6f}")
        lines.append(f"  半径: {cluster.radius:.6f}")
        lines.append(f"  圆心: {format_xyz(cluster.center)}")
        if ratio < 80.0:
            lines.append("  注意: 内点比例低于 80%，阈值可能偏小，或这块点云并不是单一平面。")
    return "\n".join(lines)


_CLUSTER_COLORS = (
    np.array([0.62, 0.09, 0.07]),
    np.array([0.16, 0.36, 0.78]),
)
_CIRCLE_COLORS = (
    np.array([1.00, 0.82, 0.18]),
    np.array([0.35, 0.92, 0.86]),
)
_OUTLIER_COLOR = np.array([0.96, 0.78, 0.16])
_BACKGROUND = np.array([0.16, 0.17, 0.36])


def circle_band_mesh_data(
    center: np.ndarray,
    normal: np.ndarray,
    radius: float,
    width: float,
    segments: int = 160,
) -> tuple[np.ndarray, np.ndarray]:
    """外接圆的扁环形网格，顶点落在拟合平面上。返回顶点 (2N, 3) 和三角形 (2N, 3)。"""
    if radius < 0:
        raise ValueError("半径不能为负")
    if width <= 0:
        raise ValueError("圆带宽度必须为正")
    if segments < 8:
        raise ValueError("圆带至少需要 8 段")
    tangent, bitangent = _plane_basis(np.asarray(normal, dtype=np.float64))
    angles = np.linspace(0.0, 2.0 * np.pi, segments, endpoint=False)
    direction = np.cos(angles)[:, None] * tangent + np.sin(angles)[:, None] * bitangent
    half = width / 2.0
    inner = center + (radius - half) * direction
    outer = center + (radius + half) * direction
    vertices = np.vstack((inner, outer))
    triangles = np.empty((segments * 2, 3), dtype=np.int32)
    for index in range(segments):
        nxt = (index + 1) % segments
        triangles[2 * index] = (index, segments + index, segments + nxt)
        triangles[2 * index + 1] = (index, segments + nxt, nxt)
    return vertices, triangles


def plane_spoke_segments(
    center: np.ndarray,
    normal: np.ndarray,
    radius: float,
    spokes: int = 4,
) -> tuple[np.ndarray, np.ndarray]:
    """拟合平面上穿过圆心的直径线段。每条长度等于外接圆直径。"""
    if spokes < 1:
        raise ValueError("至少需要一条辐线")
    tangent, bitangent = _plane_basis(np.asarray(normal, dtype=np.float64))
    points = np.empty((spokes * 2, 3), dtype=np.float64)
    lines = np.empty((spokes, 2), dtype=np.int32)
    for index in range(spokes):
        angle = np.pi * index / spokes
        direction = np.cos(angle) * tangent + np.sin(angle) * bitangent
        points[2 * index] = center - radius * direction
        points[2 * index + 1] = center + radius * direction
        lines[index] = (2 * index, 2 * index + 1)
    return points, lines


def _import_open3d():
    try:
        import open3d as o3d
    except ImportError as exc:
        raise RuntimeError("可视化需要 Open3D，请先安装：pip install open3d") from exc
    return o3d


def _ensure_runtime_dir() -> None:
    """Linux 上若没有 XDG_RUNTIME_DIR，就在系统临时目录里准备一个。

    Windows 不使用这个变量。以前写死的 /tmp/open3d-runtime 在 Windows 上会变成
    \\tmp\\open3d-runtime，父目录不存在，mkdir 会报 WinError 3。
    """
    if os.name == "nt":
        return
    runtime = os.environ.get("XDG_RUNTIME_DIR")
    if runtime and Path(runtime).is_dir():
        return
    fallback = Path(tempfile.gettempdir()) / "open3d-runtime"
    fallback.mkdir(parents=True, exist_ok=True)
    try:
        fallback.chmod(0o700)
    except OSError:
        pass
    os.environ["XDG_RUNTIME_DIR"] = str(fallback)


def _window_title(analysis: Analysis) -> str:
    parts = [f"簇 {cluster.index} 直径 {cluster.diameter:.4f}" for cluster in analysis.clusters]
    return "外接圆  |  " + "  |  ".join(parts)


def _band_width(radius: float) -> float:
    return max(radius * 0.018, 1e-6)


def _color_for(index: int, palette: tuple[np.ndarray, ...]) -> np.ndarray:
    return palette[(index - 1) % len(palette)]


def _view_pose(analysis: Analysis) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """返回 lookat、相机朝向 front、up。

    Open3D 把相机放在 lookat + front 的一侧。front 取平均法向并略微侧偏，
    两簇的连线保持在画面水平方向。
    """
    clouds = [cluster.points for cluster in analysis.clusters if cluster.points is not None]
    if not clouds:
        raise RuntimeError("结果里没有点坐标，无法可视化")
    stacked = np.vstack(clouds)
    lookat = (stacked.min(axis=0) + stacked.max(axis=0)) / 2.0
    centroids = [cluster.centroid for cluster in analysis.clusters]
    separation = centroids[-1] - centroids[0]
    if float(np.linalg.norm(separation)) < 1e-9:
        separation = np.array([1.0, 0.0, 0.0])
    separation = separation / np.linalg.norm(separation)
    normal = np.mean([cluster.normal for cluster in analysis.clusters], axis=0)
    if float(np.linalg.norm(normal)) < 1e-9:
        normal = np.array([0.0, 0.0, 1.0])
    normal = normal / np.linalg.norm(normal)
    lateral = np.cross(normal, separation)
    if float(np.linalg.norm(lateral)) < 1e-6:
        lateral = np.array([0.0, 1.0, 0.0]) if abs(float(normal[1])) < 0.9 else np.array([1.0, 0.0, 0.0])
    lateral = lateral / np.linalg.norm(lateral)
    front = normal + 0.32 * lateral
    front = front / np.linalg.norm(front)
    up = np.cross(front, separation)
    if float(np.linalg.norm(up)) < 1e-6:
        up = np.cross(lateral, front)
    up = up / np.linalg.norm(up)
    return lookat, front, up


def _mesh_from_arrays(vertices: np.ndarray, triangles: np.ndarray, color: np.ndarray):
    o3d = _import_open3d()
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(triangles)
    mesh.compute_vertex_normals()
    mesh.paint_uniform_color(color.tolist())
    return mesh


def _line_set_from_arrays(points: np.ndarray, lines: np.ndarray, color: np.ndarray):
    o3d = _import_open3d()
    line_set = o3d.geometry.LineSet()
    line_set.points = o3d.utility.Vector3dVector(points)
    line_set.lines = o3d.utility.Vector2iVector(lines)
    line_set.colors = o3d.utility.Vector3dVector(np.tile(color, (len(lines), 1)))
    return line_set


def _align_z_to(normal: np.ndarray) -> np.ndarray:
    source = np.array([0.0, 0.0, 1.0])
    target = np.asarray(normal, dtype=np.float64)
    target = target / np.linalg.norm(target)
    cross = np.cross(source, target)
    cosine = float(source @ target)
    sine = float(np.linalg.norm(cross))
    if sine < 1e-8:
        if cosine > 0.0:
            return np.eye(3)
        return np.diag([1.0, -1.0, -1.0])
    skew = np.array(
        [
            [0.0, -cross[2], cross[1]],
            [cross[2], 0.0, -cross[0]],
            [-cross[1], cross[0], 0.0],
        ]
    )
    return np.eye(3) + skew + skew @ skew * ((1.0 - cosine) / (sine * sine))


def _normal_arrow(cluster: ClusterResult, color: np.ndarray, width: float):
    o3d = _import_open3d()
    length = max(cluster.radius * 0.38, width * 4.0)
    arrow = o3d.geometry.TriangleMesh.create_arrow(
        cylinder_radius=width * 0.28,
        cone_radius=width * 0.62,
        cylinder_height=length * 0.72,
        cone_height=length * 0.28,
        resolution=16,
    )
    arrow.rotate(_align_z_to(cluster.normal), center=(0.0, 0.0, 0.0))
    arrow.translate(cluster.center)
    arrow.compute_vertex_normals()
    arrow.paint_uniform_color(color.tolist())
    return arrow


def result_geometries(analysis: Analysis) -> list:
    """生成 Open3D 几何：两簇点、平面上的外接圆、辐线和法向箭头。"""
    o3d = _import_open3d()
    geometries = []
    for cluster in analysis.clusters:
        if cluster.points is None:
            raise RuntimeError(f"簇 {cluster.index} 没有点坐标，无法可视化")
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(cluster.points)
        color = _color_for(cluster.index, _CLUSTER_COLORS)
        colors = np.tile(color, (len(cluster.points), 1))
        if cluster.inlier_mask is not None and len(cluster.inlier_mask) == len(cluster.points):
            colors[~np.asarray(cluster.inlier_mask, dtype=bool)] = _OUTLIER_COLOR
        cloud.colors = o3d.utility.Vector3dVector(colors)
        geometries.append(cloud)
        if cluster.radius <= 1e-12:
            continue
        circle_color = _color_for(cluster.index, _CIRCLE_COLORS)
        width = _band_width(cluster.radius)
        vertices, triangles = circle_band_mesh_data(
            cluster.center, cluster.normal, cluster.radius, width
        )
        geometries.append(_mesh_from_arrays(vertices, triangles, circle_color))
        spoke_points, spoke_lines = plane_spoke_segments(
            cluster.center, cluster.normal, cluster.radius
        )
        geometries.append(_line_set_from_arrays(spoke_points, spoke_lines, circle_color * 0.82))
        center_mark = o3d.geometry.TriangleMesh.create_sphere(radius=width * 1.35, resolution=12)
        center_mark.translate(cluster.center)
        center_mark.compute_vertex_normals()
        center_mark.paint_uniform_color(circle_color.tolist())
        geometries.append(center_mark)
        geometries.append(_normal_arrow(cluster, circle_color, width))
    return geometries


def _populate_visualizer(visualizer, analysis: Analysis) -> None:
    for geometry in result_geometries(analysis):
        visualizer.add_geometry(geometry)
    options = visualizer.get_render_option()
    options.background_color = _BACKGROUND
    options.point_size = 8.0 if analysis.point_count < 800 else 4.0
    options.line_width = 2.0
    options.mesh_show_back_face = True
    lookat, front, up = _view_pose(analysis)
    control = visualizer.get_view_control()
    control.set_lookat(lookat)
    control.set_front(front)
    control.set_up(up)
    control.set_zoom(0.28)
    visualizer.poll_events()
    visualizer.update_renderer()


def show_result(analysis: Analysis, width: int = 1280, height: int = 720) -> None:
    """打开 Open3D 窗口。关闭窗口后函数返回。"""
    _ensure_runtime_dir()
    o3d = _import_open3d()
    visualizer = o3d.visualization.Visualizer()
    opened = visualizer.create_window(
        window_name=_window_title(analysis),
        width=width,
        height=height,
        visible=True,
    )
    if not opened:
        raise RuntimeError("Open3D 未能创建窗口。")
    try:
        _populate_visualizer(visualizer, analysis)
        visualizer.run()
    finally:
        visualizer.destroy_window()


def save_result_view(
    analysis: Analysis,
    path: str | Path,
    width: int = 1280,
    height: int = 720,
) -> Path:
    """用 Open3D 离屏绘制结果并保存 PNG。"""
    _ensure_runtime_dir()
    o3d = _import_open3d()
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    visualizer = o3d.visualization.Visualizer()
    opened = visualizer.create_window(
        window_name=_window_title(analysis),
        width=width,
        height=height,
        visible=False,
    )
    if not opened:
        raise RuntimeError("Open3D 未能创建窗口，无法保存视图。")
    try:
        _populate_visualizer(visualizer, analysis)
        for _ in range(4):
            visualizer.poll_events()
            visualizer.update_renderer()
        visualizer.capture_screen_image(str(destination), do_render=True)
    finally:
        visualizer.destroy_window()
    if not destination.is_file() or destination.stat().st_size < 1000:
        raise RuntimeError(f"Open3D 未能保存视图: {destination}")
    return destination


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="把 PLY 点云分成两簇，分别拟合最大平面，并计算最小外接圆直径。"
    )
    parser.add_argument("ply", type=Path, help="输入 PLY 点云路径")
    parser.add_argument(
        "--distance",
        type=float,
        default=None,
        help="平面内点的距离阈值。默认是每一簇包围盒对角线的 1%%",
    )
    parser.add_argument(
        "--iterations",
        type=int,
        default=1000,
        help="每一簇的 RANSAC 采样次数，默认 1000",
    )
    parser.add_argument("--seed", type=int, default=0, help="随机种子，默认 0")
    parser.add_argument(
        "--circle-points",
        choices=("inliers", "all"),
        default="inliers",
        help="外接圆用平面内点(inliers)，或用该簇全部点的投影(all)。默认 inliers",
    )
    parser.add_argument("--json", action="store_true", help="用 JSON 输出结果")
    parser.add_argument("--visualize", action="store_true", help="用 Open3D 打开结果窗口")
    parser.add_argument(
        "--save-view",
        type=Path,
        default=None,
        help="用 Open3D 把结果渲染成 PNG",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.iterations < 1:
        parser.error("--iterations 至少为 1")
    if args.distance is not None and args.distance <= 0:
        parser.error("--distance 必须为正数")
    try:
        analysis = analyze_ply(
            args.ply,
            distance=args.distance,
            iterations=args.iterations,
            seed=args.seed,
            circle_points=args.circle_points,
        )
    except (OSError, PlyError, ValueError) as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(analysis.to_dict(), ensure_ascii=False, indent=2))
    else:
        print(format_report(analysis, source=str(args.ply)))
    if args.visualize or args.save_view is not None:
        try:
            if args.save_view is not None:
                saved = save_result_view(analysis, args.save_view)
                print(f"已保存视图: {saved}")
            if args.visualize:
                show_result(analysis)
        except RuntimeError as exc:
            print(f"错误: {exc}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
