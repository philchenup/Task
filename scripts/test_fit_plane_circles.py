"""fit_plane_circles 的几何与 PLY 读写测试。"""

from __future__ import annotations

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fit_plane_circles as fpc

try:
    import open3d  # noqa: F401

    HAS_OPEN3D = True
except ImportError:
    HAS_OPEN3D = False


def brute_min_circle(points: np.ndarray) -> tuple[np.ndarray, float]:
    pts = np.unique(np.asarray(points, dtype=np.float64), axis=0)
    if len(pts) == 1:
        return pts[0].copy(), 0.0
    best: tuple[np.ndarray, float] | None = None

    def consider(center: np.ndarray, radius: float) -> None:
        nonlocal best
        if radius < 0.0 or not np.isfinite(radius):
            return
        distance_sq = np.sum((pts - center) ** 2, axis=1)
        limit = radius * radius * (1.0 + 1e-8) + 1e-10
        if np.all(distance_sq <= limit) and (best is None or radius < best[1]):
            best = (center.copy(), float(radius))

    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            center, radius = fpc._diametral(pts[i], pts[j])
            consider(center, radius)
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            for k in range(j + 1, len(pts)):
                side_c = float(np.sum((pts[j] - pts[i]) ** 2))
                side_b = float(np.sum((pts[k] - pts[i]) ** 2))
                side_a = float(np.sum((pts[k] - pts[j]) ** 2))
                if side_c + side_b <= side_a or side_c + side_a <= side_b or side_b + side_a <= side_c:
                    continue
                center, radius = fpc._circumcircle(pts[i], pts[j], pts[k])
                consider(center, radius)
    if best is None:
        raise AssertionError("brute force did not find a circle")
    return best


class CircleTests(unittest.TestCase):
    def assert_circle(self, points, center, radius, atol=1e-8):
        got_center, got_radius = fpc.min_enclosing_circle(np.asarray(points, dtype=float))
        self.assertTrue(np.allclose(got_center, center, atol=atol), msg=got_center)
        self.assertAlmostEqual(got_radius, radius, delta=atol)
        distances = np.linalg.norm(np.asarray(points, dtype=float) - got_center, axis=1)
        self.assertLessEqual(float(distances.max()), got_radius + 1e-8)

    def test_square_uses_diagonal(self):
        self.assert_circle([(0, 0), (2, 0), (2, 2), (0, 2)], (1, 1), np.sqrt(2))

    def test_center_point_does_not_change_square(self):
        self.assert_circle([(0, 0), (2, 0), (2, 2), (0, 2), (1, 1)], (1, 1), np.sqrt(2))

    def test_equilateral_triangle(self):
        points = [(0, 0), (2, 0), (1, np.sqrt(3))]
        self.assert_circle(points, (1, np.sqrt(3) / 3), 2 / np.sqrt(3))

    def test_obtuse_triangle_uses_longest_side(self):
        points = [(0, 0), (10, 0), (1, 1)]
        self.assert_circle(points, (5, 0), 5)

    def test_collinear_points(self):
        points = [(0, 0), (1, 0), (5, 0), (2, 0)]
        self.assert_circle(points, (2.5, 0), 2.5)

    def test_duplicate_points(self):
        self.assert_circle([(0, 0), (0, 0), (4, 0), (4, 0)], (2, 0), 2)

    def test_regular_pentagon(self):
        angles = np.deg2rad(np.arange(5) * 72.0)
        points = np.column_stack((np.cos(angles), np.sin(angles)))
        points = np.vstack((points, [[0.0, 0.0], [0.2, -0.1]]))
        self.assert_circle(points, (0, 0), 1, atol=1e-7)

    def test_matches_brute_force_on_random_sets(self):
        rng = np.random.default_rng(7)
        for _ in range(80):
            count = int(rng.integers(2, 8))
            points = rng.normal(size=(count, 2))
            expected_center, expected_radius = brute_min_circle(points)
            center, radius = fpc.min_enclosing_circle(points, seed=int(rng.integers(1000)))
            self.assertAlmostEqual(radius, expected_radius, delta=1e-6)
            self.assertTrue(np.allclose(center, expected_center, atol=1e-5))

    def test_projection_preserves_distance(self):
        normal = np.array([0.2, -0.4, 0.8])
        normal = normal / np.linalg.norm(normal)
        origin = np.array([3.0, -1.0, 2.0])
        tangent, bitangent = fpc._plane_basis(normal)
        coeffs = np.array([[0.0, 0.0], [4.0, -1.0], [-2.0, 5.0], [1.5, 2.5]])
        points = origin + coeffs[:, :1] * tangent + coeffs[:, 1:] * bitangent
        plane_d = -float(normal @ origin)
        coords, _, _, _ = fpc.project_to_plane(points, normal, plane_d)
        for i in range(len(points)):
            for j in range(i + 1, len(points)):
                actual = np.linalg.norm(points[i] - points[j])
                projected = np.linalg.norm(coords[i] - coords[j])
                self.assertAlmostEqual(projected, actual, delta=1e-9)


class SplitAndPlaneTests(unittest.TestCase):
    def test_principal_gap_keeps_cluster_sizes(self):
        rng = np.random.default_rng(0)
        left = rng.normal(size=(100, 3)) * 0.5
        right = rng.normal(size=(80, 3)) * 0.5 + np.array([20.0, 1.0, -2.0])
        clusters, method = fpc.split_two_clusters(np.vstack((left, right)))
        self.assertEqual(method, fpc._METHOD_GAP)
        sizes = sorted(len(cluster) for cluster in clusters)
        self.assertEqual(sizes, [80, 100])
        means = sorted(cluster[:, 0].mean() for cluster in clusters)
        self.assertLess(abs(means[0]), 1.0)
        self.assertLess(abs(means[1] - 20.0), 1.0)

    def test_uniform_grid_uses_kmeans(self):
        x, y = np.meshgrid(np.linspace(0.0, 1.0, 8), np.linspace(0.0, 1.0, 8))
        points = np.column_stack((x.ravel(), y.ravel(), np.zeros(64)))
        clusters, method = fpc.split_two_clusters(points, seed=3)
        self.assertEqual(method, fpc._METHOD_KMEANS)
        self.assertEqual(sum(len(cluster) for cluster in clusters), 64)
        self.assertTrue(all(len(cluster) > 0 for cluster in clusters))

    def test_dominant_plane_rejects_offset_points(self):
        x, y = np.meshgrid(np.arange(-7, 8), np.arange(-7, 8))
        plane = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
        outliers = np.column_stack((np.linspace(-1, 1, 30), np.zeros(30), np.full(30, 8.0)))
        points = np.vstack((plane, outliers))
        normal, plane_d, inliers, _ = fpc.fit_dominant_plane(points, iterations=300, seed=1)
        self.assertEqual(int(inliers.sum()), plane.shape[0])
        self.assertTrue(np.allclose(normal, (0, 0, 1), atol=1e-8))
        self.assertAlmostEqual(plane_d, 0.0, delta=1e-8)
        center, radius = fpc.circle_of_cluster(points, normal, plane_d, inliers, "inliers", seed=1)
        self.assertAlmostEqual(2 * radius, 14 * np.sqrt(2), delta=1e-6)
        self.assertTrue(np.allclose(center[:2], 0, atol=1e-6))
        self.assertAlmostEqual(center[2], 0.0, delta=1e-6)

    def test_tilted_rectangle_diameter_is_the_space_diagonal(self):
        corners = np.array(
            [
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [10.0, 4.0, 2.0],
                [0.0, 4.0, 2.0],
            ]
        )
        samples = [
            (1 - s) * (1 - t) * corners[0]
            + s * (1 - t) * corners[1]
            + s * t * corners[2]
            + (1 - s) * t * corners[3]
            for s in np.linspace(0, 1, 6)
            for t in np.linspace(0, 1, 4)
        ]
        points = np.vstack((corners, samples))
        normal, plane_d, inliers, _ = fpc.fit_dominant_plane(points, distance=1e-8)
        center, radius = fpc.circle_of_cluster(points, normal, plane_d, inliers, "inliers", seed=0)
        self.assertAlmostEqual(2 * radius, np.sqrt(120.0), delta=1e-6)
        midpoint = corners.mean(axis=0)
        self.assertTrue(np.allclose(center, midpoint, atol=1e-6))


class EndToEndTests(unittest.TestCase):
    def build_cloud(self) -> np.ndarray:
        left = np.array(
            [
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [0.0, 2.0, 0.0],
                [0.4, 0.4, 0.0],
                [-5.0, 0.0, 10.0],
            ]
        )
        right = np.array(
            [
                [100.0, 0.0, 1.0],
                [100.0, 3.0, 1.0],
                [100.0, 3.0, 5.0],
                [100.0, 0.0, 5.0],
                [100.0, 1.0, 2.0],
            ]
        )
        return np.vstack((left, right))

    def test_two_planes_have_expected_diameters(self):
        analysis = fpc.analyze_points(self.build_cloud(), distance=0.01, iterations=100, seed=0)
        self.assertEqual(analysis.split_method, fpc._METHOD_GAP)
        self.assertEqual(len(analysis.clusters), 2)
        left, right = analysis.clusters
        self.assertTrue(np.allclose(np.abs(left.normal), (0, 0, 1), atol=1e-8))
        self.assertAlmostEqual(left.diameter, 2 * np.sqrt(2), delta=1e-6)
        self.assertEqual(left.inlier_count, 4)
        self.assertTrue(np.allclose(np.abs(right.normal), (1, 0, 0), atol=1e-8))
        self.assertAlmostEqual(right.diameter, 5.0, delta=1e-6)
        self.assertEqual(right.inlier_count, 5)

    def test_project_all_includes_the_outlier_footprint(self):
        analysis = fpc.analyze_points(
            self.build_cloud(),
            distance=0.01,
            iterations=100,
            seed=0,
            circle_points="all",
        )
        left = analysis.clusters[0]
        self.assertAlmostEqual(left.diameter, 7.0, delta=1e-6)
        self.assertEqual(left.inlier_count, 4)

    def test_ascii_and_binary_ply_roundtrip(self):
        points = self.build_cloud()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            ascii_path = root / "cloud.ply"
            binary_path = root / "cloud-bin.ply"
            color_path = root / "cloud-color.ply"
            big_endian_path = root / "cloud-be.ply"
            _write_ascii(ascii_path, points, property_order=("z", "y", "x"), crlf=True)
            _write_binary(binary_path, points, endian="<", faces_after=True)
            _write_binary(color_path, points, endian="<", with_color=True)
            _write_binary(big_endian_path, points.astype(np.float64), endian=">", double=True)

            for path in (ascii_path, binary_path, color_path, big_endian_path):
                loaded = fpc.read_ply(path)
                self.assertEqual(loaded.shape, points.shape)
                self.assertTrue(np.allclose(loaded, points, atol=1e-5), msg=path.name)
                analysis = fpc.analyze_ply(path, distance=0.01, iterations=100, seed=0)
                self.assertAlmostEqual(analysis.clusters[0].diameter, 2 * np.sqrt(2), delta=1e-5)
                self.assertAlmostEqual(analysis.clusters[1].diameter, 5.0, delta=1e-5)

    def test_cli_json(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "cloud.ply"
            _write_ascii(path, self.build_cloud())
            from io import StringIO
            from contextlib import redirect_stdout

            stdout = StringIO()
            with redirect_stdout(stdout):
                code = fpc.main([str(path), "--distance", "0.01", "--iterations", "100", "--json"])
            self.assertEqual(code, 0)
            payload = json.loads(stdout.getvalue())
            self.assertEqual(len(payload["clusters"]), 2)
            self.assertAlmostEqual(payload["clusters"][1]["circle"]["diameter"], 5.0, delta=1e-5)
            self.assertNotIn("points", payload["clusters"][0])
            self.assertNotIn("inlier_mask", payload["clusters"][0])

    def test_cli_rejects_a_non_ply_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "notes.txt"
            path.write_text("not a point cloud", encoding="utf-8")
            code = fpc.main([str(path)])
            self.assertEqual(code, 1)

    def test_report_mentions_both_diameters(self):
        analysis = fpc.analyze_points(self.build_cloud(), distance=0.01, iterations=50, seed=0)
        report = fpc.format_report(analysis, source="cloud.ply")
        self.assertIn("外接圆直径", report)
        self.assertIn("簇 1", report)
        self.assertIn("簇 2", report)


class VisualizationTests(unittest.TestCase):
    def analysis(self):
        points = EndToEndTests().build_cloud()
        return fpc.analyze_points(points, distance=0.01, iterations=80, seed=0)

    def test_circle_band_lies_on_the_plane(self):
        analysis = self.analysis()
        cluster = analysis.clusters[0]
        width = cluster.radius * 0.02
        vertices, triangles = fpc.circle_band_mesh_data(
            cluster.center, cluster.normal, cluster.radius, width, segments=32
        )
        self.assertEqual(triangles.shape, (64, 3))
        distance = np.abs(vertices @ cluster.normal + cluster.d)
        self.assertLess(float(distance.max()), 1e-8)
        radial = np.linalg.norm(vertices - cluster.center, axis=1)
        self.assertTrue(np.allclose(np.abs(radial - cluster.radius), width / 2, atol=1e-8))

    def test_spokes_are_diameters_on_the_plane(self):
        analysis = self.analysis()
        cluster = analysis.clusters[1]
        points, lines = fpc.plane_spoke_segments(cluster.center, cluster.normal, cluster.radius, spokes=4)
        self.assertEqual(len(lines), 4)
        for start, end in lines:
            length = np.linalg.norm(points[end] - points[start])
            self.assertAlmostEqual(length, cluster.diameter, delta=1e-8)
            midpoint = (points[start] + points[end]) / 2
            self.assertTrue(np.allclose(midpoint, cluster.center, atol=1e-8))
            self.assertAlmostEqual(abs(float(points[start] @ cluster.normal + cluster.d)), 0.0, delta=1e-8)

    def test_view_pose_is_orthonormal(self):
        lookat, front, up = fpc._view_pose(self.analysis())
        self.assertEqual(lookat.shape, (3,))
        self.assertAlmostEqual(float(np.linalg.norm(front)), 1.0, delta=1e-8)
        self.assertAlmostEqual(float(np.linalg.norm(up)), 1.0, delta=1e-8)
        self.assertAlmostEqual(abs(float(front @ up)), 0.0, delta=1e-8)

    def test_runtime_dir_stays_inside_the_system_temp_directory(self):
        import tempfile

        original_name = os.name
        original = os.environ.get("XDG_RUNTIME_DIR")
        os.environ.pop("XDG_RUNTIME_DIR", None)
        try:
            os.name = "nt"
            fpc._ensure_runtime_dir()
            self.assertIsNone(os.environ.get("XDG_RUNTIME_DIR"))

            os.name = "posix"
            fpc._ensure_runtime_dir()
            runtime = Path(os.environ["XDG_RUNTIME_DIR"])
            self.assertTrue(runtime.is_dir())
            self.assertEqual(runtime.parent, Path(tempfile.gettempdir()))
        finally:
            os.name = original_name
            if original is None:
                os.environ.pop("XDG_RUNTIME_DIR", None)
            else:
                os.environ["XDG_RUNTIME_DIR"] = original

    @unittest.skipUnless(HAS_OPEN3D, "需要 Open3D")
    def test_geometries_keep_cluster_colors_and_hide_arrays_from_json(self):
        analysis = self.analysis()
        self.assertEqual(len(analysis.clusters[0].points), analysis.clusters[0].point_count)
        self.assertEqual(int(analysis.clusters[0].inlier_mask.sum()), analysis.clusters[0].inlier_count)
        geometries = fpc.result_geometries(analysis)
        self.assertGreaterEqual(len(geometries), 8)
        clouds = [item for item in geometries if type(item).__name__ == "PointCloud"]
        self.assertEqual(len(clouds), 2)
        self.assertFalse(np.allclose(np.asarray(clouds[0].colors)[0], np.asarray(clouds[1].colors)[0]))

    @unittest.skipUnless(HAS_OPEN3D and (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")), "需要 Open3D 和图形界面")
    def test_save_view_writes_a_picture(self):
        from contextlib import redirect_stdout
        from io import StringIO

        analysis = self.analysis()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "view.png"
            fpc.save_result_view(analysis, path, width=640, height=480)
            image = np.asarray(__import__("open3d").io.read_image(str(path)))
            self.assertEqual(image.shape[:2], (480, 640))
            self.assertGreater(float(image.std()), 8.0)

            ply = Path(folder) / "cloud.ply"
            cli_png = Path(folder) / "cli.png"
            _write_ascii(ply, EndToEndTests().build_cloud())
            stdout = StringIO()
            with redirect_stdout(stdout):
                code = fpc.main(
                    [
                        str(ply),
                        "--distance",
                        "0.01",
                        "--iterations",
                        "40",
                        "--save-view",
                        str(cli_png),
                    ]
                )
            self.assertEqual(code, 0)
            self.assertIn("已保存视图", stdout.getvalue())
            self.assertGreater(cli_png.stat().st_size, 1000)


def _write_ascii(path: Path, points: np.ndarray, property_order=("x", "y", "z"), crlf=False) -> None:
    index = {name: pos for pos, name in enumerate("xyz")}
    newline = "\r\n" if crlf else "\n"
    lines = [
        "ply",
        "format ascii 1.0",
        "comment round trip",
        f"element vertex {len(points)}",
        *[f"property float {name}" for name in property_order],
        "element face 1",
        "property list uchar int vertex_indices",
        "end_header",
    ]
    for point in points:
        values = [f"{point[index[name]]:.8f}" for name in property_order]
        lines.append(" ".join(values))
    lines.append("3 0 1 2")
    path.write_bytes((newline.join(lines) + newline).encode("ascii"))


def _write_binary(
    path: Path,
    points: np.ndarray,
    endian: str,
    with_color: bool = False,
    faces_after: bool = False,
    double: bool = False,
) -> None:
    number_type = "double" if double else "float"
    dtype = np.float64 if double else np.float32
    header = [
        "ply",
        f"format {'binary_little_endian' if endian == '<' else 'binary_big_endian'} 1.0",
        f"element vertex {len(points)}",
        f"property {number_type} x",
        f"property {number_type} y",
        f"property {number_type} z",
    ]
    if with_color:
        header.extend(
            [
                "property uchar red",
                "property uchar green",
                "property uchar blue",
            ]
        )
    if faces_after:
        header.extend(["element face 1", "property list uchar int vertex_indices"])
    header.append("end_header")
    blob = bytearray(("\n".join(header) + "\n").encode("ascii"))
    coords = np.asarray(points, dtype=dtype).astype(endian + ("f8" if double else "f4"))
    if with_color:
        colors = np.zeros((len(points), 3), dtype=np.uint8)
        colors[:, 0] = 10
        for row in range(len(points)):
            blob.extend(coords[row].tobytes())
            blob.extend(colors[row].tobytes())
    else:
        blob.extend(np.ascontiguousarray(coords).tobytes())
    if faces_after:
        blob.extend(bytes([3, 0, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0]))
    path.write_bytes(blob)


if __name__ == "__main__":
    unittest.main()
