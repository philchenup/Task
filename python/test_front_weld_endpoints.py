"""正面焊缝端点计算的手算用例。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import front_weld_endpoints as fw


def _translation(x: float, y: float, z: float) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, 3] = (x, y, z)
    return pose


def _rx_ry_rz(x, y, z, a, b, c) -> np.ndarray:
    """错误的 ABC 解码：R = Rx(A) Ry(B) Rz(C)。KUKA 不是这个顺序。"""
    ra, rb, rc = np.radians((a, b, c))
    ca, sa = np.cos(ra), np.sin(ra)
    cb, sb = np.cos(rb), np.sin(rb)
    cc, sc = np.cos(rc), np.sin(rc)
    pose = np.eye(4)
    pose[:3, :3] = (
        (cb * cc, -cb * sc, sb),
        (ca * sc + sa * sb * cc, ca * cc - sa * sb * sc, -sa * cb),
        (sa * sc - ca * sb * cc, sa * cc + ca * sb * sc, ca * cb),
    )
    pose[:3, 3] = (x, y, z)
    return pose


def _assert_right_handed(test: unittest.TestCase, pose: np.ndarray) -> None:
    rotation = pose[:3, :3]
    np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-8)
    test.assertAlmostEqual(float(np.linalg.det(rotation)), 1.0, places=8)


class KukaPoseTest(unittest.TestCase):
    def test_roundtrip_matches_rotation(self) -> None:
        samples = (
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            (100.0, -20.0, 5.0, 90.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 0.0, 30.0, 0.0),
            (1.0, 2.0, 3.0, 0.0, 0.0, 45.0),
            (-202.275, -81.615, 530.250, 70.601, -1.286, 179.695),
            (-155.032, -165.053, 449.708, -101.102, 41.398, -159.974),
            (-33.730, 16.375, 440.792, -170.184, 48.438, 176.111),
            (10.0, 20.0, 30.0, 180.0, 45.0, -180.0),
        )
        for xyzabc in samples:
            pose = fw.kuka_pose_to_matrix(*xyzabc)
            recovered = fw.kuka_pose_to_matrix(*fw.matrix_to_kuka_pose(pose))
            np.testing.assert_allclose(recovered, pose, atol=1e-8)

    def test_gimbal_lock_rebuilds_same_matrix(self) -> None:
        for angle_b in (90.0, -90.0):
            pose = fw.kuka_pose_to_matrix(5.0, -6.0, 7.0, 20.0, angle_b, 30.0)
            recovered = fw.kuka_pose_to_matrix(*fw.matrix_to_kuka_pose(pose))
            np.testing.assert_allclose(recovered, pose, atol=1e-8)

    def test_rz90_is_a_90(self) -> None:
        pose = fw.kuka_pose_to_matrix(0, 0, 0, 90, 0, 0)
        np.testing.assert_allclose(pose[:3, 0], (0.0, 1.0, 0.0), atol=1e-12)


class TransformTest(unittest.TestCase):
    def test_hand_computed_chain(self) -> None:
        # Rz(90°) 再平移 (100, 200, 300)；TCP 在法兰 Z 上 100 mm；线扫平移 (10, 20, 30)。
        tcp = np.array(
            [
                [0.0, -1.0, 0.0, 100.0],
                [1.0, 0.0, 0.0, 200.0],
                [0.0, 0.0, 1.0, 300.0],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
        flange = _translation(0.0, 0.0, 100.0)
        cam = _translation(10.0, 20.0, 30.0)
        point = fw.transform_laser_point((0.0, 5.0, 7.0), tcp, flange, cam)
        np.testing.assert_allclose(point, (75.0, 210.0, 237.0), atol=1e-9)

    def test_flange_rotation_is_inverted(self) -> None:
        # Tflange = Rz(90°)。漏做逆变换会得到 (-4, 0, 5)，而不是 (4, 0, 5)。
        flange = np.array(
            [
                [0.0, -1.0, 0.0, 0.0],
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
        point = fw.transform_laser_point((0.0, 4.0, 5.0), np.eye(4), flange, np.eye(4))
        np.testing.assert_allclose(point, (4.0, 0.0, 5.0), atol=1e-12)

    def test_yz_pair_fills_x_with_zero(self) -> None:
        point = fw.transform_laser_point((-30.0, 4.0), _translation(8.0, 0.0, 0.0), np.eye(4), np.eye(4))
        np.testing.assert_allclose(point, (8.0, -30.0, 4.0), atol=1e-12)

    def test_rejects_reflection_and_bad_shape(self) -> None:
        reflected = np.diag([1.0, 1.0, -1.0, 1.0])
        with self.assertRaises(ValueError):
            fw.transform_laser_point((0.0, 0.0, 0.0), reflected, np.eye(4), np.eye(4))
        with self.assertRaises(ValueError):
            fw.transform_laser_point((0.0, 0.0), np.eye(3), np.eye(4), np.eye(4))


class ProjectionTest(unittest.TestCase):
    def test_foot_of_perpendicular(self) -> None:
        foot, distance = fw.project_point_to_line(
            np.array([4.0, 6.0, 3.0]),
            np.array([1.0, 2.0, 3.0]),
            np.array([0.0, 1.0, 0.0]),
        )
        np.testing.assert_allclose(foot, (1.0, 6.0, 3.0), atol=1e-12)
        self.assertAlmostEqual(distance, 3.0, places=12)


class FrontWeldTest(unittest.TestCase):
    def _calibrated(self, world: dict[str, np.ndarray], **kwargs):
        # Tflange = Tz(100)，Tcam = T(10, 20, 30)，线扫点取 (0, 0, 0)。
        # 基座标点 = TCP 平移 + (10, 20, -70)。
        flange = _translation(0.0, 0.0, 100.0)
        cam = _translation(10.0, 20.0, 30.0)
        poses = [
            _translation(point[0] - 10.0, point[1] - 20.0, point[2] + 70.0)
            for point in world.values()
        ]
        return fw.compute_front_weld_endpoints(
            (0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0), *poses, cam, flange, **kwargs
        )

    def test_square_plates_project_to_corners(self) -> None:
        result = self._calibrated(
            {
                "P1": np.array([0.0, -30.0, 0.0]),
                "P2": np.array([10.0, 0.0, 0.0]),
                "P3": np.array([40.0, 0.0, 0.0]),
                "P4": np.array([50.0, 20.0, 0.0]),
            }
        )
        np.testing.assert_allclose(result.start_point, (0.0, 0.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.end_point, (50.0, 0.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.x_axis, (1.0, 0.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.T_start[:3, :3], np.eye(3), atol=1e-9)
        np.testing.assert_allclose(result.T_end[:3, :3], np.eye(3), atol=1e-9)
        np.testing.assert_allclose(result.T_end[:3, 3] - result.T_start[:3, 3], (50.0, 0.0, 0.0), atol=1e-9)
        self.assertAlmostEqual(result.length, 50.0, places=9)
        self.assertAlmostEqual(result.p1_distance, 30.0, places=9)
        self.assertAlmostEqual(result.p4_distance, 20.0, places=9)
        np.testing.assert_allclose(result.start_kuka, (0, 0, 0, 0, 0, 0), atol=1e-6)
        np.testing.assert_allclose(result.end_kuka, (50, 0, 0, 0, 0, 0), atol=1e-6)
        _assert_right_handed(self, result.T_start)
        _assert_right_handed(self, result.T_end)

    def test_swapping_p2_and_p3_does_not_flip_x(self) -> None:
        result = self._calibrated(
            {
                "P1": np.array([0.0, -30.0, 0.0]),
                "P2": np.array([40.0, 0.0, 0.0]),
                "P3": np.array([10.0, 0.0, 0.0]),
                "P4": np.array([50.0, 20.0, 0.0]),
            }
        )
        np.testing.assert_allclose(result.start_point, (0.0, 0.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.end_point, (50.0, 0.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.x_axis, (1.0, 0.0, 0.0), atol=1e-9)

    def test_travel_along_y_sets_kuka_a_to_90(self) -> None:
        identity = np.eye(4)
        result = fw.compute_front_weld_endpoints(
            (0.0, 0.0, 0.0),
            (0.0, 10.0, 0.0),
            (0.0, 40.0, 0.0),
            (0.0, 50.0, 0.0),
            _translation(-30.0, 0.0, 0.0),
            identity,
            identity,
            _translation(20.0, 0.0, 0.0),
            identity,
            identity,
        )
        np.testing.assert_allclose(result.start_point, (0.0, 0.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.end_point, (0.0, 50.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.x_axis, (0.0, 1.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.T_start[:3, 1], (-1.0, 0.0, 0.0), atol=1e-9)
        self.assertAlmostEqual(result.start_kuka[3], 90.0, places=6)
        self.assertAlmostEqual(result.end_kuka[3], 90.0, places=6)
        self.assertAlmostEqual(result.start_kuka[4], 0.0, places=6)
        self.assertAlmostEqual(result.start_kuka[5], 0.0, places=6)

    def test_skew_line_in_3d(self) -> None:
        direction = np.array([3.0, 4.0, 12.0]) / 13.0
        side_left = np.array([4.0, -3.0, 0.0])
        side_right = np.array([0.0, 12.0, -4.0])
        start = 5.0 * direction
        end = 26.0 * direction
        p1 = start + side_left
        p4 = end + side_right
        p2 = 8.0 * direction
        p3 = 18.0 * direction
        result = fw.compute_front_weld_endpoints(
            (0.0, p1[1], p1[2]),
            (0.0, p2[1], p2[2]),
            (0.0, p3[1], p3[2]),
            (0.0, p4[1], p4[2]),
            _translation(p1[0], 0.0, 0.0),
            _translation(p2[0], 0.0, 0.0),
            _translation(p3[0], 0.0, 0.0),
            _translation(p4[0], 0.0, 0.0),
            np.eye(4),
            np.eye(4),
        )
        np.testing.assert_allclose(result.start_point, start, atol=1e-9)
        np.testing.assert_allclose(result.end_point, end, atol=1e-9)
        np.testing.assert_allclose(result.x_axis, direction, atol=1e-9)
        np.testing.assert_allclose(result.end_point - result.start_point, result.length * result.x_axis, atol=1e-9)
        _assert_right_handed(self, result.T_start)
        _assert_right_handed(self, result.T_end)

    def test_z_hint_keeps_torch_tilt(self) -> None:
        tilt = np.array([0.0, -1.0, -1.0])
        result = self._calibrated(
            {
                "P1": np.array([0.0, -30.0, 0.0]),
                "P2": np.array([10.0, 0.0, 0.0]),
                "P3": np.array([40.0, 0.0, 0.0]),
                "P4": np.array([50.0, 20.0, 0.0]),
            },
            z_hint=tilt,
        )
        scale = 1.0 / np.sqrt(2.0)
        np.testing.assert_allclose(result.T_start[:3, 0], (1.0, 0.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.T_start[:3, 1], (0.0, -scale, scale), atol=1e-9)
        np.testing.assert_allclose(result.T_start[:3, 2], (0.0, -scale, -scale), atol=1e-9)
        np.testing.assert_allclose(result.T_end[:3, :3], result.T_start[:3, :3], atol=1e-9)

    def test_tcp_z_parallel_to_seam_falls_back(self) -> None:
        # 测量姿态的 Z 与焊缝同向时，改用世界 Z 补全右手系。
        torch = np.eye(4)
        torch[:3, 0] = (0.0, 0.0, -1.0)
        torch[:3, 1] = (0.0, 1.0, 0.0)
        torch[:3, 2] = (1.0, 0.0, 0.0)
        t2 = torch.copy()
        t2[:3, 3] = (0.0, -20.0, 70.0)
        t3 = torch.copy()
        t3[:3, 3] = (30.0, -20.0, 70.0)
        result = fw.compute_front_weld_endpoints(
            (0, 0, 0),
            (0, 0, 0),
            (0, 0, 0),
            (0, 0, 0),
            _translation(-10.0, -50.0, 70.0),
            t2,
            t3,
            _translation(40.0, 0.0, 70.0),
            _translation(10.0, 20.0, 30.0),
            _translation(0.0, 0.0, 100.0),
        )
        np.testing.assert_allclose(result.x_axis, (1.0, 0.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(result.T_start[:3, :3], np.eye(3), atol=1e-9)

    def test_measured_scans_keep_x_on_the_seam(self) -> None:
        import find_seam

        result = find_seam.compute_measured_seam()
        poses = [fw.kuka_pose_to_matrix(*abc) for abc in find_seam.TCP_ABC]
        from_matrices = fw.compute_front_weld_endpoints(
            *find_seam.LASER_POINTS,
            *poses,
            find_seam.TCAM,
            fw.kuka_pose_to_matrix(*find_seam.TFLANGE_ABC),
        )
        np.testing.assert_allclose(result.T_start, from_matrices.T_start, atol=1e-8)
        np.testing.assert_allclose(result.T_end, from_matrices.T_end, atol=1e-8)
        travel = result.end_point - result.start_point
        travel = travel / np.linalg.norm(travel)
        np.testing.assert_allclose(result.T_start[:3, 0], travel, atol=1e-8)
        np.testing.assert_allclose(result.T_end[:3, 0], travel, atol=1e-8)
        rebuilt = fw.kuka_pose_to_matrix(*result.start_kuka)
        np.testing.assert_allclose(rebuilt[:3, 0], travel, atol=1e-8)
        # R = Rx(A) Ry(B) Rz(C) 会把同一组 ABC 的焊缝方向放到 -Z 上。
        swapped = _rx_ry_rz(*result.start_kuka)
        self.assertGreater(float(np.dot(swapped[:3, 2], -travel)), 0.999)
        self.assertLess(abs(float(np.dot(swapped[:3, 0], travel))), 0.05)

    def test_rejects_degenerate_inputs(self) -> None:
        identity = np.eye(4)
        with self.assertRaises(ValueError):
            fw.compute_front_weld_endpoints(
                (0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 1, 0),
                identity, identity, identity, identity, identity, identity,
            )
        with self.assertRaises(ValueError):
            fw.compute_front_weld_endpoints(
                (0, 5, 0), (0, 0, 0), (0, 0, 0), (0, -5, 0),
                identity,
                identity,
                _translation(10.0, 0.0, 0.0),
                identity,
                identity,
                identity,
            )


class ShownFrameTest(unittest.TestCase):
    def test_open3d_frames_follow_the_tcp_pose(self) -> None:
        try:
            import show_weld_frames as viz
        except ImportError:
            self.skipTest("open3d is not installed")
        start = viz.DEFAULT_START
        end = viz.DEFAULT_END
        size = 100.0
        geometries = viz.build_geometries(
            start,
            end,
            tcp_size=size,
            origin_size=size,
            include_origin=True,
            with_grid=False,
        )
        frames = [
            geometry
            for geometry in geometries
            if hasattr(geometry, "vertices") and len(np.asarray(geometry.vertices)) > 1000
        ]
        self.assertEqual(len(frames), 3)
        self._assert_frame(frames, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0), size)
        self._assert_frame(frames, start, size)
        self._assert_frame(frames, end, size)

    def _assert_frame(self, frames, xyzabc, size: float) -> None:
        pose = fw.kuka_pose_to_matrix(*xyzabc)
        origin = pose[:3, 3]
        distances = []
        for frame in frames:
            verts = np.asarray(frame.vertices)
            distances.append(np.min(np.linalg.norm(verts - origin, axis=1)))
        frame = frames[int(np.argmin(distances))]
        verts = np.asarray(frame.vertices)
        self.assertLess(np.min(np.linalg.norm(verts - origin, axis=1)), 1e-6)
        tip = origin + size * pose[:3, 0]
        self.assertLess(np.min(np.linalg.norm(verts - tip, axis=1)), 1e-6)


if __name__ == "__main__":
    unittest.main()
