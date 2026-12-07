"""Centerline extraction from straight-pipe STEP models."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pipe_axis


def _endpoints_match(pipe: dict, start, end, tol=1e-5) -> bool:
    got = np.array([pipe["start"], pipe["end"]], dtype=float)
    want = np.array([start, end], dtype=float)
    same = np.linalg.norm(got - want, axis=1).max() <= tol
    flipped = np.linalg.norm(got - want[::-1], axis=1).max() <= tol
    return bool(same or flipped)


class PipeAxisTest(unittest.TestCase):
    def test_square_cut_pipe_along_x_roundtrips_through_step(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "pipe.step"
            shape = pipe_axis.make_straight_pipe(25.0, 18.0, 500.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
            pipe_axis.write_step(shape, path)
            unit, scale = pipe_axis.read_length_unit(path)
            self.assertEqual(unit, "mm")
            self.assertEqual(scale, 1.0)

            result = pipe_axis.analyze_step(path)
            self.assertEqual(result["pipe_count"], 1)
            pipe = result["pipes"][0]
            self.assertTrue(_endpoints_match(pipe, (0.0, 0.0, 0.0), (500.0, 0.0, 0.0)))
            self.assertAlmostEqual(pipe["length"], 500.0, places=5)
            np.testing.assert_allclose(pipe["direction"], (1.0, 0.0, 0.0), atol=1e-8)
            self.assertAlmostEqual(pipe["inner_radius"], 18.0, places=6)
            self.assertAlmostEqual(pipe["outer_radius"], 25.0, places=6)
            self.assertAlmostEqual(pipe["wall_thickness"], 7.0, places=6)

            loaded = pipe_axis.read_step(path)
            mid = np.array(pipe["start"]) + 0.5 * pipe["length"] * np.array(pipe["direction"])
            self.assertFalse(pipe_axis.point_in_solid(loaded, mid))
            wall = mid + np.array([0.0, 21.5, 0.0])
            self.assertTrue(pipe_axis.point_in_solid(loaded, wall))

    def test_axis_is_recovered_when_the_pipe_is_translated_and_rotated(self):
        direction = np.array([1.0, 2.0, 2.0], dtype=float)
        direction /= np.linalg.norm(direction)
        origin = np.array([10.0, -5.0, 3.0])
        length = 123.4
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "tilted.step"
            shape = pipe_axis.make_straight_pipe(10.0, 6.0, length, origin, direction)
            pipe_axis.write_step(shape, path)
            result = pipe_axis.analyze_step(path)
            self.assertEqual(result["pipe_count"], 1)
            pipe = result["pipes"][0]
            self.assertTrue(_endpoints_match(pipe, origin, origin + length * direction))
            self.assertAlmostEqual(pipe["length"], length, places=5)
            self.assertAlmostEqual(abs(float(np.dot(pipe["direction"], direction))), 1.0, places=6)
            self.assertAlmostEqual(pipe["inner_radius"], 6.0, places=6)
            self.assertAlmostEqual(pipe["outer_radius"], 10.0, places=6)

    def test_two_pipes_in_one_file_stay_separate(self):
        first = pipe_axis.make_straight_pipe(8.0, 5.0, 40.0, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0))
        second = pipe_axis.make_straight_pipe(8.0, 5.0, 70.0, (30.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        compound = pipe_axis.make_compound([first, second])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "two.step"
            pipe_axis.write_step(compound, path)
            result = pipe_axis.analyze_step(path)
            self.assertEqual(result["pipe_count"], 2)
            lengths = sorted(pipe["length"] for pipe in result["pipes"])
            self.assertAlmostEqual(lengths[0], 40.0, places=5)
            self.assertAlmostEqual(lengths[1], 70.0, places=5)

    def test_parallel_pipes_do_not_share_end_planes(self):
        first = pipe_axis.make_straight_pipe(8.0, 5.0, 40.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        second = pipe_axis.make_straight_pipe(8.0, 5.0, 90.0, (0.0, 30.0, 0.0), (1.0, 0.0, 0.0))
        compound = pipe_axis.make_compound([first, second])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "parallel.step"
            pipe_axis.write_step(compound, path)
            result = pipe_axis.analyze_step(path)
            self.assertEqual(result["pipe_count"], 2)
            by_length = sorted(result["pipes"], key=lambda pipe: pipe["length"])
            self.assertTrue(_endpoints_match(by_length[0], (0.0, 0.0, 0.0), (40.0, 0.0, 0.0)))
            self.assertTrue(_endpoints_match(by_length[1], (0.0, 30.0, 0.0), (90.0, 30.0, 0.0)))

    def test_checked_in_sample_matches_the_reconstructed_tube(self):
        path = Path(__file__).resolve().parent / "models" / "straight_pipe.step"
        result = pipe_axis.analyze_step(path)
        self.assertEqual(result["unit"], "mm")
        self.assertEqual(result["pipe_count"], 1)
        pipe = result["pipes"][0]
        self.assertTrue(_endpoints_match(pipe, (0.0, 0.0, 0.0), (500.0, 0.0, 0.0)))
        self.assertAlmostEqual(pipe["inner_radius"], 18.0, places=6)
        self.assertAlmostEqual(pipe["outer_radius"], 25.0, places=6)
        self.assertAlmostEqual(pipe["length"], 500.0, places=5)


if __name__ == "__main__":
    unittest.main()
