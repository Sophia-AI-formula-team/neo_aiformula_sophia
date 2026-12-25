import unittest
from unittest.mock import patch

import cv2
import numpy as np

from aiformula_frontend_demo.band_search import _checked_strip
from aiformula_frontend_demo.oa_stage import OaStage
from aiformula_frontend_demo.red_detour import RedDetour, from_world, to_world
from test_single_frame_paint import CAMERA, GroundFrame, ground_rect


class ClosedCourseRedDetourTest(unittest.TestCase):
    def setUp(self):
        self.config = OaStage(.55, .08).config
        self.road = GroundFrame(()).asphalt != 0
        self.bypass = RedDetour(interior_side=1)
        self.initial = np.array([5., -3., .42])
        self.signal = [{"forward_m": 7.9, "lateral_m": -.30}]

    def trigger(self, road):
        for index in (1, 2):
            self.assertIsNone(self.bypass.step(CAMERA, road, self.config, self.signal,
                                               self.initial, index*170_000_000))
        return self.bypass.step(CAMERA, road, self.config, self.signal,
                                self.initial, 3*170_000_000)

    def test_latches_approach_axis_and_checks_both_sides(self):
        result = self.trigger(self.road)
        self.assertEqual(result.reason, "red_bypass")
        self.assertEqual(result.metrics["red_side"], 1)
        self.assertEqual(set(result.metrics["red_checked_side_lengths_m"]), {"left", "right"})
        self.assertGreater(result.metrics["red_gate_pixels"], 0)
        self.assertFalse(np.any((result.band != 0) & ~result.allowed))
        path = from_world(self.bypass.route.points, self.initial)
        np.testing.assert_allclose(path[-10:, 1], 0., atol=1e-12)

    def test_keeps_gate_and_requires_measured_heading_before_handoff(self):
        self.trigger(self.road)
        route = self.bypass.route
        target = from_world(route.points, self.initial)[:, 0]
        index = np.searchsorted(target, route.merge_end+.08)
        position = route.points[index]
        misaligned = np.r_[position, self.initial[2]+.23]
        result = self.bypass.step(CAMERA, self.road, self.config, [], misaligned, 680_000_000)
        self.assertIsNotNone(result)
        self.assertFalse(result.metrics.get("red_exit_aligned", False))
        self.assertIsNone(self.bypass.take_completion())
        aligned = np.r_[position, self.initial[2]+.04]
        result = self.bypass.step(CAMERA, self.road, self.config, [], aligned, 850_000_000)
        self.assertTrue(result.metrics["red_exit_aligned"])
        self.assertIsNone(self.bypass.take_completion())
        self.assertIsNone(self.bypass.step(CAMERA, self.road, self.config, [], aligned, 1_020_000_000))
        self.assertAlmostEqual(self.bypass.take_completion()["red_exit_heading_error_rad"], .04)

    def test_confirmed_route_uses_checked_braking_prefix_when_far_end_is_out_of_view(self):
        self.trigger(self.road)

        def camera_limit(camera, allowed, x, y, slope, config):
            if x[-1] > 2.94:
                return None
            return _checked_strip(camera, allowed, x, y, slope, config)

        with patch("aiformula_frontend_demo.red_detour._checked_strip", side_effect=camera_limit):
            result = self.bypass.step(CAMERA, self.road, self.config, [], self.initial, 680_000_000)
        self.assertEqual(result.reason, "red_bypass")
        self.assertEqual(result.metrics["path_update"], "safe_prefix")
        self.assertGreaterEqual(result.path[-1, 0], 2.45-1e-8)
        self.assertLessEqual(result.path[-1, 0], 2.94)
        self.assertFalse(np.any((result.band != 0) & ~result.allowed))

    def test_merge_repairs_small_actual_lateral_residual_without_releasing_gate(self):
        self.trigger(self.road)
        prior_exit = self.bypass.route.merge_end
        position = to_world([prior_exit+.65, .58], self.initial)
        pose = np.r_[position, self.initial[2]-.16]
        result = self.bypass.step(CAMERA, self.road, self.config, [], pose, 680_000_000)
        self.assertEqual(result.reason, "red_bypass")
        self.assertTrue(result.metrics["red_exit_replan"])
        self.assertFalse(result.metrics["red_exit_aligned"])
        self.assertGreater(self.bypass.route.merge_end, prior_exit)
        self.assertIsNone(self.bypass.take_completion())
        target = from_world(self.bypass.route.points, self.initial)
        np.testing.assert_allclose(target[-10:, 1], 0., atol=1e-12)

    def test_red_does_not_open_a_path_through_the_hard_mask(self):
        road = np.zeros(self.road.shape, dtype=np.uint8)
        cv2.fillPoly(road, [ground_rect(.4, 15., -.72, .72)], 1)
        result = self.trigger(road != 0)
        self.assertEqual(result.reason, "red_no_checked_route")
        self.assertEqual(len(result.path), 0)
        self.assertIsNotNone(self.bypass.latched_pose)
