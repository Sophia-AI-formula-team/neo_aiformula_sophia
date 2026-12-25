import unittest

import numpy as np

from optimization_oa.geometry import GroundCamera
from optimization_oa.planner import PlannerConfig
from aiformula_frontend_demo.near_detour import NearDetour
from test_single_frame_paint import CALIBRATION


class NearDetourTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.camera = GroundCamera(**CALIBRATION)
        cls.config = PlannerConfig(.70, .10, 4.5, min_lookahead_m=2.5, max_lane_gap_m=4.)
        cls.planner = NearDetour()
        cls.planner.prepare(cls.camera, cls.config)

    def setUp(self):
        self.planner.reset()
        self.clear = np.ones((360, 640), bool)
        self.mask = self.clear.copy()
        self.mask[209:275, 329:360] = False
        self.pose = np.zeros(3)
        self.frame = ("odom", "base_footprint")

    def observe(self, stamp, mask, pose):
        self.planner.observe(stamp, self.frame, self.camera, mask, pose)

    def test_unknown_prefix_is_diagnostic_only(self):
        self.observe(2_000_000_000, self.mask, self.pose)
        self.assertIsNone(self.planner.plan(self.camera, self.mask, self.config, self.pose))
        path, band, metrics = self.planner.preview
        self.assertGreater(metrics["early_prefix_unknown"], 0)
        self.assertFalse(np.any((band != 0) & ~self.mask))
        np.testing.assert_allclose(path[0], [0, 0, 0])

    def test_recent_clear_ground_allows_full_width_early_path(self):
        self.observe(1_000_000_000, self.clear, np.array([-1.2, 0., 0.]))
        self.observe(2_000_000_000, self.mask, self.pose)
        result = self.planner.plan(self.camera, self.mask, self.config, self.pose)
        self.assertIsNotNone(result)
        self.assertEqual(result.reason, "early_detour_band")
        self.assertEqual(result.metrics["early_prefix_unknown"], 0)
        self.assertEqual(result.metrics["early_prefix_blocked"], 0)
        self.assertLessEqual(result.metrics["max_curvature_inv_m"], self.config.max_curvature_inv_m)
        self.assertFalse(np.any((result.band != 0) & ~self.mask))
        np.testing.assert_allclose(result.path[0], [0, 0, 0])

    def test_expired_or_blocked_history_cannot_authorize_early_path(self):
        self.observe(1_000_000_000, self.clear, np.array([-1.2, 0., 0.]))
        self.observe(4_000_000_000, self.mask, self.pose)
        self.assertIsNone(self.planner.plan(self.camera, self.mask, self.config, self.pose))
        self.planner.reset()
        self.observe(1_000_000_000, ~self.clear, np.array([-1.2, 0., 0.]))
        self.observe(2_000_000_000, self.mask, self.pose)
        self.assertIsNone(self.planner.plan(self.camera, self.mask, self.config, self.pose))


if __name__ == "__main__":
    unittest.main()
