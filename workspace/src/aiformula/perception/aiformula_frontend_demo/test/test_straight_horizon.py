import unittest
from unittest.mock import patch

import numpy as np

from aiformula_frontend_demo.band_search import _checked_strip, search_band
from aiformula_frontend_demo.oa_stage import OaStage
from test_single_frame_paint import CAMERA, GroundFrame


class StraightHorizonTest(unittest.TestCase):
    def setUp(self):
        self.allowed = GroundFrame(()).asphalt != 0
        self.cfg = OaStage(.55, .08, 9.5).config
        self.stations = np.arange(1.0, 9.6, .2)

    def search(self, lateral, **kwargs):
        return search_band(CAMERA, self.allowed, self.cfg,
                           line_curves=((self.stations, lateral),),
                           line_gap_m=0., trend_weight=2.2, straight_lookahead_m=6.9, **kwargs)

    def test_straight_horizon_keeps_the_verified_band_before_the_far_turn(self):
        paint = 1.4 + .16*np.maximum(0., self.stations-8.8)**2
        result = self.search(paint)
        self.assertEqual(result.reason, "full_band")
        self.assertEqual(result.metrics["horizon_mode"], "straight")
        self.assertAlmostEqual(result.path[-1, 0], result.metrics["target_end_m"])
        self.assertLessEqual(result.path[-1, 0], 6.9+1e-8)
        self.assertGreater(result.metrics["full_target_end_m"], 9.0)
        self.assertFalse(np.any((result.band != 0) & ~self.allowed))

    def test_observed_approach_to_a_turn_and_obstacle_keep_full_lookahead(self):
        gently_bending = 1.4+.075*np.maximum(0., self.stations-4.5)**2
        straight = np.full_like(self.stations, 1.4)
        turn_result = self.search(gently_bending)
        obstacle_result = self.search(straight, obstacle_ahead=True)
        for result in (turn_result, obstacle_result):
            self.assertEqual(result.reason, "full_band")
            self.assertEqual(result.metrics["horizon_mode"], "full")
            self.assertGreater(result.path[-1, 0], 9.0)

    def test_sparse_white_line_evidence_keeps_full_lookahead(self):
        self.stations = np.arange(1.0, 2.5, .2)
        result = self.search(np.full_like(self.stations, 1.4))
        self.assertEqual(result.metrics["horizon_mode"], "full")
        self.assertGreater(result.path[-1, 0], 9.0)

    def test_unverified_short_target_reverts_to_full_search(self):
        def reject_short(camera, permitted, x, offsets, slopes, cfg):
            if x[-1] < 7.0:
                return None
            return _checked_strip(camera, permitted, x, offsets, slopes, cfg)

        with patch("aiformula_frontend_demo.band_search._checked_strip", side_effect=reject_short):
            result = self.search(np.full_like(self.stations, 1.4))
        self.assertEqual(result.reason, "full_band")
        self.assertEqual(result.metrics["horizon_mode"], "full_fallback")
        self.assertGreater(result.path[-1, 0], 9.0)
        self.assertFalse(np.any((result.band != 0) & ~self.allowed))


    def test_reuses_clear_straight_path_after_timed_refresh(self):
        straight = np.full_like(self.stations, 1.4)
        previous = self.search(straight).path
        result = self.search(straight, previous=previous, switch_cost=.28)
        self.assertEqual(result.metrics["horizon_mode"], "straight")
        self.assertTrue(result.metrics["straight_reuse_past_refresh"])
        self.assertFalse(result.metrics["searched"])
        np.testing.assert_allclose(result.path, previous, atol=1e-5)

    def test_holds_only_the_checked_straight_path_when_white_evidence_fluctuates(self):
        previous = self.search(np.full_like(self.stations, 1.4)).path
        self.stations = np.arange(1.0, 2.5, .2)
        sparse = np.full_like(self.stations, 1.4)
        result = self.search(sparse, previous=previous, hold_straight=True)
        self.assertEqual(result.metrics["horizon_mode"], "straight_hold")
        self.assertFalse(result.metrics["searched"])

        def reject_old_strip(camera, permitted, x, offsets, slopes, cfg):
            if 6.0 <= x[-1] < 7.0:
                return None
            return _checked_strip(camera, permitted, x, offsets, slopes, cfg)

        with patch("aiformula_frontend_demo.band_search._checked_strip", side_effect=reject_old_strip):
            rejected = self.search(sparse, previous=previous, hold_straight=True)
        self.assertEqual(rejected.metrics["horizon_mode"], "full")
        self.assertTrue(rejected.metrics["searched"])

    def test_imminent_observed_bend_vetoes_straight_hold(self):
        previous = self.search(np.full_like(self.stations, 1.4)).path
        bend = 1.4+.095*np.maximum(0., self.stations-1.6)**2
        result = self.search(bend, previous=previous, hold_straight=True)
        self.assertEqual(result.metrics["horizon_mode"], "full")


if __name__ == "__main__":
    unittest.main()
