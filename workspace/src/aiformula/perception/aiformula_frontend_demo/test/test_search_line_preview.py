import unittest

import numpy as np

from aiformula_frontend_demo.band_search import search_band
from aiformula_frontend_demo.oa_stage import OaStage
from test_single_frame_paint import CAMERA, GroundFrame


class SearchLinePreviewTest(unittest.TestCase):
    def test_visible_bend_guides_the_checked_path_before_the_start_of_the_line(self):
        allowed = GroundFrame(()).asphalt != 0
        cfg = OaStage(.55, .08, 9.5).config
        x = np.arange(3.7, 9.6, .2)
        y = 1.2 + .23*(x-x[0]) + .012*(x-x[0])**2
        for sign in (-1., 1.):
            with self.subTest(sign=sign):
                opts = dict(line_curves=((x, sign*y),), direction_weight=.75)
                current = search_band(CAMERA, allowed, cfg, **opts)
                preview = search_band(CAMERA, allowed, cfg, trend_weight=2.2, **opts)
                self.assertEqual(current.reason, "full_band")
                self.assertEqual(preview.reason, "full_band")
                self.assertLess(preview.metrics["turn_onset_m"], x[0]-1.)
                before = np.interp(2.2, current.path[:, 0], current.path[:, 1])
                after = np.interp(2.2, preview.path[:, 0], preview.path[:, 1])
                self.assertGreater(sign*(after-before), .07)
                self.assertFalse(np.any((preview.band != 0) & ~allowed))

    def test_short_line_keeps_the_existing_direction_score(self):
        allowed = GroundFrame(()).asphalt != 0
        cfg = OaStage(.55, .08, 9.5).config
        x = np.linspace(2., 4.1, 12)
        opts = dict(line_curves=((x, np.full_like(x, 1.3)),), direction_weight=.75)
        base = search_band(CAMERA, allowed, cfg, **opts)
        typed = search_band(CAMERA, allowed, cfg, trend_weight=2.2, **opts)
        self.assertEqual(typed.metrics["line_trend_count"], 0)
        np.testing.assert_array_equal(base.path, typed.path)


    def test_measured_curvature_seed_produces_a_checked_smooth_arc(self):
        allowed = GroundFrame(()).asphalt != 0
        cfg = OaStage(.55, .08, 8.9).config
        x = np.linspace(.9, 10., 60)
        radius = 16.
        y = -1.1+radius-np.sqrt(radius**2-(x-.9)**2)
        args = dict(line_curves=[(x, y)], line_gap_m=0., trend_weight=2.2, curvature_rate_weight=.15)
        base = search_band(CAMERA, allowed, cfg, **args)
        result = search_band(CAMERA, allowed, cfg, line_curvature_weight=4., **args)
        self.assertEqual(result.reason, "full_band")
        self.assertTrue(result.metrics["white_curvature_seed"])
        self.assertLess(result.metrics["white_curvature_error_rms_inv_m"], .012)
        self.assertLess(result.metrics["curvature_variation_inv_m"], base.metrics["curvature_variation_inv_m"])
        self.assertFalse(np.any((result.band != 0) & ~allowed))


if __name__ == "__main__":
    unittest.main()
