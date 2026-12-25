import unittest

import numpy as np

from aiformula_frontend_demo.band_search import _curvature_reference_score
from aiformula_frontend_demo.line_trend import build_line_trend, curvature_gain


class LineTrendTest(unittest.TestCase):
    def setUp(self):
        self.x = np.arange(.70, 10.7, .025)
        self.paint_x = np.arange(1.0, 9.1, .20)

    def test_straight_parallel_paint_keeps_ego_offset(self):
        left = self.paint_x, np.full_like(self.paint_x, 1.45)
        right = self.paint_x, np.full_like(self.paint_x, -1.70)
        trend = build_line_trend(self.x, (left, right))
        self.assertIsNotNone(trend)
        self.assertEqual(trend.curve_count, 2)
        self.assertGreater(trend.confidence[50], .70)
        np.testing.assert_allclose(trend.offset, 0.)
        np.testing.assert_allclose(trend.curvature, 0.)

    def test_single_curve_turns_before_the_paint_tangent_changes(self):
        # Marked approach is straight until 3 m, then bends left. At x=2.5,
        # the reference has begun turning while the local paint is still straight.
        left = self.paint_x, 1.60+.055*np.maximum(self.paint_x-3.0, 0.)**2
        trend = build_line_trend(self.x, (left,))
        self.assertIsNotNone(trend)
        self.assertEqual(trend.offset[0], 0.)
        self.assertEqual(trend.heading[0], 0.)
        self.assertGreater(float(np.interp(2.50, self.x, trend.heading)), .04)
        self.assertGreater(float(np.interp(3.50, self.x, trend.curvature)), .025)
        self.assertLess(float(np.interp(3.0, self.x, trend.offset)), .30)
        self.assertGreater(float(np.interp(4.00, self.x, trend.offset)), .14)

    def test_single_right_curve_is_symmetric(self):
        y = 1.5+.045*np.maximum(self.paint_x-2.5, 0.)**2
        left = build_line_trend(self.x, ((self.paint_x, y),))
        right = build_line_trend(self.x, ((self.paint_x, -y),))
        np.testing.assert_allclose(right.offset, -left.offset)
        np.testing.assert_allclose(right.curvature, -left.curvature)

    def test_short_and_far_fragments_are_ignored(self):
        short = np.arange(1., 3., .2)
        far = np.arange(5.1, 9.1, .2)
        self.assertIsNone(build_line_trend(self.x, ((short, .2*short), (far, .2*far))))
        self.assertIsNone(build_line_trend(self.x, ((self.paint_x, np.full_like(self.paint_x, 5.0)),)))

    def test_inconsistent_branches_lose_confidence(self):
        xs = np.arange(1., 7., .2)
        delta = .66*(xs-1.)
        refs = ((xs, 1.+delta), (xs, -1.-delta))
        trend = build_line_trend(self.x, refs)
        self.assertIsNone(trend)

    def test_curved_track_does_not_keep_forcing_a_turn_past_observed_end(self):
        xs = np.arange(1., 5.1, .2)
        trend = build_line_trend(self.x, ((xs, 1.5+.1*(xs-1.)**2),))
        self.assertIsNotNone(trend)
        self.assertEqual(trend.confidence[-1], 0.)
        self.assertAlmostEqual(trend.curvature[-1], 0., places=6)


    def test_observed_straight_curvature_excludes_the_ego_heading_taper(self):
        x = np.linspace(.9, 10., 240)
        stations = np.linspace(1., 8.5, 40)
        trend = build_line_trend(x, [(stations, 1.1+.2*(stations-1.))])
        self.assertGreater(np.max(np.abs(trend.heading)), .15)
        np.testing.assert_allclose(trend.observed_curvature[trend.curvature_confidence > .30], 0., atol=1e-12)
        self.assertEqual(trend.curvature_confidence[0], 0.)
        self.assertEqual(trend.curvature_confidence[-1], 0.)

    def test_bend_gain_increases_and_cost_prefers_the_signed_observed_curvature(self):
        x = np.linspace(.9, 9.1, 230)
        stations = np.linspace(.9, 9.8, 80)
        radius = 13.
        lateral = radius-np.sqrt(radius**2-(stations-.9)**2)
        gains = curvature_gain(np.array([0., .035, .075, .13, .3]))
        self.assertTrue(np.all(np.diff(gains[:4]) > 0.))
        self.assertEqual(gains[-1], 3.5)
        for direction in (-1., 1.):
            with self.subTest(direction=direction):
                trend = build_line_trend(x, [(stations, direction*(lateral-.9))])
                use = trend.curvature_confidence > .5
                self.assertGreater(np.count_nonzero(use), 50)
                np.testing.assert_allclose(trend.observed_curvature[use], direction/radius, atol=.003)
                ref = trend.observed_curvature
                curvature = np.vstack((ref, np.zeros_like(ref), -ref))
                costs = _curvature_reference_score(x, curvature, ref, trend.curvature_confidence)
                self.assertEqual(costs[0], 0.)
                self.assertLess(costs[1], costs[2])


if __name__ == "__main__":
    unittest.main()
