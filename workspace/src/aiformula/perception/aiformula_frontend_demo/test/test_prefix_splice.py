import unittest
from unittest.mock import patch

import numpy as np

from aiformula_frontend_demo.band_search import _checked_strip, _prefix_splices, search_band
from aiformula_frontend_demo.oa_stage import OaStage
from test_single_frame_paint import CAMERA, GroundFrame


class VerifiedPrefixTest(unittest.TestCase):
    def test_splice_keeps_near_geometry_and_reaches_the_new_tail(self):
        x = np.arange(.7, 7.5, .04)
        old_x = np.arange(.67, 4.02, .04)
        previous = np.column_stack((old_x, np.full(len(old_x), .08), np.zeros(len(old_x))))
        seed = np.stack((.2*(x-x[0]), .1*(x-x[0])))
        joined, held = _prefix_splices(x, seed, (old_x, previous[:, 1]), previous)
        np.testing.assert_allclose(joined[:, x <= x[0]+held], .08)
        np.testing.assert_array_equal(np.sort(joined[:, -1]), np.sort(seed[:, -1]))
        self.assertGreater(held, .8)

    def test_explicit_budget_can_return_a_rechecked_short_prefix(self):
        allowed = GroundFrame(()).asphalt != 0

        def rejects_unobserved_tail(camera, mask, x, y, slopes, config):
            if x[-1] <= 4.05:
                return _checked_strip(camera, mask, x, y, slopes, config)
            return None

        x = np.arange(.65, 4.0, .04)
        old = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
        cfg = OaStage(.55, .08, 7.5).config
        target = "aiformula_frontend_demo.band_search._checked_strip"
        with patch(target, side_effect=rejects_unobserved_tail):
            result = search_band(CAMERA, allowed, cfg, previous=old, switch_cost=.28, max_strip_checks=1)
        self.assertTrue(result.metrics["search_budget_hit"])
        self.assertEqual(result.metrics["path_update"], "safe_prefix")
        self.assertLess(result.path[-1, 0], 4.27)
        self.assertFalse(np.any((result.band != 0) & ~allowed))


if __name__ == "__main__":
    unittest.main()
