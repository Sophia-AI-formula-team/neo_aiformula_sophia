import unittest

import numpy as np

from aiformula_frontend_demo.red_detour import from_world
from aiformula_frontend_demo.rolling_corridor import RollingCorridor


def straight(start, end, offset=0., yaw=0.):
    x = np.linspace(start, end, 40)
    y = offset+(x-start)*np.tan(yaw)
    return np.column_stack((x, y, np.full_like(x, yaw)))


class RollingCorridorTest(unittest.TestCase):
    def setUp(self):
        self.track = RollingCorridor()
        self.origin = np.zeros(3)
        self.first_stamp = 100_000_000
        self.assertTrue(self.track.remember(straight(.9, 5.), self.origin, self.first_stamp))

    def test_sliding_geometry_associates_after_translation_and_rotation(self):
        pose = np.array([.70, .12, .18])
        world = straight(1.55, 5.9)
        current = np.column_stack((from_world(world[:, :2], pose), world[:, 2]-pose[2]))
        result = self.track.association(current, pose, 450_000_000)
        self.assertIsNotNone(result)
        self.assertTrue(result.matched)
        self.assertGreater(result.overlap_m, 3.)
        self.assertAlmostEqual(result.extension_m, .90)
        self.assertAlmostEqual(result.max_lateral_error_m, 0.)
        self.assertAlmostEqual(result.max_heading_error_rad, 0.)

    def test_cropped_checked_path_is_still_the_same_corridor(self):
        result = self.track.association(straight(.9, 2.9), self.origin, 350_000_000)
        self.assertTrue(result.matched)
        self.assertAlmostEqual(result.overlap_m, 2.)
        self.assertAlmostEqual(result.extension_m, -2.1)
        self.assertIsNone(self.track.association(straight(.9, 1.5), self.origin, 400_000_000))

    def test_missing_and_old_results_cannot_extend_the_track_lifetime(self):
        self.assertFalse(self.track.remember(np.empty((0, 3)), self.origin, 700_000_000))
        self.assertFalse(self.track.remember(straight(.9, 7.), self.origin, self.first_stamp))
        self.assertIsNotNone(self.track.association(straight(.9, 5.), self.origin, 900_000_000))
        self.assertIsNone(self.track.association(straight(.9, 5.), self.origin, 1_200_000_000))
        self.assertIsNone(self.track.in_frame([2.7, 0., 0.], 200_000_000))

    def test_adjacent_or_departing_band_is_not_associated_as_the_same_corridor(self):
        offset = straight(.9, 4., offset=.55)
        result = self.track.association(offset, self.origin, 200_000_000)
        self.assertIsNotNone(result)
        self.assertFalse(result.matched)
        turning = straight(.9, 2.05, yaw=.27)
        result = self.track.association(turning, self.origin, 200_000_000)
        self.assertLess(result.max_lateral_error_m, .32)
        self.assertGreater(result.max_heading_error_rad, .22)
        self.assertFalse(result.matched)

    def test_validated_selection_can_replace_a_distinct_corridor(self):
        selected = straight(.9, 4., offset=.65)
        self.assertTrue(self.track.remember(selected, self.origin, 200_000_000))
        matched = self.track.association(selected, self.origin, 300_000_000)
        self.assertTrue(matched.matched)
        self.track.clear()
        self.assertIsNone(self.track.association(selected, self.origin, 400_000_000))
