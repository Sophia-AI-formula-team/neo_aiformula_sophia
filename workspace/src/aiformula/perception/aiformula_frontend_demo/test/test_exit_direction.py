import json
import unittest

import numpy as np

from aiformula_frontend_demo.exit_direction import ExitDirection
from aiformula_frontend_demo.red_detour import to_world, wrap


class ExitDirectionTest(unittest.TestCase):
    def pose(self, latch, x, y, yaw=0.):
        return np.r_[to_world((x, y), latch), wrap(latch[2]+yaw)]

    def prepare(self, side, yaw=0., through=0.):
        direction = ExitDirection()
        latch = np.array([2., -3., yaw])
        for i in range(3):
            direction.observe_entry(self.pose(latch, .2*i, side*.34*i), latch, (i+1)*100_000_000)
        for i in range(3):
            forward = .16*i*np.cos(through)
            lateral = side*.68+.16*i*np.sin(through)
            direction.observe_through(self.pose(latch, 1.+forward, lateral, through),
                                      (i+4)*100_000_000)
        return direction, latch

    def test_mirrors_signed_infield_direction_and_wraps_world_yaw(self):
        for side, yaw in [(-1, -2.9), (1, 2.9)]:
            with self.subTest(side=side, yaw=yaw):
                direction, latch = self.prepare(side, yaw)
                expected = float(wrap(yaw+side*np.pi/2))
                self.assertEqual(direction.entry_sign, side)
                self.assertAlmostEqual(direction.expected_axis(), expected)
                self.assertTrue(direction.compatible(wrap(expected-side*np.deg2rad(45))))
                self.assertFalse(direction.compatible(wrap(expected+np.pi)))
                self.assertFalse(direction.compatible(yaw))
                other_latch = latch + [0., 0., .50]
                direction.observe_entry(self.pose(latch, 5., -3.*side), other_latch, 900_000_000)
                self.assertAlmostEqual(direction.expected_axis(), expected)

    def test_near_forward_to_observed_through_is_rejected_even_in_expected_window(self):
        direction, _ = self.prepare(1, through=.65)
        self.assertAlmostEqual(direction.through_axis, .65)
        self.assertFalse(direction.compatible(.79))

    def test_missing_camera_axis_still_updates_motion_and_stationary_frames_do_not_vote(self):
        direction, latch = self.prepare(1)
        expected = direction.expected_axis()
        position = self.pose(latch, 2., 3., np.pi/2)
        for stamp in (700_000_000, 800_000_000, 900_000_000):
            verdict = direction.verdict(expected, position, stamp)
            self.assertFalse(verdict["confirmed"])
            self.assertEqual(verdict["motion_samples"], 0)

        no_axis = direction.verdict(None, self.pose(latch, 2., 3.18, np.pi/2), 1_000_000_000)
        self.assertEqual(no_axis["reason"], "missing_axis")
        self.assertEqual(no_axis["motion_samples"], 1)
        moved = self.pose(latch, 2., 3.37, np.pi/2)
        verdict = direction.verdict(expected, moved, 1_100_000_000)
        self.assertTrue(verdict["confirmed"])
        self.assertEqual(verdict["motion_samples"], 2)
        json.dumps(verdict, allow_nan=False)
        self.assertFalse(direction.verdict(expected, moved, 1_800_000_000)["confirmed"])

    def test_axis_match_without_motion_alignment_cannot_confirm(self):
        direction, latch = self.prepare(1)
        for i in range(3):
            verdict = direction.verdict(direction.expected_axis(), self.pose(latch, 2.+.18*i, 3.),
                                        (i+7)*100_000_000)
        self.assertTrue(verdict["compatible"])
        self.assertEqual(verdict["motion_samples"], 2)
        self.assertEqual(verdict["reason"], "motion_axis_mismatch")
        self.assertFalse(verdict["confirmed"])

    def test_missing_through_motion_keeps_expected_side_provisional(self):
        direction = ExitDirection()
        latch = np.zeros(3)
        for i in range(3):
            direction.observe_entry(np.array([0., .35*i, 0.]), latch, (i+1)*100_000_000)
        self.assertAlmostEqual(direction.expected_axis(), np.pi/2)
        self.assertIsNone(direction.compatible(np.pi/2))
        self.assertFalse(direction.compatible(-np.pi/2))
        self.assertFalse(direction.verdict(np.pi/2, latch, 400_000_000)["confirmed"])
