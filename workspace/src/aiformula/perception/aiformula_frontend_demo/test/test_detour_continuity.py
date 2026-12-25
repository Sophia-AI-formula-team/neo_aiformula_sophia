import unittest

import numpy as np

from aiformula_frontend_demo.detour import DetourTracker


class DetourContinuityTest(unittest.TestCase):
    def setUp(self):
        self.tracker = DetourTracker(5.)
        self.stamp = 0
        self.pose = np.zeros(3)

    def observe(self, *detections):
        self.stamp += 200_000_000
        return self.tracker.observe(
            [(np.array([x, y]), conflicts) for x, y, conflicts in detections],
            self.pose, self.stamp, "ego", lambda ground, old, new: ground-(new-old)[:2])

    @staticmethod
    def path(lateral, end=7.):
        x = np.arange(0., end+.1, .1)
        return np.column_stack((x, np.full_like(x, lateral), np.zeros_like(x)))

    def test_same_camera_track_keeps_selected_side_with_motion_and_one_missed_frame(self):
        first = self.observe((4., 0., True))
        metrics = {}
        self.tracker.update(first, self.path(.9), metrics)
        self.assertEqual(metrics["obstacle_committed_side"], 1)
        self.pose = np.array([.4, 0., 0.])
        self.assertTrue(self.observe().locked)
        context = self.observe((3.55, -.3, False), (6., .1, True))
        self.assertTrue(context.locked)
        self.assertEqual(context.side, 1)
        paths = np.array([self.path(.9)[:, 1], self.path(-.9)[:, 1]])
        cost = context.side_cost(context.sides(self.path(.9)[:, 0], paths))
        np.testing.assert_array_equal(cost, [0., np.inf])

    def test_returning_short_checked_bands_can_release_a_blocked_side_upstream(self):
        context = self.observe((4., 0., True))
        self.tracker.update(context, self.path(.9), {})
        for forward in (3.9, 3.7, 3.5):
            context = self.observe((forward, 0., True))
            self.assertTrue(context.locked)
            metrics = {}
            self.tracker.update(context, self.path(.9, end=2.9), metrics)
            self.assertEqual(metrics["path_update"], "safe_prefix")
        context = self.observe((3.3, 0., True))
        self.assertFalse(context.locked)
        self.assertEqual(context.side_cost(np.array([-1]))[0], 5.)
        metrics = {}
        self.tracker.update(context, self.path(-.9), metrics)
        self.assertTrue(metrics["avoidance_side_switch"])
        self.assertEqual(self.observe((3.1, 0., True)).side, -1)

    def test_ego_motion_is_removed_before_scoring_obstacle_lateral_sweep(self):
        context = self.observe((5., -.35, True))
        self.tracker.update(context, self.path(.9), {})
        for _ in range(5):
            self.pose += np.array([.1, .045, 0.])
            context = self.observe((5.-self.pose[0], -.35-self.pose[1], True))
        self.assertFalse(context.moving)
        self.assertAlmostEqual(context.lateral_speed, 0.)

        motion = 0.
        for _ in range(5):
            motion += .10
            self.pose += np.array([.1, .045, 0.])
            context = self.observe((5.-self.pose[0], -.35-self.pose[1]+motion, True))
        self.assertTrue(context.moving)
        self.assertGreater(context.desired_gap, 1.25)
        self.assertEqual(context.side, 1)
        x = self.path(0.)[:, 0]
        paths = np.array([self.path(context.lateral+.55)[:, 1],
                          self.path(context.lateral+context.desired_gap)[:, 1]])
        costs = context.motion_cost(x, paths, context.sides(x, paths))
        self.assertGreater(costs[0], 0.50)
        self.assertAlmostEqual(costs[1], 0.)
        seeds = context.motion_seeds(x, paths)
        self.assertEqual(seeds.shape, paths.shape)
        np.testing.assert_allclose(np.sort(seeds[:, 0]), np.sort(paths[:, 0]))

    def test_does_not_associate_new_obstacle_after_ego_passes_old_one(self):
        context = self.observe((.55, 0., True))
        self.tracker.update(context, self.path(.9), {})
        self.pose = np.array([1.4, 0., 0.])
        context = self.observe((4., 0., True))
        self.assertEqual(self.tracker.sequence, 2)
        self.assertEqual(context.side, 0)
