import unittest

import numpy as np

from aiformula_frontend_demo.directed_lap import DirectedLap


class DirectedLapTests(unittest.TestCase):
    @staticmethod
    def circle():
        angles = np.linspace(0., 2.*np.pi+.1, 155)
        return np.c_[8.*np.sin(angles), 8.*(1.-np.cos(angles)), angles]

    def test_closed_lap_matches_forward_exit_only(self):
        lap = DirectedLap()
        for i, pose in enumerate(self.circle()):
            lap.observe(pose, i*100_000_000)
        self.assertTrue(lap.ready)
        self.assertAlmostEqual(lap.length_m, 16.*np.pi, delta=.2)
        before = (.5, 0.)
        exit_xy = (8.*np.sin(1.2), 8.*(1.-np.cos(1.2)))
        match = lap.match_downstream(before, 0., exit_xy, 1.2)
        self.assertIsNotNone(match)
        self.assertLess(match.distance_m, .1)
        self.assertAlmostEqual(match.advance_m, 9.1, delta=.25)
        self.assertIsNone(lap.match_downstream(before, 0., exit_xy, 1.2+np.pi))
        upstream = (-4., 8.-np.sqrt(8.**2-4.**2))
        self.assertIsNone(lap.match_downstream(before, 0., upstream, -.52))
        # A candidate just upstream is within Euclidean range of an allowed
        # downstream point. Endpoint clipping must not leak the wrong leg in.
        near_upstream = (-.30, 8.-np.sqrt(8.**2-.30**2))
        self.assertIsNone(lap.match_downstream(before, 0., near_upstream, -.04))

    def test_bypassed_signal_uses_pre_entry_station_and_preserves_direction(self):
        lap = DirectedLap()
        for i, pose in enumerate(self.circle()):
            lap.observe(pose, i*100_000_000)
        lamp = (4., -6.)
        exit_xy = (8.*np.sin(1.2), 8.*(1.-np.cos(1.2)))
        self.assertIsNone(lap.match_downstream(lamp, 0., exit_xy, 1.2))
        fallback = dict(fallback_anchor_xy=(.5, 0.), fallback_anchor_advance_m=4.)
        match = lap.match_downstream(lamp, 0., exit_xy, 1.2, **fallback)
        self.assertIsNotNone(match)
        self.assertAlmostEqual(match.advance_m, 5.1, delta=.25)
        before_virtual_signal = (8.*np.sin(.36), 8.*(1.-np.cos(.36)))
        self.assertIsNone(lap.match_downstream(lamp, 0., before_virtual_signal, .36, **fallback))
        self.assertIsNone(lap.match_downstream(lamp, 0., exit_xy, 1.2+np.pi, **fallback))

    def test_pose_jump_cannot_join_two_incomplete_traces(self):
        lap = DirectedLap()
        for i, pose in enumerate(self.circle()[:100]):
            lap.observe(pose, i*100_000_000)
        self.assertFalse(lap.ready)
        lap.observe([100., 100., 0.], 10_000_000_000)
        for i, pose in enumerate(self.circle()[100:], 101):
            lap.observe(pose, i*100_000_000)
        self.assertFalse(lap.ready)

    def test_crossing_clockwise_pose_change_cannot_close_backwards(self):
        lap = DirectedLap()
        poses = self.circle().copy()
        poses[-5:, 2] += np.pi
        for i, pose in enumerate(poses):
            lap.observe(pose, i*100_000_000)
        self.assertFalse(lap.ready)


if __name__ == "__main__":
    unittest.main()
