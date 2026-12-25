import unittest

import numpy as np

from aiformula_frontend_demo.crossing_reachability import BRAKING_M_S2
from aiformula_frontend_demo.local_speed_profile import ACCELERATION_M_S2, verified_speed_profile


class LocalSpeedProfileTests(unittest.TestCase):
    @staticmethod
    def line(end):
        distance = np.linspace(.9, end, 48)
        return np.c_[distance, np.zeros((48, 2))]

    def test_finite_view_profile_accelerates_and_can_stop(self):
        profile = verified_speed_profile(self.line(8.), .4, 2., command_interval_s=.25)
        self.assertAlmostEqual(profile.command_limit_m_s, .625)
        self.assertAlmostEqual(profile.distance_m[-1], 7.35)
        self.assertEqual(profile.speed_m_s[-1], 0.)
        delta = np.diff(profile.speed_m_s**2)
        ds = np.diff(profile.distance_m)
        self.assertTrue(np.all(delta <= 2.*ACCELERATION_M_S2*ds+1e-8))
        self.assertTrue(np.all(-delta <= 2.*BRAKING_M_S2*ds+1e-8))

    def test_corner_reduces_command_before_entering_bend(self):
        distance = np.linspace(.9, 9., 150)
        kappa = .30
        turn_at = 2.
        delta = np.maximum(0., distance-turn_at)
        yaw = delta*kappa
        x = np.minimum(distance, turn_at)+np.sin(yaw)/kappa
        y = (1.-np.cos(yaw))/kappa
        turning = verified_speed_profile(np.c_[x, y, yaw], 2., 2.)
        straight = verified_speed_profile(self.line(9.), 2., 2.)
        self.assertLess(turning.command_limit_m_s, straight.command_limit_m_s)


class DirectionGuardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import sys
        from pathlib import Path

        root = Path(__file__).resolve().parents[4]
        worker_dir = root/"tools/unity_lap"
        if not (worker_dir/"worker.py").is_file():
            raise unittest.SkipTest("Unity frontend worker is unavailable")
        sys.path.insert(0, str(worker_dir))
        from worker import _committed_turn_yaw

        cls.guard = staticmethod(_committed_turn_yaw)

    def test_centered_first_point_does_not_reverse_committed_bend(self):
        points = [(1.5, 0.), (2.5, -.0269), (3.5, -.17)]
        x = np.linspace(.9, 5., 21)
        bend = -.03*np.maximum(0., x-1.5)**2
        path = np.c_[x, bend, np.arctan(-.06*np.maximum(0., x-1.5))]
        yaw = self.guard(points, path, 2., .35)
        self.assertLess(yaw, 0.)
        self.assertGreaterEqual(yaw, -.39)
        self.assertIsNone(self.guard(points, path, -.5, .35))

    def test_visible_s_bend_is_a_valid_sign_change(self):
        points = [(1.5, 0.), (2.5, -.07), (3.5, -.17)]
        x = np.linspace(.9, 5., 21)
        heading = .12*np.sin(2.*(x-.9))
        self.assertIsNone(self.guard(points, np.c_[x, -.04*x*x, heading], 2., .35))


if __name__ == "__main__":
    unittest.main()
