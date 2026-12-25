"""离线状态机回归。只调用纯 Python，禁止构造 ROS / CAN 接口。"""
import unittest
from concept_control_gate.core import Gate, ZERO, ZERO_FRAME
from concept_control_gate.limits import FieldLimits

class GapTests(unittest.TestCase):
    def setUp(self):
        a=self.a=Gate()
        a.recover_gap=True
        a.enable(True,1.)
        a.joy(False,ZERO,1.01,1.01,1.01)
        self.assertTrue(a.resume(1.02,1.02))
        a.tick(1.03,1.03)
        for t in (1.04,1.12,1.20):a.motor(ZERO_FRAME,t,t,t)
        self.assertEqual(a.command((1.,0.),1.05,1.24,1.24),'accepted')
        a.joy(False,ZERO,1.24,1.24,1.24)
        a.motor(ZERO_FRAME,1.25,1.25,1.25)
        # 转换器连续回传
        self.assertEqual(a.tick(1.26,1.26),(1.,0.))
        a.motor(ZERO_FRAME,1.32,1.32,1.32)
    def test_drop(self):
        a=self.a
        self.assertEqual(a.tick(1.36,1.36),ZERO)
        self.assertFalse(a.paused)
        self.assertFalse(a.ready)
        self.assertEqual(a.motor(bytes([1])*8,1.365,1.365,1.365),ZERO_FRAME)
        self.assertEqual(a.command((1.,0.),1.18,1.37,1.37),'accepted')
        self.assertEqual(a.tick(1.38,1.38),ZERO)
        a.motor(ZERO_FRAME,1.39,1.39,1.39)
        self.assertEqual(a.tick(1.40,1.40),(1.,0.))
    def test_stale_burst(self):
        a=self.a
        for t in [1.36,1.56,1.71]:
            self.assertEqual(a.command((1.,0.),t-.29,t,t),'expired_image')
            self.assertEqual(a.auto_at,1.24)
            self.assertFalse(a.auto_is_fresh(t,t))
        self.assertEqual(a.command((1.,0.),1.69,1.75,1.75),'timed_out')
        self.assertTrue(a.paused)
    def test_steady_deadline(self):
        a=self.a
        a.check_auto_time(1.31,1.51)
        self.assertEqual(a.auto,ZERO)
        self.assertFalse(a.paused)
        a.check_auto_time(1.32,1.75)
        self.assertTrue(a.paused)
    def test_reject_old(self):
        a=self.a
        a.tick(1.36,1.36)
        self.assertEqual(a.command((1.,0.),1.05,1.37,1.37),'before_resume_or_duplicate')
        self.assertEqual(a.command((1.,0.),1.5,1.37,1.37),'expired_or_future')
        self.assertEqual(a.auto,ZERO)
    def test_emergency(self):
        a=self.a
        a.tick(1.36,1.36)
        a.emergency(True,1.37)
        self.assertEqual(a.command((1.,0.),1.37,1.38,1.38),'inactive')
        self.assertEqual(a.tick(1.38,1.38),ZERO)
        self.assertFalse(a.enabled)
    def test_manual(self):
        a=self.a
        a.tick(1.36,1.36)
        a.joy(True,(-1.,0.),1.37,1.37,1.37)
        self.assertEqual(a.demand(1.38,1.38),(-1.,0.))
        a.joy(False,ZERO,1.39,1.39,1.39)
        self.assertEqual(a.command((1.,0.),1.39,1.40,1.40),'inactive')
        self.assertTrue(a.paused)
    def test_zero(self):
        a=self.a
        self.assertEqual(a.command(ZERO,1.32,1.33,1.33),'accepted')
        self.assertEqual(a.tick(1.34,1.34),ZERO)
    def test_other_profiles(self):
        a=self.a
        a.recover_gap=False
        self.assertEqual(a.tick(1.36,1.36),ZERO)
        self.assertTrue(a.paused)
if __name__=='__main__':unittest.main()
