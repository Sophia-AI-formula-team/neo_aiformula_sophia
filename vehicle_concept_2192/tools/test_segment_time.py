"""无需硬件。相同运动在不同采集节奏下应给出相同分段用时。"""
import unittest
from types import SimpleNamespace
import numpy as np
from concept_field.update import SegmentClock
from concept_field.laps import Pace


class Course:
    length = 140.
    version = 0
    map = {}
    audit = {'alpha': 1.}

    def __init__(self):
        self.response = SimpleNamespace(command_cap=4., gain=[1.], base=[1.],
                                        tau=[.4], brake=1.5)
        self.revisions = []
        self.records = 0

    def update(self, seconds, end):
        self.revisions.append(seconds)

    def record(self, decision):
        self.records += 1

    def clear_lap(self):
        self.records = 0


def drive(hz, drop=False, pause=0, start=0):
    course = Course()
    epoch = 1795236778.
    course.submitted = epoch
    pace = Pace(course, 4.)
    decision = SimpleNamespace(report={'margin_m': .4}, path=SimpleNamespace(x=[12.]), reason='ok')
    for i in range(start, (40+pause)*hz+1):
        if drop and i != (40+pause)*hz and i % 7 == 3:
            continue
        t = i/hz
        course.tick = epoch + t
        course.phase = (t-min(max(0., t-10.), pause))*3.5 % course.length
        pace.after(decision)
        pace.before()
    return pace


class TimeTests(unittest.TestCase):
    def test_elapsed_not_count(self):
        for hz in (5, 10, 15, 30):
            for drop in (False, True):
                with self.subTest(hz=hz, drop=drop):
                    pace = drive(hz, drop)
                    self.assertEqual(pace.turns, 1)
                    np.testing.assert_allclose(pace.history[0]['seconds'], [4.]*10, atol=1e-6)
                    np.testing.assert_allclose(pace.m.revisions[0], pace.history[0]['seconds'])
                    self.assertEqual(pace.history[0]['why'], ['reserve']*10)

    def test_pause_and_map_wait(self):
        pace = drive(15, pause=2, start=6)
        expected = [4.]*10
        expected[2] += 2.
        np.testing.assert_allclose(pace.history[0]['seconds'], expected, atol=1e-6)

    def test_no_fake_first_frame_or_replayed_time(self):
        c = SegmentClock(10)
        c.advance(12., 1.75)
        self.assertEqual(c.seconds.sum(), 0.)
        for tick in (12., 11., float('nan')):
            self.assertEqual(c.advance(tick, 2.1), (False, None))
        c.advance(12.2, 2.25)
        np.testing.assert_allclose(c.seconds[1:3], [.1, .1])

    def test_wrap_preserves_remainder(self):
        c = SegmentClock(10)
        c.advance(17., 9.9)
        _, completed = c.advance(17.2, .1)
        c.advance(17.3, .1)
        self.assertAlmostEqual(completed[9], .1)
        self.assertAlmostEqual(c.seconds[0], .2)
        self.assertAlmostEqual(completed.sum()+c.seconds.sum(), .3)

    def test_rate_change_in_one_lap(self):
        c = SegmentClock(10)
        times = [i/5 for i in range(97)] + [19.2+i/30 for i in range(1, 625)]
        for tick in times:
            _, result = c.advance(tick, (tick/4) % 10)
        np.testing.assert_allclose(result, [4.]*10)

    def test_background_update_gets_same_times(self):
        from unittest.mock import patch
        from concept_field import laps
        m = object.__new__(laps.Survey)
        m.map, m.grid, m.length = {}, range(100), 140.
        m.pending, m.tick, m.response = None, 42., SimpleNamespace(info=dict)
        m.bank = {'records': []}
        m.obs, m.perf, m.marks, m.tape = [(1,)], [(2,)], [], [(0., 0.), (42., 140.)]
        times = np.array([4., 6.] + [4.]*8)
        with patch.object(laps, '_pool') as pool, patch.object(laps, 'measure', return_value={}), \
                patch.object(laps, 'finish', return_value=None):
            m.update(times, 42.)
            args = pool.submit.call_args[0]
            self.assertIs(args[0], laps.revise)
            np.testing.assert_array_equal(args[-1], times)
            self.assertEqual(args[3:5], ([(1,)], [(2,)]))
            self.assertEqual((m.obs, m.perf, m.tape), ([], [], [(42., 140.)]))

    def test_archive_uses_interpolated_crossing_time(self):
        from unittest.mock import patch
        from concept_field import laps
        m = object.__new__(laps.Survey)
        m.map, m.grid, m.length = {}, range(100), 140.
        m.pending, m.tick, m.response = None, 140.1, SimpleNamespace(info=dict)
        m.bank, m.version, m.plan = {'records': []}, 1, {'line': np.zeros(100)}
        m.obs, m.perf, m.marks = [(1,)], [(2,)], []
        m.tape = [(100.1 + i/10, i*.35, 0., 1., 1., 3.5) for i in range(401)]
        with patch.object(laps, '_pool'), patch.object(laps, 'measure', return_value={}):
            m.update(np.full(10, 4.), 140.04)
        saved = m.bank['records'][0]
        np.testing.assert_allclose([saved['start'], saved['end'], saved['seconds']],
                                   [100.04, 140.04, 40.])

    def test_two_laps_and_rollback(self):
        m = Course()
        p = Pace(m, 4.)
        d = SimpleNamespace(report={}, path=None, reason='ok')
        for i in range(401):
            m.tick = 100.+i*.1
            m.phase = i*.35 % m.length
            p.before()
            p.after(d)
        for i in range(1, 646):
            m.tick = 140.+i/15
            m.phase = (i*m.length/645) % m.length
            p.before()
            p.after(d)
        self.assertEqual(p.turns, 2)
        np.testing.assert_allclose(p.history[0]['seconds'], [4.]*10)
        np.testing.assert_allclose(p.history[1]['seconds'], [4.3]*10)
        self.assertEqual(p.history[1]['why'], ['rollback']*10)
        np.testing.assert_allclose(p.best, [4.]*10)


if __name__ == '__main__':
    unittest.main()
