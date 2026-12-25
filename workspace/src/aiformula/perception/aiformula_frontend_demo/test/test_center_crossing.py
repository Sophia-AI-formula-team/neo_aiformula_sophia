import json
import unittest
from contextlib import nullcontext
from unittest.mock import Mock, PropertyMock, patch

import cv2
import numpy as np

from aiformula_frontend_demo.band_search import _checked_strip, heading_preference_cost, lane_heading_cost
from aiformula_frontend_demo import center_crossing
from aiformula_frontend_demo.center_crossing import CenterCrossing, CorridorGuide
from aiformula_frontend_demo.crossing_reachability import (
    LYA_CRAWL_CURVATURE_LIMIT, LYA_EFFICIENT_CURVATURE, Motion, Reachability, assess_reachability, calibrated_bend_speed,
)
from aiformula_frontend_demo.directed_lap import DownstreamMatch
from aiformula_frontend_demo.exit_tracking import OdomExitTrack, same_exit_pavement
from aiformula_frontend_demo.oa_stage import OaStage
from test_single_frame_paint import CAMERA, ground_rect


def surface(*rectangles):
    mask = np.zeros((CAMERA.height, CAMERA.width), np.uint8)
    for rectangle in rectangles:
        cv2.fillPoly(mask, [ground_rect(*rectangle)], 1)
    return mask != 0


class OdomExitTrackTest(unittest.TestCase):
    def test_reprojection_holds_the_axis_without_adding_a_missing_sample(self):
        track = OdomExitTrack()
        self.assertEqual(track.observe(np.array([0., 0., .05]), 100_000_000, .25)[1], 1)
        self.assertEqual(track.observe(np.array([.20, 0., .12]), 400_000_000, .18)[1], 2)

        axis, samples = track.observe(np.array([.40, 0., .20]), 700_000_000, None)
        self.assertAlmostEqual(axis, .10)
        self.assertEqual(samples, 2)

        axis, samples = track.observe(np.array([.55, 0., .22]), 900_000_000, .08)
        self.assertAlmostEqual(axis, .08)
        self.assertEqual(samples, 3)

    def test_stationary_frames_do_not_extend_the_evidence_window(self):
        track = OdomExitTrack()
        pose = np.zeros(3)
        for stamp in (100_000_000, 500_000_000, 900_000_000, 1_550_000_000):
            _, samples = track.observe(pose, stamp, .1)
            self.assertEqual(samples, 1)
        self.assertIsNone(track.observe(pose, 1_950_000_000, None))

    def test_disagreeing_branch_and_long_displacement_clear_old_support(self):
        track = OdomExitTrack()
        track.observe(np.zeros(3), 100_000_000, .1)
        _, samples = track.observe(np.array([.20, 0., 0.]), 400_000_000, .1)
        self.assertEqual(samples, 2)

        axis, samples = track.observe(np.array([.40, 0., 0.]), 700_000_000, 1.0)
        self.assertAlmostEqual(axis, 1.0)
        self.assertEqual(samples, 1)
        self.assertIsNone(track.observe(np.array([3.1, 0., 0.]), 900_000_000, None))

    def test_temporal_exit_tracking_is_opt_in(self):
        self.assertIsNone(CenterCrossing(hybrid=True).exit_track)
        self.assertIsInstance(CenterCrossing(hybrid=True, track_exit=True).exit_track, OdomExitTrack)


class ExitPavementTest(unittest.TestCase):
    def setUp(self):
        self.config = OaStage(.55, .08, 11.5).config
        self.half_width = self.config.vehicle_width_m/2+self.config.clearance_m

    def checked_straight(self, mask, lateral=0., start=.9):
        x = np.linspace(start, 8., 181)
        checked = _checked_strip(CAMERA, mask, x, np.full_like(x, lateral), np.zeros_like(x),
                                 self.config)
        self.assertIsNotNone(checked)
        return checked[0]

    def test_full_width_asphalt_connects_a_laterally_offset_outlet(self):
        mask = surface((.2, 20., -3.5, 3.5))
        path = self.checked_straight(mask)
        for offset in (-3., 3.):
            with self.subTest(offset=offset):
                # The mouth is already behind ego. Test its forward continuation.
                mouth = np.array([-.8, offset])
                self.assertTrue(same_exit_pavement(CAMERA, mask, path, mouth, 0., self.half_width))

    def test_parallel_strips_separated_by_a_forbidden_median_are_distinct(self):
        pieces = surface((.2, 20., -3.5, 1.2), (.2, 20., 1.8, 3.5))
        path = self.checked_straight(pieces)
        self.checked_straight(pieces, lateral=3., start=4.)
        mouth = np.array([-.8, 3.])
        self.assertFalse(same_exit_pavement(CAMERA, pieces, path, mouth, 0., self.half_width))

    def test_a_mouth_axis_outside_the_camera_has_no_visible_connection(self):
        mask = surface((.2, 20., -60., 60.))
        path = self.checked_straight(mask)
        mouth = np.array([-.8, 30.])
        self.assertFalse(same_exit_pavement(CAMERA, mask, path, mouth, 0., self.half_width))


class CrossingRecoveryTest(unittest.TestCase):
    def setUp(self):
        self.config = OaStage(.55, .08, 11.5).config

    def checked_straight(self, planner, permitted, end):
        x = np.linspace(.9, end, 100)
        checked = _checked_strip(CAMERA, permitted, x, np.zeros_like(x), np.zeros_like(x),
                                 self.config)
        self.assertIsNotNone(checked)
        result = planner._result("fixture", permitted)
        result.path, result.center_uv, result.band = checked
        return result

    def test_entry_retry_waits_for_three_geometry_misses_and_preserves_red_gate(self):
        planner = CenterCrossing(hybrid=True)
        planner.latched_pose = np.zeros(3)
        planner.signal = np.array([9.4, 0.])
        planner.phase = "enter_corridor"
        pose = np.array([0., 2.7, 0.])
        road = surface((.2, 16., -4., 4.))
        missing_paint = surface((3.9, 4.1, -.48, .48))
        allowed = road & ~missing_paint
        gate = planner._gate_mask(CAMERA, pose, allowed.shape, half_width=5.)
        self.assertTrue(gate.any())

        def route(camera, route_allowed, permitted, config, ego_pose, lateral, heading,
                  motion_state, *, stamp, candidate_trace=None):
            if stamp == 300_000_000:
                return self.checked_straight(planner, permitted, 3.2), None, .30
            if np.any(permitted & missing_paint):
                np.testing.assert_equal(route_allowed, road)
                np.testing.assert_equal(permitted, road & ~gate)
                return self.checked_straight(planner, permitted, 4.6), None, .30
            return planner._result("fixture", permitted), None, .30

        # Include a fabricated forbidden pixel set in the callback to exercise
        # the gate veto separately from semantic paint classification.
        with patch.object(planner, "_route", side_effect=route), patch(
                "aiformula_frontend_demo.center_crossing.assess_reachability",
                return_value=Reachability(.4, 0., False)):
            repair = Mock(return_value=missing_paint | gate)
            for frame in range(1, 6):
                result = planner.step(CAMERA, allowed, self.config, [], pose, frame*100_000_000,
                                      entry_paint=repair)
                repair.assert_not_called()
                if frame == 3:
                    self.assertGreater(len(result.path), 0)
                    self.assertFalse(result.metrics["red_motion_reachable"])
                else:
                    self.assertEqual(result.reason, "red_center_no_checked_path")
            recovered = planner.step(CAMERA, allowed, self.config, [], pose, 600_000_000,
                                     entry_paint=repair)

        repair.assert_called_once_with()
        self.assertAlmostEqual(recovered.path[-1, 0], 4.6)
        self.assertEqual(recovered.metrics["red_entry_paint_recovered_px"], np.count_nonzero(missing_paint))
        self.assertFalse(np.any((recovered.band != 0) & gate))

    def test_seek_reanchor_requires_stale_progress_and_spatial_confirmation(self):
        planner = CenterCrossing(hybrid=True, seek_reanchor=True)
        planner.phase = "seek_heading"
        planner.branch_world = np.array([-5., 0.])
        road = surface((.2, 20., -1.4, 1.4))

        def frame(x, stamp, heading):
            pose = np.array([x, 0., 0.])
            prior = self.checked_straight(planner, road, 4.5)
            return planner._reobserve_seek(CAMERA, road, self.config, prior, None, pose, stamp, heading)

        for x, stamp, heading in ((0., 100_000_000, -.65), (1.2, 300_000_000, -.55)):
            result, axis = frame(x, stamp, heading)
            self.assertIsNone(axis)
            self.assertNotIn("red_seek_reanchor_triggered", result.metrics)

        first, axis = frame(2.4, 500_000_000, -.55)
        self.assertIsNone(axis)
        self.assertEqual(first.metrics["red_seek_reanchor_samples"], 1)
        stopped, axis = frame(2.4, 650_000_000, -.55)
        self.assertIsNone(axis)
        self.assertEqual(stopped.metrics["red_seek_reanchor_samples"], 1)

        fresh, axis = frame(2.6, 800_000_000, -.55)
        self.assertIsNotNone(axis)
        self.assertAlmostEqual(axis, 0., delta=.1)
        self.assertEqual(fresh.metrics["red_seek_reanchor_samples"], 2)
        self.assertGreaterEqual(fresh.path[-1, 0], 4.8)
        self.assertFalse(np.any((fresh.band != 0) & ~road))


class InteriorCrossingTest(unittest.TestCase):
    def setUp(self):
        self.config = OaStage(.55, .08, 11.5).config
        self.planner = CenterCrossing()
        self.pose = np.zeros(3)

    def activate(self, allowed, signal_forward=9.4):
        signal = [{"forward_m": signal_forward, "lateral_m": -.6}]
        for frame in range(1, 4):
            result = self.planner.step(CAMERA, allowed, self.config, signal, self.pose, frame*100_000_000)
        return result

    def assert_checked(self, result):
        self.assertGreater(len(result.path), 2)
        self.assertTrue(np.all(np.diff(result.path[:, 0]) > 0.))
        self.assertFalse(np.any((result.band != 0) & ~result.allowed))
        self.assertTrue(result.metrics["red_current_frame_search"])
        json.dumps(result.metrics, allow_nan=False)

    def test_parallel_pavement_and_red_gate_do_not_create_a_branch(self):
        result = self.activate(surface((.20, 24., -4.8, 4.8)))
        self.assert_checked(result)
        self.assertIsNone(result.metrics["red_local_goal_m"])
        self.assertLess(result.path[-1, 0], self.planner._gate_stations()[0])

    def test_gate_stays_before_the_signal_even_on_a_late_detection(self):
        self.planner.latched_pose = self.pose.copy()
        for station in (.8, 3., 9.4, 17.):
            self.planner.signal = np.array([station, 0.])
            [(start, end, low, high)] = self.planner._gate_rectangles(5.)
            self.assertLess(start, end)
            self.assertAlmostEqual(end, station-.65)
            self.assertEqual((low, high), (-5., 5.))
        self.planner.signal = np.array([9.4, 0.])
        mask = self.planner._gate_mask(CAMERA, self.pose, (CAMERA.height, CAMERA.width), half_width=5.)
        samples, _ = CAMERA.ground_to_image([(7.4, 0.), (9.4, 0.), (10.4, 0.)])
        pixels = np.rint(samples).astype(int)
        self.assertEqual([bool(mask[v, u]) for u, v in pixels], [True, False, False])

    def test_late_latch_stops_when_the_gate_reaches_ego(self):
        result = self.activate(surface((.20, 24., -4.8, 4.8)), signal_forward=.8)
        self.assertEqual(result.reason, "red_stop_at_gate")
        self.assertEqual(len(result.path), 0)

    def test_branch_is_held_through_one_missing_frame_and_can_recover(self):
        self.planner = CenterCrossing(11.8)
        left = surface((.20, 24., -2., 1.5), (4., 10., .9, 11.))
        right = surface((.20, 24., -1.5, 2.), (4., 10., -11., -.9))
        first = self.activate(left, signal_forward=11.5)
        self.assert_checked(first)
        self.assertGreater(first.path[-1, 1], 2.)
        self.assertGreater(first.metrics["red_local_goal_m"][1], 0.)
        for frame in (4, 5):
            result = self.planner.step(CAMERA, right, self.config, [], self.pose, frame*100_000_000)
            self.assertEqual(result.metrics["red_entry_side"], 1)
            self.assertIsNone(result.metrics["red_local_goal_m"])
        recovered = self.planner.step(CAMERA, right, self.config, [], self.pose, 600_000_000)
        self.assert_checked(recovered)
        self.assertLess(recovered.path[-1, 1], -2.)
        self.assertLess(recovered.metrics["red_local_goal_m"][1], 0.)
        self.assertEqual(recovered.metrics["red_entry_side"], -1)

    def test_commitment_keeps_a_checked_entrance_at_zero_lateral_motion(self):
        left = surface((.20, 24., -2., 1.5), (4., 10., .9, 11.))
        both = surface((.20, 24., -2., 1.5), (4., 10., .9, 11.), (4., 10., -11., -.9))
        first = self.activate(left)
        self.assertEqual(first.metrics["red_entry_side"], 1)
        result = self.planner.step(CAMERA, both, self.config, [], self.pose, 400_000_000)
        self.assert_checked(result)
        self.assertGreater(result.metrics["red_local_goal_m"][1], 0.)
        self.assertEqual(result.metrics["red_entry_side"], 1)

    def test_hybrid_red_wait_requires_same_signal_green_on_three_frames(self):
        self.planner = CenterCrossing(11.8, hybrid=True, first_lap_wait=True)
        road = surface((.20, 24., -3.2, 3.2))
        activated = self.activate(road, signal_forward=11.5)
        self.assertEqual(activated.metrics["red_phase"], "wait_signal")
        self.assertFalse(activated.metrics["red_lap_reference_ready"])
        pose = np.array([6., 0., 0.])
        unrelated = [{"forward_m": 5.5, "lateral_m": 4.}]
        correct = [{"forward_m": 5.5, "lateral_m": -.6}]
        for frame in (4, 5, 6):
            held = self.planner.step(CAMERA, road, self.config, [], pose, frame*100_000_000,
                                     signals_green=unrelated)
            self.assertEqual(held.reason, "red_wait_for_green")
            self.assertEqual(len(held.path), 0)
        for frame in (7, 8):
            held = self.planner.step(CAMERA, road, self.config, [], pose, frame*100_000_000,
                                     signals_green=correct)
            self.assertEqual(held.reason, "red_wait_for_green")
        self.assertIsNone(self.planner.step(CAMERA, road, self.config, [], pose, 900_000_000,
                                            signals_green=correct))
        self.assertTrue(self.planner.take_completion()["red_signal_released"])

    def test_hybrid_first_lap_falls_back_when_no_entrance_is_visible(self):
        self.planner = CenterCrossing(11.8, hybrid=True)
        road = surface((.20, 24., -1.3, 1.3))
        initial = self.activate(road, signal_forward=11.5)
        self.assertEqual(initial.metrics["red_phase"], "approach")
        self.assertFalse(initial.metrics["red_entry_confirmed"])
        pose = np.array([6., 0., 0.])
        stopped = self.planner.step(CAMERA, road, self.config, [], pose, 400_000_000)
        self.assertEqual(stopped.reason, "red_wait_for_green")
        self.assertFalse(stopped.metrics["red_lap_reference_ready"])
        self.assertEqual(len(stopped.path), 0)

    def test_hybrid_committed_center_branch_does_not_switch_on_only_left_view(self):
        self.planner = CenterCrossing(11.8, hybrid=True)
        main = surface((.20, 24., -3., 3.))
        self.activate(main, signal_forward=11.5)
        self.planner.phase = "seek_heading"
        self.planner.branch_world = np.array([7.5, 14.])
        self.planner.branch_yaw = 0.
        pose = np.array([4., 8., np.pi/2])
        left_only = surface((.20, 10., -1.1, 2.), (4., 10., 1.5, 12.))
        result = self.planner.step(CAMERA, left_only, self.config, [], pose, 400_000_000)
        self.assertTrue(result.metrics["red_maneuver_committed"])
        self.assertIsNone(result.metrics["red_local_goal_m"])
        if len(result.path):
            self.assert_checked(result)
            self.assertLess(result.path[-1, 2], 0.)
        else:
            self.assertEqual(result.reason, "red_wait_for_branch")

    def test_short_locked_branch_is_only_extended_in_the_committed_direction(self):
        planner = CenterCrossing(11.8, hybrid=True)
        planner.phase = "seek_heading"
        planner.latched_pose = np.array([0., 0., -.85])
        planner.branch_yaw = -.85
        planner.branch_world = np.array([2.5, -.6])
        road = surface((.2, 12., -4., 4.))
        short = np.array([[.9, 0., 0.], [1.75, -.2, -.27], [2.5, -.6, -.43]])
        for tail_yaw, should_replace in ((.38, False), (-.68, True)):
            with self.subTest(tail_yaw=tail_yaw):
                local = planner._result("test", road)
                local.path = short.copy()
                local.metrics["score"] = 1.
                extension = np.vstack((short, [3.8, -1.1, tail_yaw]))
                prefix = (extension, local.center_uv, local.band), {"red_curved_prefix": True}
                with patch.object(center_crossing, "_openings", return_value=[]), \
                     patch.object(center_crossing, "_forward_sector", return_value=None), \
                     patch.object(center_crossing, "_continuation", return_value=(2., -.85)), \
                     patch.object(center_crossing, "search_band", return_value=local), \
                     patch.object(center_crossing, "_curved_prefix", return_value=prefix) as extend:
                    result, _, _ = planner._route(CAMERA, road, road, self.config, self.pose, 8., -.85, None)
                self.assertEqual(extend.call_args.kwargs["turn_side"], -1.)
                np.testing.assert_equal(result.path, extension if should_replace else short)

    def test_corridor_a_rechecks_same_entrance_through_phase_change(self):
        planner = CenterCrossing(hybrid=True, keep_corridor=True)
        road = surface((.2, 12., -1.1, 1.1))
        x = np.linspace(.9, 5.5, 80)
        initial = planner._result("test", road)
        initial.path = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
        initial.metrics.update(red_branch_continuation_m=2., red_branch_axis_rad=0.)
        planner.entry_confirmed = True
        planner._remember_corridor(initial, (5.5, 0.), self.pose, 100_000_000)
        planner.phase = "enter_corridor"
        current_pose = np.array([.60, 0., 0.])
        route, goal, _ = planner._route(CAMERA, road, road, self.config, current_pose, 2.2, 0., None,
                                        stamp=300_000_000)
        self.assertTrue(route.metrics["red_corridor_continued"])
        self.assertIsNone(goal)
        self.assertEqual(route.metrics["red_corridor_scope"], "entry")
        self.assertGreater(route.path[-1, 0], 5.5)
        self.assertFalse(np.any((route.band != 0) & ~road))

    def test_corridor_a_shortens_target_along_the_observed_turn_axis(self):
        planner = CenterCrossing(hybrid=True, keep_corridor=True)
        motion, options = planner._route_options(self.config, "enter_corridor", 0.)
        road = surface((.2, 12., -4.2, 4.2))
        guide = CorridorGuide("entry", 100_000_000, self.pose,
                             np.array([[.9, 0., 0.], [2., 1., .6], [5.4, 3.05, .895]]),
                             np.array([5.4, 3.05]), .895)
        empty = planner._result("empty", road)
        with patch.object(center_crossing, "search_band", return_value=empty) as search:
            self.assertIsNone(planner._same_corridor_route(
                CAMERA, road, motion, options, guide, self.pose, 300_000_000))
        target = search.call_args.kwargs["terminal_target"]
        self.assertAlmostEqual(target[1], 3.55, places=5)
        self.assertAlmostEqual((target[1]-3.05)/(target[0]-5.4), np.tan(.895))

    def test_corridor_a_extends_beyond_old_mouth_and_does_not_cross_a_new_block(self):
        planner = CenterCrossing(hybrid=True, keep_corridor=True)
        motion, options = planner._route_options(self.config, "merge", 0.)
        x = np.linspace(.9, 6.55, 80)
        prior = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
        guide = CorridorGuide("merge", 100_000_000, self.pose, prior, np.array([1.8, 0.]), 0.)
        current_pose = np.array([2.1, 0., 0.])
        self.assertLess(guide.in_frame(current_pose, 500_000_000)[0][0], 0.)
        road = surface((.2, 12., -1.1, 1.1))
        route = planner._same_corridor_route(CAMERA, road, motion, options, guide, current_pose, 500_000_000)
        self.assertGreater(route.path[-1, 0], 4.2)
        self.assertFalse(np.any((route.band != 0) & ~road))
        # Driveable asphalt on the far side gives no permission to bridge the gap.
        blocked = road & ~surface((1.55, 2.10, -1.1, 1.1))
        self.assertIsNone(planner._same_corridor_route(
            CAMERA, blocked, motion, options, guide, current_pose, 500_000_000))
        self.assertIsNone(guide.in_frame(current_pose, 2_000_000_000))
        self.assertIsNone(guide.in_frame(np.array([4., 0., 0.]), 500_000_000))

    def test_direction_score_distinguishes_both_directions_of_a_tangent(self):
        x = np.linspace(1., 6., 20)
        direction = .6
        y = np.stack((x*np.tan(direction), np.zeros(len(x)), -x*np.tan(direction)))
        cost = heading_preference_cost(x, y, np.gradient(y, x, axis=1), -direction)
        self.assertLess(cost[2], cost[1])
        self.assertLess(cost[1], cost[0])

    def test_lane_heading_cost_uses_nearby_direction_only(self):
        x = np.linspace(1., 6., 25)
        guide = (x, .24*x+.55)
        along = .24*x
        angled = np.zeros_like(x)
        self.assertLess(lane_heading_cost(x, along, np.full_like(x, .24), (guide,)),
                        lane_heading_cost(x, angled, angled, (guide,)))
        far = (guide[0], guide[1]+6.)
        self.assertAlmostEqual(lane_heading_cost(x, angled, angled, (far,)), 0.)

    def test_central_crossing_prefers_the_heading_saved_before_entry(self):
        road = surface((.20, 24., -3., 3.))
        self.activate(road)
        # The vehicle has already turned left. There is open pavement
        # straight ahead, and the right branch continues the saved heading.
        interior = surface((.2, 24., -1.8, 1.8), (4., 10., -10., -1.))
        pose = np.array([4., 8., np.pi/2])
        result = self.planner.step(CAMERA, interior, self.config, [], pose, 400_000_000)
        self.assert_checked(result)
        self.assertEqual(result.metrics["red_phase"], "seek_heading")
        self.assertLess(result.path[-1, 1], -2.)
        self.assertAlmostEqual(result.metrics["red_saved_heading_error_rad"], -np.pi/2)
        self.assertIsNone(self.planner.take_completion())

    def test_measured_bend_envelope_keeps_the_tightest_arc_for_crawl_speed(self):
        self.assertAlmostEqual(float(calibrated_bend_speed(LYA_EFFICIENT_CURVATURE)), 1.05)
        self.assertAlmostEqual(float(calibrated_bend_speed(-LYA_CRAWL_CURVATURE_LIMIT)), .35)
        self.assertEqual(float(calibrated_bend_speed(LYA_CRAWL_CURVATURE_LIMIT+.02)), 0.)

    def test_same_turn_can_be_unreachable_at_the_current_speed(self):
        s = np.linspace(.9, 5., 50)
        angle = -.40*s
        curve = np.stack((np.sin(angle)/-.40, (1.-np.cos(angle))/-.40, angle), axis=1)
        slow = assess_reachability(curve, Motion(.10, -.03))
        fast = assess_reachability(curve, Motion(1.5, .10))
        self.assertTrue(slow.reachable)
        self.assertFalse(fast.reachable)
        self.assertLess(fast.speed_limit, 1.5)

    def test_hybrid_odom_can_take_the_matched_opposite_merge(self):
        main = surface((.20, 24., -1.5, 1.5))
        right = main | surface((4., 10., -11., -.9))
        both = right | surface((4., 10., .9, 11.))
        disconnected_right = right & ~surface((2.2, 3.5, -2., 2.))
        pose = np.array([6., 15., 0.])
        downstream = DownstreamMatch(.2, .1, 20., -np.pi/2, .08)

        def right_match(_anchor_xy, _anchor_yaw, exit_xy, _exit_yaw, *,
                        fallback_anchor_xy, fallback_anchor_advance_m):
            np.testing.assert_array_equal(fallback_anchor_xy, self.pose[:2])
            self.assertEqual(fallback_anchor_advance_m, 11.5)
            return downstream if exit_xy[1] < pose[1] else None

        for ready, match, mask, expected_side in (
            (False, right_match, right, None),
            (False, right_match, both, 1),
            (True, None, right, None),
            (True, right_match, main, None),
            (True, right_match, disconnected_right, None),
            (True, None, both, 1),
            (True, right_match, both, -1),
            (True, right_match, right, -1),
        ):
            with self.subTest(ready=ready, match=bool(match), expected_side=expected_side):
                self.planner = CenterCrossing(11.8, hybrid=True)
                self.planner.latched_pose = self.pose.copy()
                self.planner.signal = np.array([11.5, 0.])
                self.planner.phase = "follow_heading"
                self.planner.aligned_position = np.array([0., 15.])
                with patch.object(type(self.planner.lap), "ready", new_callable=PropertyMock, return_value=ready), \
                     patch.object(self.planner.lap, "match_downstream", side_effect=match, return_value=None) as matcher:
                    for frame in range(1, 5):
                        result = self.planner.step(CAMERA, mask, self.config, [], pose, frame*100_000_000)
                    if not ready or mask is main or mask is disconnected_right:
                        matcher.assert_not_called()
                    if expected_side is None:
                        self.assertEqual(self.planner.phase, "follow_heading")
                        self.assertIsNone(self.planner.branch_world)
                        continue
                    self.assert_checked(result)
                    self.assertEqual(self.planner.phase, "merge")
                    self.assertIsNotNone(self.planner.branch_world)
                    self.assertEqual(self.planner.merge_side, expected_side)
                    self.assertGreater(expected_side*result.path[-1, 1], 2.)
                    if expected_side == -1:
                        self.assertEqual(result.metrics["red_downstream_advance_m"], downstream.advance_m)
                        outgoing = surface((.20, 24., -3., 3.))
                        turned = np.array([15.5, 9.5, -np.pi/2])
                        for frame in range(5, 9):
                            self.assertIsNotNone(self.planner.step(CAMERA, outgoing, self.config, [], turned,
                                                                 frame*100_000_000))
                        advanced = turned + np.array([0., -.40, 0.])
                        self.assertIsNone(self.planner.step(CAMERA, outgoing, self.config, [], advanced,
                                                            1_150_000_000))
                        self.assertTrue(self.planner.take_completion()["red_exit_complete"])

    def test_late_merge_tracks_the_visible_axis_without_early_handoff(self):
        x = np.array([.2, 24., 24., .2])
        y = np.tan(-.20)*x + np.array([-2.6, -2.6, 2.6, 2.6])
        uv, _ = CAMERA.ground_to_image(np.column_stack((x, y)))
        asphalt = np.zeros((CAMERA.height, CAMERA.width), np.uint8)
        cv2.fillPoly(asphalt, [np.rint(uv).astype(np.int32)], 1)
        road = asphalt != 0
        pose = np.array([20., 15., 1.38])

        def configured_merge():
            planner = CenterCrossing(11.8, hybrid=True, calibrated_turns=True)
            planner.latched_pose = self.pose.copy()
            planner.signal = np.array([11.5, 0.])
            planner.phase = "merge"
            planner.merge_position = np.array([17., 10.])
            planner.merge_yaw = 0.
            planner.branch_world = np.array([19., 12.])
            planner.branch_yaw = np.pi/2
            planner.last_motion_observation = (0, pose.copy())
            return planner

        self.planner = configured_merge()
        result = self.planner.step(CAMERA, road, self.config, [], pose, 100_000_000)
        self.assert_checked(result)
        self.assertTrue(result.metrics["red_exit_axis_guided"])
        self.assertNotEqual(result.metrics["path_update"], "safe_prefix")
        self.assertGreater(result.path[-1, 0], 7.)
        self.assertLess(np.interp(2.5, result.path[:, 0], result.path[:, 2]), -.06)
        axis = result.metrics["red_exit_axis_error_rad"]
        self.assertLess(axis, -np.deg2rad(10.))
        self.assertLess(abs(result.metrics["red_local_exit_heading_error_rad"]-axis), .12)
        self.assertEqual(self.planner.exit_votes, 0)
        self.assertIsNone(self.planner.take_completion())

        for control, value in (("merge_yaw", .75), ("branch_yaw", 2.0),
                               ("merge_position", pose[:2].copy()), ("branch_world", None)):
            with self.subTest(control=control):
                planner = configured_merge()
                setattr(planner, control, value)
                result = planner.step(CAMERA, road, self.config, [], pose, 100_000_000)
                self.assertFalse(result.metrics.get("red_exit_axis_guided", False))

    def test_tracked_merge_requires_a_matching_mouth_fresh_axis_and_current_band(self):
        road = surface((.2, 24., -3., 3.))
        blocked = road & ~surface((1.35, 2.7, -3.2, 3.2))
        pose = np.array([20., 15., np.pi/2])
        for case in ("clear", "blocked", "wrong_branch", "no_mouth", "held_axis_only"):
            with self.subTest(case=case):
                planner = CenterCrossing(11.8, hybrid=True, calibrated_turns=True, track_exit=True)
                planner.latched_pose = self.pose.copy()
                planner.signal = np.array([11.5, 0.])
                planner.phase = "merge"
                planner.merge_position = np.array([17., 10.])
                planner.merge_yaw = 0.
                planner.branch_world = np.array([20., 17.])
                planner.branch_yaw = 0. if case == "wrong_branch" else np.pi/2
                planner.last_motion_observation = (0, pose.copy())
                if case != "no_mouth":
                    planner.exit_mouth = pose[:2] - np.array([0., .36])

                for i in range(3):
                    final_frame = i == 2
                    mask = blocked if final_frame and case == "blocked" else road
                    current_pose = pose + np.array([0., .20*i, 0.])
                    axis_source = (patch.object(center_crossing, "_observed_exit_axis", return_value=None)
                                   if final_frame and case == "held_axis_only" else nullcontext())
                    with axis_source:
                        result = planner.step(CAMERA, mask, self.config, [], current_pose,
                                              (i+1)*220_000_000)
                    if final_frame and case == "clear":
                        self.assertIsNone(result)
                        self.assertEqual(planner.take_completion()["red_exit_handoff_mode"], "tracked_outlet")
                        continue

                    self.assertIsNotNone(result)
                    self.assertFalse(np.any((result.band != 0) & ~mask))
                    self.assertIsNone(planner.take_completion())
                    if final_frame and case == "held_axis_only":
                        self.assertEqual(result.metrics["red_exit_track_samples"], 2)
                        self.assertIsNone(result.metrics["red_exit_track_axis_source"])

    def test_merge_needs_an_outgoing_corridor_and_measured_alignment(self):
        road = surface((.20, 24., -3., 3.))
        self.activate(road)
        interior_pose = np.array([4., 8., np.pi/2])
        self.planner.step(CAMERA, road, self.config, [], interior_pose, 400_000_000)
        restored = np.array([8., 15., 0.])
        for frame in (5, 6):
            self.planner.step(CAMERA, road, self.config, [], restored, frame*100_000_000)
        self.assertEqual(self.planner.phase, "follow_heading")
        further = np.array([10., 15., 0.])
        green_ahead = surface((7.4, 15., -7., 7.))
        dead_end = surface((.2, 7.4, -1.5, 1.5)) & ~green_ahead
        for frame in (7, 8, 9):
            result = self.planner.step(CAMERA, dead_end, self.config, [], further, frame*100_000_000,
                                       green=green_ahead)
            self.assertFalse(result.metrics["red_exit_opening_seen"])
            self.assertEqual(self.planner.phase, "follow_heading")

        # Geometric evidence of a lateral continuation suffices regardless
        # of which semantic class caused the observed through-road ending.
        lane = surface((.2, 7.4, -1.5, 1.5), (3.4, 7.4, -1.5, 10.)) & ~green_ahead
        for frame in (10, 11, 12):
            result = self.planner.step(CAMERA, lane, self.config, [], further, frame*100_000_000)
        self.assert_checked(result)
        self.assertEqual(self.planner.phase, "merge")
        self.assertGreater(result.path[-1, 1], 2.)

        # A wide region without observed road edges never completes the merge.
        open_area = surface((.2, 24., -12., 12.))
        merged = np.array([13., 17.4, np.pi/2])
        for frame in (13, 14, 15):
            self.planner.step(CAMERA, open_area, self.config, [], merged, frame*100_000_000)
            self.assertIsNone(self.planner.take_completion())
        self.assertEqual(self.planner.exit_votes, 0)

        # Seeing the lane clearly while stopped is insufficient. Complete
        # once the measured pose advances down the same observed road axis.
        for frame in (16, 17, 18):
            self.assertIsNotNone(self.planner.step(CAMERA, road, self.config, [], merged, frame*100_000_000))
        almost = merged + np.array([0., .20, 0.])
        self.assertIsNotNone(self.planner.step(CAMERA, road, self.config, [], almost, 2_050_000_000))
        advanced = merged + np.array([0., .40, 0.])
        self.assertIsNone(self.planner.step(CAMERA, road, self.config, [], advanced, 2_300_000_000))
        self.assertLess(abs(self.planner.take_completion()["red_exit_heading_error_rad"]), np.deg2rad(1.))
