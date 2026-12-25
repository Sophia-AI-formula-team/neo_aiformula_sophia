import unittest

import cv2
import numpy as np

from aiformula_frontend_demo.band_search import _heading_reference, search_band
from aiformula_frontend_demo.common import decode_mask, encode_mask
from aiformula_frontend_demo.oa_stage import OaStage, preferred_lane
from aiformula_frontend_demo.semantic import (
    SemanticStage,
    recover_clipped_crosswalk,
    recover_clipped_paint,
    recover_clipped_transverse,
    recover_near_seam_asphalt,
    recover_surface_seams,
)
from aiformula_frontend_demo.surface_markings import surface_markings
from optimization_oa.geometry import GroundCamera


PITCH = np.deg2rad(1.)
CALIBRATION = dict(
    width=640, height=360, roi_top_ratio=.5, origin=[.055, .060, .55],
    projection=[[245.86, 0., 328.66, 0.], [0., 245.86, 189.01, 0.], [0., 0., 1., 0.]],
    rotation=[[0., np.sin(PITCH), np.cos(PITCH)], [-1., 0., 0.],
              [0., -np.cos(PITCH), np.sin(PITCH)]],
)
CAMERA = GroundCamera(**CALIBRATION)
CROSSING = [(2.55, 2.72, -1.9, 1.9)] + [
    (4.2, 5.9, y-.105, y+.105) for y in np.linspace(-1.25, 1.25, 6)
]


def ground_rect(x0, x1, y0, y1):
    uv, _ = CAMERA.ground_to_image([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    return np.rint(uv).astype(np.int32)


class GroundFrame:
    def __init__(self, strokes, lane_mask=True, boxes=()):
        self.asphalt = np.zeros((CAMERA.height, CAMERA.width), np.uint8)
        self.paint = np.zeros_like(self.asphalt)
        cv2.fillPoly(self.asphalt, [ground_rect(.4, 16., -2.6, 2.6)], 1)
        for stroke in strokes:
            cv2.fillPoly(self.paint, [ground_rect(*stroke)], 1)
        self.bgr = np.full((*self.asphalt.shape, 3), (32, 115, 38), np.uint8)
        self.bgr[self.asphalt != 0] = 72
        self.bgr[self.paint != 0] = 234
        self.boxes = boxes
        self.lane_mask = lane_mask

    def infer(self, image, camera):
        road = self.asphalt & ~self.paint if self.lane_mask else self.asphalt
        marking = self.paint if self.lane_mask else np.zeros_like(self.paint)
        return road, marking, list(self.boxes), np.zeros_like(road)


class SingleFramePaintTest(unittest.TestCase):
    def plan(self, scene):
        scene_observation = SemanticStage(scene, .5, 11.5, 1.8).step(
            scene.bgr, 1, "camera", "base_footprint", CALIBRATION)
        prediction, result = OaStage(.55, .08, 7.5).step(scene_observation)
        return scene_observation, prediction, result.band != 0

    def test_oblique_stroke_clipped_at_bottom_uses_local_asphalt_flanks(self):
        shape = (CAMERA.height, CAMERA.width)
        stroke = np.zeros(shape, np.uint8)
        cv2.line(stroke, (130, 365), (689, 311), 1, 10)
        paint = stroke != 0
        floor = (np.arange(CAMERA.height)[:, None] >= 250) & ~paint
        hsv = np.full((*shape, 3), (90, 15, 105), np.uint8)
        hsv[paint] = (85, 8, 194)
        recovered = recover_clipped_paint(hsv, floor, floor, np.zeros(shape, bool), CAMERA)
        self.assertGreater(np.count_nonzero(recovered[-1]), 75)
        self.assertFalse(np.any(recovered & ~paint))

        barrier = np.zeros(shape, bool)
        barrier[-34:, 80:220] = True
        blocked = recover_clipped_paint(hsv, floor, floor, barrier, CAMERA)
        self.assertFalse(np.any(barrier & blocked))

    def test_crosswalk_and_transverse_keep_through_path(self):
        observation, prediction, band = self.plan(GroundFrame(CROSSING))
        markings = {mark["kind"]: mark for mark in observation["markings"]}
        self.assertEqual(markings["crosswalk"]["stripes"], 6)
        self.assertEqual(len(markings["transverse"]["points_m"]), 2)
        self.assertEqual(observation["double_white_pairs"], 0)
        self.assertEqual(prediction["status"], "full_band")
        for kind in ("transverse", "crosswalk"):
            self.assertTrue(np.any(band & (decode_mask(observation[f"{kind}_png"]) != 0)))

    def test_red_crossing_is_invariant_to_white_marking_references(self):
        thin = (2.9, 13.2, 2.10, 2.24)
        broad = (3.1, 10.8, 1.29, 1.66)
        observation, _, _ = self.plan(GroundFrame(CROSSING+[thin, broad]))
        marks = observation["markings"]
        guides = [mark for mark in marks if mark.get("narrow_white_samples", 0) >= 5]
        self.assertEqual(len(guides), 1)
        self.assertEqual(guides[0]["kind"], "solid")
        self.assertLessEqual(guides[0]["width_m"], .24)
        self.assertGreater(np.median(np.asarray(guides[0]["curve_m"])[:, 1]), 2.)
        self.assertIn("crosswalk", {mark["kind"] for mark in marks})
        self.assertIn("transverse", {mark["kind"] for mark in marks})

        results = []
        for markings in (marks, []):
            planner = OaStage(.55, .08, 11.5, red_detour_enabled=True, red_detour_trigger_m=11.5)
            for frame in (1, 2, 3):
                local = dict(observation, stamp_ns=frame*100_000_000, markings=markings,
                             red_signals=[{"forward_m": 10., "lateral_m": -.6}])
                status, plan = planner.step(local, (0., 0., 0.))
            self.assertTrue(status["band_checked"])
            self.assertFalse(np.any((plan.band != 0) & ~plan.allowed))
            results.append((status["path"], status["metrics"]["score"]))
        self.assertEqual(*results)

    def test_reused_path_is_rechecked_and_new_obstacle_forces_search(self):
        scene = GroundFrame(())
        observation, _, _ = self.plan(scene)
        planner = OaStage(.55, .08, 7.5, curvature_rate_weight=.09, switch_cost=.28)
        first, _ = planner.step(dict(observation, stamp_ns=1_000_000_000), (0., 0., 0.))
        self.assertTrue(first["band_checked"])
        second, retained = planner.step(dict(observation, stamp_ns=1_200_000_000), (.15, 0., 0.))
        self.assertTrue(second["band_checked"])
        self.assertEqual(second["metrics"]["path_update"], "reuse")
        self.assertFalse(second["metrics"]["searched"])

        allowed = decode_mask(observation["drivable_png"]) != 0
        blocker = np.zeros(allowed.shape, np.uint8)
        cv2.fillPoly(blocker, [ground_rect(4.1, 4.55, -.48, .48)], 1)
        self.assertTrue(np.any((retained.band != 0) & (blocker != 0)))
        blocked = dict(observation, stamp_ns=1_400_000_000, obstacle_png=encode_mask(blocker),
                       drivable_png=encode_mask(allowed & (blocker == 0)))
        third, replanned = planner.step(blocked, (.30, 0., 0.))
        self.assertTrue(third["metrics"]["searched"])
        self.assertTrue(third["band_checked"])
        self.assertNotEqual(third["metrics"]["path_update"], "reuse")
        self.assertFalse(np.any((replanned.band != 0) & (blocker != 0)))
        self.assertEqual(third["policy_hits"]["obstacle"], 0)

    def test_short_verified_prefix_can_be_compared_when_extending_the_tail(self):
        mask = GroundFrame(()).asphalt != 0
        x = np.arange(.65, 3.8, .04)
        old = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
        config = OaStage(.55, .08, 7.5).config
        route = search_band(CAMERA, mask, config, previous=old, switch_cost=.28)
        self.assertEqual(route.reason, "full_band")
        self.assertTrue(route.metrics["near_prefix_verified"])
        self.assertIsNotNone(route.metrics["overlap_rms_m"])

    def test_heading_prefers_agreeing_markings_and_ignores_conflicts(self):
        x = np.arange(1., 7., .25)
        target, confidence = _heading_reference(x, ((x, .3*x+.10), (x, .3*x-.40)), None)
        np.testing.assert_allclose(target[5:15], np.arctan(.3))
        self.assertTrue(np.all(confidence[5:15] > .4))
        _, confidence = _heading_reference(x, ((x, .6*(x-4.)), (x, -.6*(x-4.))), None)
        self.assertTrue(np.all(confidence[5:15] == 0.))

    def test_narrow_asphalt_seam_leaves_hard_restrictions_and_wide_holes(self):
        scene = GroundFrame(())
        asphalt = scene.asphalt != 0
        asphalt[310:330, 349:351] = False
        asphalt[310:330, 375:390] = False
        protected = np.zeros_like(asphalt)
        protected[320:326, 349:351] = True
        hsv = cv2.cvtColor(scene.bgr, cv2.COLOR_BGR2HSV)
        patch = recover_surface_seams(asphalt, hsv, protected, CAMERA)
        self.assertTrue(patch[316, 349])
        self.assertFalse(np.any(patch & protected))
        self.assertFalse(np.any(patch[310:330, 376:389]))

    def test_clipped_transverse_paint_requires_pavement_on_both_sides(self):
        scene = GroundFrame(((1.04, 1.18, -1.5, 1.5),))
        asphalt = (scene.asphalt != 0) & (scene.paint == 0)
        hsv = cv2.cvtColor(scene.bgr, cv2.COLOR_BGR2HSV)
        protected = np.zeros_like(asphalt)
        protected[:, 200:214] = True
        result = recover_clipped_transverse(hsv, asphalt, protected, CAMERA)
        self.assertTrue(np.any(result))
        self.assertFalse(np.any(result & protected))
        self.assertFalse(np.any(result & (scene.paint == 0)))

    def test_bottom_crop_recovers_a_broad_horizontal_mark_over_asphalt(self):
        scene = GroundFrame(((.68, .96, -1.05, 1.05),))
        asphalt = (scene.asphalt != 0) & (scene.paint == 0)
        protected = np.zeros_like(asphalt)
        protected[:, 414:428] = True
        hsv = cv2.cvtColor(scene.bgr, cv2.COLOR_BGR2HSV)
        result = recover_clipped_transverse(hsv, asphalt, protected, CAMERA)
        self.assertTrue(result[-1, 328])
        self.assertFalse(np.any(result & protected))
        self.assertFalse(np.any(result & (scene.paint == 0)))
        observation, prediction, _ = self.plan(scene)
        self.assertTrue(decode_mask(observation["drivable_png"])[-1, 328])
        self.assertTrue(prediction["band_checked"])

    def test_reaches_a_bend_from_the_near_tracking_window(self):
        config = OaStage(.55, .08).config
        x = np.arange(.62, 15., .05)
        for sign in (-1, 1):
            with self.subTest(turn=sign):
                center = sign*2.1*np.clip((x-3.5)/4., 0., 1.)**1.25
                outline = np.vstack((np.c_[x, center+1.4], np.c_[x, center-1.4][::-1]))
                uv, _ = CAMERA.ground_to_image(outline)
                mask = np.zeros((CAMERA.height, CAMERA.width), np.uint8)
                cv2.fillPoly(mask, [np.rint(uv).astype(np.int32)], 1)
                result = search_band(CAMERA, mask != 0, config)
                self.assertEqual(result.reason, "full_band")
                self.assertGreater(sign*np.interp(1.5, result.path[:, 0], result.path[:, 1]), .035)
                self.assertFalse(np.any((result.band != 0) & (mask == 0)))

    def test_crosswalk_strip_keeps_visible_paint_at_the_camera_crop(self):
        strokes = [(.76, 3.70, y-.22, y+.22) for y in (-1.55, -.65, .25, 1.15, 2.05)]
        scene = GroundFrame(strokes)
        road = scene.asphalt & ~scene.paint
        # The classifier can find the pattern while one local flank is missing.
        cv2.fillPoly(road, [ground_rect(.77, 1.20, .52, .92)], 0)
        uv, _ = CAMERA.ground_to_image([[.91, .25]])
        u, v = np.rint(uv[0]).astype(int)
        protected = np.zeros_like(road)
        protected[v-4:v-1, u-3:u+3] = 1
        masks, markings = surface_markings(scene.bgr, road, protected, CAMERA)
        self.assertEqual(next(mark["stripes"] for mark in markings if mark["kind"] == "crosswalk"), 5)
        self.assertTrue(masks["crosswalk"][v, u])
        self.assertFalse(np.any(masks["crosswalk"] & protected))

    def test_short_cropped_zebra_bars_still_form_a_crosswalk(self):
        strokes = [(.76, 1.50, y-.22, y+.22) for y in (-1.55, -.65, .25, 1.15, 2.05)]
        observation, prediction, band = self.plan(GroundFrame(strokes))
        crosswalk = decode_mask(observation["crosswalk_png"]) != 0
        self.assertTrue(any(mark["kind"] == "crosswalk" for mark in observation["markings"]))
        self.assertEqual(prediction["status"], "full_band")
        self.assertTrue(np.any(crosswalk & band))
        self.assertEqual(prediction["metrics"]["line_clearance_cost"], 0.)

    def test_two_cropped_zebra_bars_are_neutral_pavement(self):
        scene = GroundFrame([(.76, 1.25, y-.18, y+.18) for y in (-.62, .24)])
        observation, prediction, band = self.plan(scene)
        crossing = decode_mask(observation["crosswalk_png"]) != 0
        self.assertTrue(np.any(crossing))
        self.assertTrue(np.all(scene.paint[crossing]))
        self.assertTrue(np.all(decode_mask(observation["drivable_png"])[crossing]))
        self.assertTrue(np.any(band & crossing))
        self.assertEqual(prediction["status"], "full_band")
        self.assertEqual(prediction["metrics"]["line_clearance_cost"], 0.)
        for kind in ("solid", "dashed", "unknown", "double_white"):
            self.assertFalse(np.any(crossing & (decode_mask(observation[f"{kind}_png"]) != 0)))
        self.assertFalse(any(mark["kind"] in ("solid", "dashed", "unknown") for mark in observation["markings"]))

    def test_side_cropped_zebra_bar_corroborates_center_without_opening_unsupported_edge(self):
        scene = GroundFrame(())
        bars = [np.array([[250, 352], [378, 352], [382, 366], [244, 366]], np.int32),
                np.array([[516, 352], [632, 352], [646, 366], [524, 366]], np.int32)]
        cv2.fillPoly(scene.paint, bars, 1)
        scene.bgr[scene.paint != 0] = 234
        hsv = cv2.cvtColor(scene.bgr, cv2.COLOR_BGR2HSV)
        asphalt = (scene.asphalt != 0) & (scene.paint == 0)
        protected = np.zeros_like(asphalt)
        protected[355, 328:332] = True
        recovered = recover_clipped_crosswalk(hsv, asphalt, protected, CAMERA)
        self.assertTrue(recovered[-1, 329])
        self.assertFalse(recovered[-1, 580])
        self.assertFalse(np.any(recovered & protected))

    def test_oblique_bottom_cropped_crosswalk_reopens_only_pavement_supported_bars(self):
        scene = GroundFrame(())
        heading = np.deg2rad(-24.)
        along = np.array([np.cos(heading), np.sin(heading)])
        across = np.array([-along[1], along[0]])
        bars = []
        for offset in (-.33, .59):
            corners = np.array([a*along + b*across for a, b in
                                ((.50, offset-.228), (1.53, offset-.228),
                                 (1.53, offset+.228), (.50, offset+.228))])
            uv, _ = CAMERA.ground_to_image(corners)
            bars.append(np.rint(uv).astype(np.int32))
        cv2.fillPoly(scene.paint, bars, 1)
        scene.bgr[scene.paint != 0] = 234
        hsv = cv2.cvtColor(scene.bgr, cv2.COLOR_BGR2HSV)
        asphalt = (scene.asphalt != 0) & (scene.paint == 0)
        protected = np.zeros_like(asphalt)
        protected[350:356, 279:285] = True
        recovered = recover_clipped_crosswalk(hsv, asphalt, protected, CAMERA)
        self.assertGreater(np.count_nonzero(recovered[-1]), 100)
        self.assertTrue(np.all(scene.paint[recovered]))
        self.assertFalse(np.any(recovered & protected))
        cv2.fillPoly(scene.bgr, bars[-1:], (70, 70, 70))
        hsv = cv2.cvtColor(scene.bgr, cv2.COLOR_BGR2HSV)
        self.assertFalse(np.any(recover_clipped_crosswalk(hsv, asphalt, protected, CAMERA)))

    def test_side_crop_confirms_a_second_stripe_cut_off_at_the_bottom(self):
        scene = GroundFrame(())
        direction = np.array([.922, -.387])
        normal = np.array([.387, .922])
        bars = []
        for offset, tip in ((.78, .90), (1.7, 1.015)):
            corners = [x*direction+y*normal for x, y in
                       ((.43, offset-.225), (tip, offset-.225),
                        (tip, offset+.225), (.43, offset+.225))]
            uv, _ = CAMERA.ground_to_image(corners)
            bars.append(np.rint(uv).astype(np.int32))
        cv2.fillPoly(scene.paint, bars, 1)
        scene.bgr[scene.paint != 0] = 226
        hsv = cv2.cvtColor(scene.bgr, cv2.COLOR_BGR2HSV)
        asphalt = (scene.asphalt != 0) & (scene.paint == 0)
        _, labels = cv2.connectedComponents(scene.paint)
        side = labels == 1
        bottom = labels == 2
        self.assertTrue(side[:, 0].any() and not side[-1].any())
        self.assertTrue(bottom[-1].any() and not bottom[:, 0].any())
        recovered = recover_clipped_crosswalk(hsv, asphalt, np.zeros_like(asphalt), CAMERA)
        self.assertTrue(recovered[-1, bottom[-1]].all())
        self.assertFalse(recovered[:, 0].any())
        self.assertTrue(np.all(scene.paint[recovered]))

    def test_two_oblique_stripes_with_visible_ends_form_a_crosswalk(self):
        scene = GroundFrame(())
        heading = np.deg2rad(-53.)
        along = np.array([np.cos(heading), np.sin(heading)])
        across = np.array([-along[1], along[0]])
        polygons = []
        for offset in (-.45, .45):
            corners = np.array([np.array([3.3, -1.])+a*along+b*across for a, b in
                                ((-1.3, offset-.22), (1.3, offset-.22),
                                 (1.3, offset+.22), (-1.3, offset+.22))])
            uv, _ = CAMERA.ground_to_image(corners)
            polygons.append(np.rint(uv).astype(np.int32))
        cv2.fillPoly(scene.paint, polygons, 1)
        scene.bgr[scene.paint != 0] = 226
        observation, _, _ = self.plan(scene)
        crossing = decode_mask(observation["crosswalk_png"]) != 0
        self.assertGreater(np.count_nonzero(crossing & (scene.paint != 0)), 500)
        self.assertTrue(np.all(decode_mask(observation["drivable_png"])[crossing]))
        self.assertTrue(any(mark["kind"] == "crosswalk" and mark["stripes"] == 2
                            for mark in observation["markings"]))
        for kind in ("solid", "dashed", "unknown", "double_white"):
            self.assertFalse(np.any(crossing & (decode_mask(observation[f"{kind}_png"]) != 0)))

    def test_pair_of_solid_lines_at_crop_stays_hard(self):
        scene = GroundFrame([(.65, 6.75, -.23, -.12), (.65, 6.75, .12, .23)])
        observation, _, band = self.plan(scene)
        crossing = decode_mask(observation["crosswalk_png"]) != 0
        hard = decode_mask(observation["double_white_png"]) != 0
        self.assertFalse(np.any(crossing))
        self.assertEqual(observation["double_white_pairs"], 1)
        self.assertTrue(np.any(hard))
        self.assertFalse(np.any(band & hard))
        self.assertFalse(np.any((decode_mask(observation["drivable_png"]) != 0) & hard))

    def test_near_seam_connects_matched_asphalt_around_hard_and_wide_gaps(self):
        scene = GroundFrame(())
        scene.bgr[310:315] = 20
        scene.bgr[328:348, 465:600] = 20
        road = scene.asphalt != 0
        road[310:] = False
        protected = np.zeros_like(road)
        protected[328:340, 320:350] = True
        hsv = cv2.cvtColor(scene.bgr, cv2.COLOR_BGR2HSV)
        repaired = recover_near_seam_asphalt(scene.bgr, hsv, road, protected, CAMERA)
        self.assertTrue(repaired[312, 350])
        self.assertTrue(repaired[358, 355])
        self.assertFalse(repaired[335, 500])
        self.assertFalse(np.any(repaired & protected))

    def test_keeps_space_from_both_types_of_longitudinal_paint(self):
        for kind, ranges in (("solid", [(1.05, 7.2)]), ("dashed", [(1.05, 3.35), (4.7, 7.45)])):
            with self.subTest(marking=kind):
                scene = GroundFrame([(a, b, .49, .65) for a, b in ranges])
                observation, _, _ = self.plan(scene)
                self.assertTrue(any(mark["kind"] == kind for mark in observation["markings"]))
                _, baseline = OaStage(.55, .08, 7.5, line_clearance_m=0.).step(observation)
                status, result = OaStage(.55, .08, 7.5, line_clearance_m=.25).step(observation)
                self.assertEqual(status["status"], "full_band")
                before = np.interp(2.5, baseline.path[:, 0], baseline.path[:, 1])
                after = np.interp(2.5, result.path[:, 0], result.path[:, 1])
                self.assertLess(after, before-.07)

    def test_joined_transverse_paint_retains_the_through_band(self):
        scene = GroundFrame([(2.65, 2.82, -2.3, 2.3), (2.65, 8., .05, .19)])
        observation, prediction, band = self.plan(scene)
        self.assertEqual(prediction["status"], "full_band")
        self.assertTrue(np.any(band & (decode_mask(observation["transverse_png"]) != 0)))

    def test_recovers_connected_pavement_when_near_segmentation_disappears(self):
        scene = GroundFrame([(.77, 2.1, -.17, -.02)], lane_mask=False)
        scene.asphalt[-108:, :] = 0
        observation, prediction, _ = self.plan(scene)
        self.assertEqual(prediction["status"], "full_band")
        self.assertGreater(decode_mask(observation["drivable_png"])[354, 350], 0)

    def test_dashed_divider_keeps_lane_until_an_obstacle_justifies_crossing(self):
        scene = GroundFrame([(1.1, 3.55, .58, .72), (4.6, 7.9, .58, .72)])
        observation, _, _ = self.plan(scene)
        planner = OaStage(.55, .08, 7.5)
        guide = next(mark for mark in observation["markings"] if mark["kind"] == "dashed")
        self.assertGreater(len(guide["curve_m"]), guide["painted_samples"])
        x = np.arange(1., 8., .25)
        observation["markings"] = [dict(kind="dashed", painted_samples=16,
                                         curve_m=np.c_[x, np.full_like(x, .72)].tolist())]
        lane = preferred_lane(CAMERA, observation["markings"], 0., planner.config)
        allowed = decode_mask(observation["drivable_png"]) != 0
        blocker = np.zeros(allowed.shape, np.uint8)
        cv2.fillPoly(blocker, [ground_rect(3.6, 3.85, -2.62, .77)], 1)
        observation["obstacle_png"] = encode_mask(blocker)
        observation["drivable_png"] = encode_mask(allowed & (blocker == 0))
        observation["boxes"] = []
        near, kept = planner.step(observation)
        self.assertEqual(near["metrics"]["lane_policy"], "stay")
        self.assertEqual(near["status"], "limited_band")
        self.assertFalse(np.any((kept.band != 0) & ~lane))

        pixel, _ = CAMERA.ground_to_image([[3.6, -.3]])
        u, v = pixel[0]
        observation["boxes"] = [dict(label="orange_cone_candidate", score=None,
                                     xyxy=[u-15, v-20, u+15, v])]
        around, crossed = planner.step(observation)
        self.assertEqual(around["metrics"]["lane_policy"], "obstacle_detour")
        self.assertGreaterEqual(around["metrics"]["verified_end_m"], 4.5)
        self.assertTrue(np.any((crossed.band != 0) & ~lane))
        self.assertFalse(np.any((crossed.band != 0) & (blocker != 0)))

    def test_near_paint_with_missing_lane_segmentation(self):
        scene = GroundFrame([(.78, 1.38, .23, .39)], lane_mask=False)
        mixed = (cv2.dilate(scene.paint, np.ones((3, 3), np.uint8)) != 0) & (scene.paint == 0)
        scene.bgr[mixed & (scene.asphalt != 0)] = 159
        observation, prediction, band = self.plan(scene)
        self.assertEqual(prediction["status"], "full_band")
        self.assertFalse(np.any(decode_mask(observation["solid_png"])))
        unknown = decode_mask(observation["unknown_png"]) != 0
        self.assertTrue(np.any(band & unknown & mixed))

    def test_dashed_with_two_visible_paint_runs(self):
        observation, prediction, _ = self.plan(
            GroundFrame([(1.1, 3.75, .52, .66), (4.65, 7.7, .52, .66)]))
        self.assertEqual(prediction["status"], "full_band")
        self.assertIn("dashed", {mark["kind"] for mark in observation["markings"]})
        self.assertFalse(np.any(decode_mask(observation["solid_png"])))

    def test_dim_painted_runs_with_missing_model_lane_mask(self):
        scene = GroundFrame([(1.1, 2.95, .52, .66), (4.05, 6.4, .52, .66)], lane_mask=False)
        scene.bgr[scene.paint != 0] = 107
        observation, _, _ = self.plan(scene)
        dashed = decode_mask(observation["dashed_png"]) != 0
        self.assertIn("dashed", {mark["kind"] for mark in observation["markings"]})
        gap = np.zeros_like(scene.paint)
        cv2.fillPoly(gap, [ground_rect(3.25, 3.72, .52, .66)], 1)
        self.assertFalse(np.any(dashed & (gap != 0)))

    def test_single_lines_are_marked_and_crossable(self):
        cases = {
            "solid": [(1.25, 7.9, .17, .29)],
            "dashed": [(1.25, 3.55, .17, .29), (4.60, 7.9, .17, .29)],
        }
        for kind, strokes in cases.items():
            with self.subTest(kind=kind):
                observation, prediction, band = self.plan(GroundFrame(strokes))
                mask = "unknown_png" if kind == "solid" else "dashed_png"
                marked = decode_mask(observation[mask]) != 0
                self.assertIn(kind, {mark["kind"] for mark in observation["markings"]})
                self.assertEqual(prediction["status"], "full_band")
                self.assertTrue(np.any(marked & band))
                self.assertTrue(np.any(marked & (decode_mask(observation["drivable_png"]) != 0)))
                self.assertEqual(prediction["metrics"]["solid_cost"], 0.)

    def test_recovers_visible_asphalt_at_the_bottom_edge(self):
        scene = GroundFrame([])
        # Simulate a network which drops the nearest dark road.
        scene.asphalt[-22:, :] = 0
        scene.bgr[352, 329] = (167, 189, 197)
        observation, prediction, band = self.plan(scene)
        self.assertGreater(observation["edge_repaired_px"], 0)
        self.assertGreater(decode_mask(observation["drivable_png"])[352, 329], 0)
        self.assertEqual(prediction["status"], "full_band")
        self.assertTrue(np.any(band[-22:, :]))

    def test_clipped_white_mark_uses_visible_asphalt_and_preserves_obstacle(self):
        strokes = [(.78, .995, -1.3, .15)]
        clear, route, band = self.plan(GroundFrame(strokes, lane_mask=False))
        self.assertEqual(route["status"], "full_band")
        paint = decode_mask(clear["transverse_png"]) != 0
        self.assertFalse(np.any(paint & (decode_mask(clear["unknown_png"]) != 0)))
        self.assertTrue(np.any(band & paint))

        box = dict(xyxy=[259, 333, 330, 359], label="vehicle", score=.99)
        blocked, route, band = self.plan(GroundFrame(strokes, lane_mask=False, boxes=[box]))
        obstacle = decode_mask(blocked["obstacle_png"]) != 0
        self.assertFalse(np.any(obstacle & (decode_mask(blocked["drivable_png"]) != 0)))
        self.assertFalse(route["band_checked"])

    def test_does_not_recover_green_at_the_bottom_edge(self):
        scene = GroundFrame([])
        scene.asphalt[-22:, :] = 0
        scene.bgr[-22:, :] = (84, 102, 90)
        observation, prediction, _ = self.plan(scene)
        self.assertFalse(prediction["band_checked"])
        self.assertFalse(np.any((decode_mask(observation["green_png"]) != 0)
                                & (decode_mask(observation["drivable_png"]) != 0)))

    def test_green_veto_overrides_neural_road_support(self):
        scene = GroundFrame([])
        green = np.zeros_like(scene.asphalt)
        cv2.fillPoly(green, [ground_rect(3.1, 5.5, -2.0, 2.0)], 1)
        scene.bgr[green != 0] = (84, 102, 90)
        observation, _, band = self.plan(scene)
        allowed = decode_mask(observation["drivable_png"]) != 0
        green_mask = decode_mask(observation["green_png"]) != 0
        self.assertTrue(np.all(green_mask[green != 0]))
        self.assertFalse(np.any((allowed | band) & green_mask))
        self.assertTrue(np.any(band))

    def test_double_white_is_hard(self):
        observation, _, band = self.plan(
            GroundFrame([(1.2, 6.75, -.23, -.12), (1.2, 6.75, .12, .23)]))
        self.assertEqual(observation["double_white_pairs"], 1)
        self.assertFalse(np.any(band & (decode_mask(observation["double_white_png"]) != 0)))

    def test_obstacle_has_priority_over_paint(self):
        obstacle = dict(xyxy=[276, 213, 367, 290], label="vehicle", score=.99)
        observation, _, band = self.plan(GroundFrame(CROSSING, boxes=[obstacle]))
        obstacle_mask = decode_mask(observation["obstacle_png"]) != 0
        self.assertFalse(np.any(band & obstacle_mask))
        self.assertFalse(np.any((decode_mask(observation["drivable_png"]) != 0) & obstacle_mask))


if __name__ == "__main__":
    unittest.main()
