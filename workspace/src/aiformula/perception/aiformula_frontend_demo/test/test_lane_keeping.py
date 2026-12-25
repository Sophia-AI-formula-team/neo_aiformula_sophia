import unittest

import cv2
import numpy as np

from aiformula_frontend_demo.common import decode_mask, encode_mask
from aiformula_frontend_demo.markings import Marking
from aiformula_frontend_demo.oa_stage import OaStage
from aiformula_frontend_demo.semantic import SemanticStage

from test_single_frame_paint import CALIBRATION, CAMERA, GroundFrame, ground_rect


class LaneKeepingTest(unittest.TestCase):
    def setUp(self):
        scene = GroundFrame([(1.05, 7.9, .65, .78)])
        self.observation = SemanticStage(scene, .5, 11.5, 1.8).step(
            scene.bgr, 1_000_000_000, "camera", "base_footprint", CALIBRATION)
        x = np.arange(1., 8., .25)
        self.observation["markings"] = [dict(
            kind="solid", painted_samples=20, curve_m=np.c_[x, np.full_like(x, .72)].tolist())]
        self.observation["solid_png"] = encode_mask(scene.paint)
        self.stage = OaStage(.55, .08, 7.5, solid_crossing_weight=1.25, lane_keep_s=.85)

    def test_solid_side_is_held_only_for_short_pose_aligned_gaps(self):
        first, _ = self.stage.step(self.observation, (0., 0., 0.))
        self.assertTrue(first["band_checked"])
        self.assertEqual(first["metrics"]["lane_policy"], "stay")
        self.assertEqual(first["metrics"]["lane_reference_kinds"], ["solid"])
        self.assertEqual(first["metrics"]["solid_cost"], 0.)

        missed = dict(self.observation, stamp_ns=1_300_000_000, markings=[])
        held, _ = self.stage.step(missed, (.3, .02, .02))
        self.assertTrue(held["band_checked"])
        self.assertEqual(held["metrics"]["lane_guides_held"], 1)
        self.assertEqual(held["metrics"]["lane_policy"], "stay")

        expired, _ = self.stage.step(dict(missed, stamp_ns=1_900_000_000), (.7, .04, .04))
        self.assertEqual(expired["metrics"]["lane_guides_held"], 0)
        self.assertEqual(expired["metrics"]["lane_policy"], "unobserved")

    def test_continuous_unclassified_paint_guides_without_becoming_a_solid(self):
        x = np.arange(1., 6., .25)
        near = np.arange(13)
        track = Marking("unknown", near, np.full(len(near), .72), np.ones(len(near), bool), 1)
        guide = track.detail(x)
        self.assertEqual(guide["kind"], "unknown")
        self.assertGreater(len(guide["curve_m"]), 8)
        stage = OaStage(.55, .08, 7.5, solid_crossing_weight=1.25, lane_keep_s=.85)
        route, _ = stage.step(dict(self.observation, markings=[guide]), (0., 0., 0.))
        self.assertTrue(route["band_checked"])
        self.assertEqual(route["metrics"]["lane_reference_kinds"], ["unknown"])
        track.present[1::2] = False
        self.assertNotIn("curve_m", track.detail(x))

    def test_obstacle_detour_can_cross_single_solid_but_never_the_obstacle(self):
        allowed = decode_mask(self.observation["drivable_png"]) != 0
        blocker = np.zeros(allowed.shape, np.uint8)
        cv2.fillPoly(blocker, [ground_rect(3.6, 3.85, -2.62, .77)], 1)
        pixel, _ = CAMERA.ground_to_image([[3.6, -.3]])
        u, v = pixel[0]
        obstacle = dict(label="orange_cone_candidate", score=None, xyxy=[u-15, v-20, u+15, v])
        blocked = dict(self.observation, boxes=[obstacle], obstacle_png=encode_mask(blocker),
                       drivable_png=encode_mask(allowed & (blocker == 0)))
        around, checked = self.stage.step(blocked, (0., 0., 0.))
        self.assertTrue(around["band_checked"])
        self.assertEqual(around["metrics"]["lane_policy"], "obstacle_detour")
        self.assertGreater(around["metrics"]["solid_cost"], 0.)
        self.assertGreater(around["crossable_solid_overlap_px"], 0)
        self.assertFalse(np.any((checked.band != 0) & (blocker != 0)))
