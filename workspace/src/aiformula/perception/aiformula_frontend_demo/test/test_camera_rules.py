import sys
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from aiformula_frontend_demo.common import decode_mask
from aiformula_frontend_demo.oa_stage import OaStage
from aiformula_frontend_demo.rule_masks import CameraRules
from aiformula_frontend_demo.semantic import SemanticStage
from test_single_frame_paint import CALIBRATION, CAMERA, CROSSING, GroundFrame, ground_rect


class CameraRulesTests(unittest.TestCase):
    def observe(self, frame, cone_candidates=False):
        stage = SemanticStage(near=.5, far=11.5, lane_width=1.8, cone_candidates=cone_candidates)
        return stage.step(frame.bgr, 1, "camera", "base_footprint", CALIBRATION)

    def test_calibrated_pavement_stays_connected_to_the_vehicle(self):
        frame = GroundFrame(())
        separate = np.zeros(frame.asphalt.shape, np.uint8)
        cv2.fillPoly(separate, [ground_rect(4., 8., 3., 4.1)], 1)
        frame.bgr[separate != 0] = 72
        sky = np.zeros(frame.asphalt.shape, bool)
        sky[:180] = True
        frame.bgr[sky] = 116

        road, paint, boxes, edge = CameraRules().infer(frame.bgr, CAMERA)
        self.assertGreater(np.count_nonzero(road), 5000)
        self.assertFalse(np.any(road[separate != 0]))
        self.assertFalse(np.any(road[sky]))
        self.assertFalse(np.any(paint))
        self.assertFalse(np.any(edge))
        self.assertEqual(boxes, [])

    def test_empty_view_produces_no_pavement_evidence(self):
        frame = GroundFrame(())
        frame.bgr[:, :] = (32, 115, 38)
        road, paint, boxes, edge = CameraRules().infer(frame.bgr, CAMERA)
        self.assertFalse(np.any(road | paint | edge))
        self.assertEqual(boxes, [])

    def test_road_rules_keep_crosswalk_traversable_without_onnx(self):
        frame = GroundFrame(CROSSING)
        with patch.dict(sys.modules, {"onnxruntime": None}):
            observation = self.observe(frame)
        prediction, result = OaStage(.55, .08, 7.5).step(observation)
        self.assertTrue(prediction["band_checked"])
        self.assertTrue(np.any((result.band != 0) & (decode_mask(observation["crosswalk_png"]) != 0)))
        self.assertFalse(np.any((result.band != 0) & (decode_mask(observation["green_png"]) != 0)))

    def test_real_pair_of_double_white_stays_excluded(self):
        frame = GroundFrame([(1.2, 6.75, .48, .58), (1.2, 6.75, .75, .87)])
        observation = self.observe(frame)
        allowed = decode_mask(observation["drivable_png"]) != 0
        double = decode_mask(observation["double_white_png"]) != 0
        self.assertEqual(observation["double_white_pairs"], 1)
        self.assertTrue(np.any(double))
        self.assertFalse(np.any(allowed & double))

    def test_orange_cone_uses_shared_camera_rule_and_blocks_road(self):
        frame = GroundFrame(())
        contact = np.rint(CAMERA.ground_to_image([[3.5, .1]])[0][0]).astype(int)
        u, v = contact
        cone = np.array([(u, v-25), (u-9, v), (u+9, v)], dtype=np.int32)
        cv2.fillPoly(frame.bgr, [cone], (16, 94, 236))
        observation = self.observe(frame, cone_candidates=True)
        allowed = decode_mask(observation["drivable_png"]) != 0
        obstacles = decode_mask(observation["obstacle_png"]) != 0
        self.assertEqual([box["label"] for box in observation["boxes"]], ["orange_cone_candidate"])
        self.assertTrue(obstacles[v-4, u])
        self.assertFalse(np.any(allowed & obstacles))

    def test_near_striped_cone_measures_wider_black_foot(self):
        frame = GroundFrame(())
        cone = np.zeros(frame.asphalt.shape, np.uint8)
        cv2.fillPoly(cone, [np.array([[324, 170], [337, 170], [375, 273], [296, 273]], np.int32)], 1)
        frame.bgr[cone != 0] = (16, 94, 236)
        for first, last in ((205, 223), (244, 257)):
            stripe = cone[first:last, :] != 0
            frame.bgr[first:last][stripe] = (198, 198, 198)
        foot = np.array([[299, 264], [375, 264], [397, 285], [275, 285]], np.int32)
        foot_mask = np.zeros_like(cone)
        cv2.fillPoly(foot_mask, [foot], 1)
        frame.bgr[(foot_mask != 0) & (cone == 0)] = 20

        road, _, boxes, _ = CameraRules().infer(frame.bgr, CAMERA)
        self.assertGreater(np.count_nonzero(road), 5000)
        self.assertEqual([box["label"] for box in boxes], ["orange_cone_candidate"])
        left, _, right, bottom = boxes[0]["xyxy"]
        self.assertLessEqual(left, 279)
        self.assertGreaterEqual(right, 390)
        self.assertGreaterEqual(bottom, 285)
        observation = self.observe(frame)
        self.assertTrue(decode_mask(observation["obstacle_png"])[284, 280])
        self.assertFalse(decode_mask(observation["drivable_png"])[284, 280])

    def test_near_cone_fallback_ignores_red_lamp_and_untapered_pattern(self):
        frame = GroundFrame(())
        cv2.rectangle(frame.bgr, (470, 100), (494, 170), (25, 25, 25), -1)
        cv2.circle(frame.bgr, (481, 112), 8, (16, 16, 236), -1)
        frame.bgr[179:220, 410:458] = (16, 94, 236)
        frame.bgr[220:231, 410:458] = 215
        frame.bgr[231:269, 410:458] = (16, 94, 236)
        _, _, boxes, _ = CameraRules().infer(frame.bgr, CAMERA)
        self.assertEqual(boxes, [])
