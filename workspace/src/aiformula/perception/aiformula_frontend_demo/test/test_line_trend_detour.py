import unittest
from unittest.mock import patch

import cv2
import numpy as np

from aiformula_frontend_demo.band_search import search_band
from aiformula_frontend_demo.common import decode_mask, encode_mask
from aiformula_frontend_demo.oa_stage import OaStage
from aiformula_frontend_demo.semantic import SemanticStage

from test_single_frame_paint import CALIBRATION, CAMERA, GroundFrame, ground_rect


class LineTrendDetourTest(unittest.TestCase):
    def setUp(self):
        scene = GroundFrame(())
        self.observation = SemanticStage(scene, .5, 11.5, 1.8).step(
            scene.bgr, 1_000_000_000, "camera", "base_footprint", CALIBRATION)
        self.stage = OaStage(.55, .08, 7.5, line_trend_weight=.8)
        self.weights = []

    def _observation(self, blocker, ground, observed=True):
        obstacle = np.zeros_like(decode_mask(self.observation["drivable_png"]))
        if observed:
            cv2.fillPoly(obstacle, [ground_rect(*blocker)], 1)
        uv, _ = CAMERA.ground_to_image([ground])
        u, v = uv[0]
        box = dict(label="orange_cone_candidate", score=None, xyxy=[u-4, v-8, u+4, v])
        allowed = decode_mask(self.observation["drivable_png"]) != 0
        return dict(self.observation, obstacle_png=encode_mask(obstacle), boxes=[box],
                    drivable_png=encode_mask(allowed & (obstacle == 0)))

    def _run(self, observation):
        def search_with_capture(*args, **kwargs):
            self.weights.append(kwargs.pop("trend_weight"))
            return search_band(*args, **kwargs)
        with patch("aiformula_frontend_demo.oa_stage.search_band", side_effect=search_with_capture):
            return self.stage.step(observation)[0]

    def test_trend_only_weakens_for_obstacle_in_current_driving_corridor(self):
        cases = (
            ("in corridor", (3.5, 4.0, -.23, .23), (3.8, 0.), True, True),
            ("outside corridor", (3.5, 4.0, 1.65, 2.05), (3.8, 1.85), True, False),
            ("absent from current mask", (3.5, 4.0, -.23, .23), (3.8, 0.), False, False),
        )
        for label, blocker, ground, observed, expected in cases:
            with self.subTest(label=label):
                route = self._run(self._observation(blocker, ground, observed))
                weight = .16 if expected else .8
                self.assertEqual(route["metrics"]["obstacle_ahead"], expected)
                self.assertAlmostEqual(route["metrics"]["line_trend_weight"], weight)
                self.assertAlmostEqual(self.weights[-1], weight)

    def test_confirmed_obstacle_detour_uses_reduced_trend_weight(self):
        x = np.arange(1., 8., .25)
        blocked = self._observation((3.6, 3.85, -2.62, .77), (3.7, -1.35))
        blocked["markings"] = [dict(kind="dashed", painted_samples=16,
                                    curve_m=np.c_[x, np.full_like(x, .72)].tolist())]
        route = self._run(blocked)
        self.assertTrue(route["band_checked"])
        self.assertEqual(route["metrics"]["lane_policy"], "obstacle_detour")
        np.testing.assert_allclose(self.weights, [.8, .16])
        self.assertEqual(route["policy_hits"]["obstacle"], 0)
