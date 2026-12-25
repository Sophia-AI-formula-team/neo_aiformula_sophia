import unittest

import cv2
import numpy as np

from aiformula_frontend_demo.red_signal import detect_green_signals, detect_red_signals
from aiformula_frontend_demo.semantic import SemanticStage
from test_single_frame_paint import CALIBRATION, CAMERA, GroundFrame


def draw_lamp(frame, forward, lateral, height, housing=True, hue=(0, 0, 255)):
    position = np.array([forward, lateral, height])
    optical = (position-CAMERA.origin) @ CAMERA.rotation
    pixels = optical @ CAMERA.projection[:, :3].T
    u, v = np.rint(pixels[:2]/pixels[2]).astype(int)
    radius = max(2, int(round(.10*CAMERA.projection[1, 1]/optical[2])))
    if housing:
        above, below = (8, 2) if hue == (0, 255, 0) else (2, 8)
        cv2.rectangle(frame, (u-2*radius, v-above*radius), (u+2*radius, v+below*radius), (32, 32, 32), -1)
    cv2.circle(frame, (u, v), radius, hue, -1)


def detect(frame, height=2.58):
    return detect_red_signals(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), CAMERA, height)


class RedSignalTests(unittest.TestCase):
    def setUp(self):
        self.bgr = np.full((CAMERA.height, CAMERA.width, 3), (175, 173, 171), np.uint8)

    def test_lamp_range_uses_known_height_and_preserves_body_lateral_sign(self):
        draw_lamp(self.bgr, 7., -1.4, 2.58)
        draw_lamp(self.bgr, 16., 2.1, 2.58)
        signals = detect(self.bgr)
        self.assertEqual(len(signals), 2)
        self.assertAlmostEqual(signals[0]["forward_m"], 7., delta=.09)
        self.assertAlmostEqual(signals[0]["lateral_m"], -1.4, delta=.06)
        self.assertAlmostEqual(signals[1]["lateral_m"], 2.1, delta=.08)

    def test_red_patches_without_a_signal_head_and_green_lenses_are_ignored(self):
        draw_lamp(self.bgr, 7., -2., 2.58, housing=False)
        draw_lamp(self.bgr, 9., 1.5, 2.58, hue=(0, 255, 0))
        self.assertEqual(detect(self.bgr), [])

    def test_green_lens_projects_to_same_road_position_as_red_lens(self):
        draw_lamp(self.bgr, 7., -1.4, 1.96, hue=(0, 255, 0))
        draw_lamp(self.bgr, 10., 2., 1.96, housing=False, hue=(0, 255, 0))
        hsv = cv2.cvtColor(self.bgr, cv2.COLOR_BGR2HSV)
        signals = detect_green_signals(hsv, CAMERA)
        self.assertEqual(len(signals), 1)
        self.assertEqual(signals[0]["label"], "green_signal")
        self.assertAlmostEqual(signals[0]["forward_m"], 7., delta=.1)
        self.assertAlmostEqual(signals[0]["lateral_m"], -1.4, delta=.06)
        self.assertEqual(detect_green_signals(hsv, CAMERA, 0.), [])

    def test_semantic_publishes_green_without_a_red_observation(self):
        scene = GroundFrame(())
        draw_lamp(scene.bgr, 7., -1.4, 1.96, hue=(0, 255, 0))
        observed = SemanticStage(scene).step(scene.bgr, 1, "camera", "ego", CALIBRATION)
        self.assertEqual(observed["red_signals"], [])
        self.assertEqual(len(observed["green_signals"]), 1)

    def test_cone_tip_is_inconsistent_with_calibrated_lamp_height(self):
        draw_lamp(self.bgr, 2., -.5, .70)
        self.assertEqual(detect(self.bgr), [])

    def test_semantic_publishes_signal_position_and_height_zero_disables_observations(self):
        scene = GroundFrame(())
        draw_lamp(scene.bgr, 7., -1.4, 2.58)
        observed = SemanticStage(scene).step(scene.bgr, 1, "camera", "ego", CALIBRATION)
        disabled = SemanticStage(scene, red_signal_height_m=0.).step(scene.bgr, 1, "camera", "ego", CALIBRATION)
        self.assertEqual(len(observed["red_signals"]), 1)
        self.assertEqual(disabled["red_signals"], [])


if __name__ == "__main__":
    unittest.main()
