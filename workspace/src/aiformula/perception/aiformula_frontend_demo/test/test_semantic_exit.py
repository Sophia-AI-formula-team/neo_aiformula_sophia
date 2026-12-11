import json
import unittest

import cv2
import numpy as np

from aiformula_frontend_demo.semantic_exit import semantic_branch_evidence
from test_single_frame_paint import CAMERA, ground_rect


def surface(*rectangles):
    mask = np.zeros((CAMERA.height, CAMERA.width), np.uint8)
    for rectangle in rectangles:
        cv2.fillPoly(mask, [ground_rect(*rectangle)], 1)
    return mask != 0


class SemanticExitTest(unittest.TestCase):
    def cue(self, road, green=None, endpoint=(2., 0.), interior_side=1):
        result = semantic_branch_evidence(CAMERA, road, green, endpoint, 0., interior_side, .355)
        json.dumps(result, allow_nan=False)
        return result

    def test_long_outer_verge_ranks_above_visible_green_on_wrong_side(self):
        road = surface((.4, 14., -1., 3.))
        green = surface((.4, 14., -4., -1.01))
        outer = self.cue(road, green)
        inner = self.cue(road, green, interior_side=-1)
        self.assertGreater(outer["outer_green_run_m"], 4.)
        self.assertLess(abs(outer["outer_green_slope"]), .10)
        self.assertGreater(inner["inner_only_green_m"], 1.)
        self.assertGreater(outer["score"], inner["score"]+.30)

    def test_known_width_blocker_ends_the_run_even_with_more_pavement_beyond(self):
        road = surface((.4, 3., -2., 2.), (3.5, 14., -2., 2.))
        result = self.cue(road)
        self.assertEqual(result["road_end"], "blocked")
        self.assertGreater(result["road_run_m"], .5)
        self.assertLess(result["road_run_m"], 1.5)
        self.assertLess(result["score"], 0.)

    def test_cropped_near_strip_is_unknown_even_if_farther_pavement_is_visible(self):
        road = surface((.4, 14., -7., 7.))
        result = self.cue(road, endpoint=(1., 4.))
        self.assertEqual(result["road_end"], "crop")
        self.assertEqual(result["road_run_m"], 0.)
        self.assertEqual(result["score"], 0.)

    def test_inward_curl_reduces_otherwise_visible_outside_edge_evidence(self):
        straight = self.cue(surface((.4, 14., -1., 3.)), surface((.4, 14., -4., -1.01)))
        uv, _ = CAMERA.ground_to_image([[.4, -4.], [14., -4.], [14., -.39],
                                         [6.9, -.49], [.4, -1.85]])
        green = np.zeros((CAMERA.height, CAMERA.width), np.uint8)
        cv2.fillPoly(green, [np.rint(uv).astype(np.int32)], 1)
        green = green != 0
        curling = self.cue(surface((.4, 14., -4., 3.)) & ~green, green)
        self.assertEqual(curling["road_end"], "horizon")
        self.assertLess(curling["outer_green_slope"], -.15)
        self.assertLess(curling["score"], straight["score"])

    def test_visible_break_in_verge_is_distinguished_from_crop(self):
        road = surface((.4, 14., -1., 3.))
        green = surface((.4, 3.5, -4., -1.01), (4.3, 14., -4., -1.01))
        result = self.cue(road, green)
        self.assertGreater(result["outer_visible_gap_m"], .4)
        self.assertEqual(result["road_end"], "horizon")
