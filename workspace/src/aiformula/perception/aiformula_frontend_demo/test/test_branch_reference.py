import unittest
from unittest.mock import patch

import cv2
import numpy as np

from aiformula_frontend_demo.branch_reference import select_branch_reference
from aiformula_frontend_demo.oa_stage import OaStage
from aiformula_frontend_demo.semantic import SemanticStage
from test_single_frame_paint import CALIBRATION, CAMERA, GroundFrame, ground_rect


def divergent_markings(direction=1):
    branch_x = np.arange(1., 5.6, .25)
    through_x = np.arange(4.5, 8.51, .25)
    return [
        ("solid", 18, (branch_x, direction*(.85+.075*(branch_x-.9)**2))),
        ("dashed", 12, (through_x, direction*(.9+.04*(through_x-4.5)))),
    ]


class BranchReferenceTest(unittest.TestCase):
    def setUp(self):
        self.scene = GroundFrame(())
        self.allowed = self.scene.asphalt > 0
        self.config = OaStage(.55, clearance=.08).config

    def check(self, marks, allowed=None):
        return select_branch_reference(CAMERA, self.allowed if allowed is None else allowed,
                                       self.config, marks, None)

    def test_prefers_connected_through_marking_over_diverging_side_paint(self):
        for direction in (1, -1):
            with self.subTest(direction=direction):
                through, suppressed, tangent = self.check(divergent_markings(direction))
                self.assertEqual(through, 1)
                self.assertEqual(suppressed, {0})
                self.assertAlmostEqual(tangent, direction*.04, places=6)

    def test_does_not_treat_an_actual_bend_as_a_side_branch(self):
        marks = divergent_markings()
        through_x = marks[1][2][0]
        marks[1] = ("dashed", 12, (through_x, .84+.071*(through_x-.9)**2))
        self.assertEqual(self.check(marks), (None, set(), None))

    def test_requires_confirmed_through_paint_and_a_hard_mask_clear_band(self):
        marks = divergent_markings()
        blocked = self.allowed.astype(np.uint8)
        cv2.fillConvexPoly(blocked, ground_rect(2., 2.30, -.55, .55), 0)
        self.assertEqual(self.check(marks, blocked > 0), (None, set(), None))
        marks[1] = ("unknown", 12, marks[1][2])
        self.assertEqual(self.check(marks), (None, set(), None))

    def test_branch_course_counters_turning_stripe_in_selected_path(self):
        obs = SemanticStage(self.scene, near=.5, far=8.5).step(
            self.scene.bgr, 1_000_000_000, "front", "base", CALIBRATION)
        obs["markings"] = [{"kind": kind, "painted_samples": samples,
                            "curve_m": np.column_stack(curve).tolist()}
                           for kind, samples, curve in divergent_markings()]
        config = dict(direction_weight=.75, solid_crossing_weight=1.25, line_trend_weight=2.2,
                      line_curvature_weight=4., straight_lookahead_m=6.9)
        with patch("aiformula_frontend_demo.oa_stage.select_branch_reference",
                   return_value=(None, set(), None)):
            _, old = OaStage(.55, **config).step(obs)
        metadata, new = OaStage(.55, **config).step(obs)
        self.assertTrue(metadata["band_checked"])
        self.assertEqual(new.metrics["branch_reference_kind"], "dashed")
        self.assertEqual(new.metrics["branch_suppressed_kinds"], ["solid"])
        self.assertLess(abs(np.interp(3.5, new.path[:, 0], new.path[:, 1])), .12)
        self.assertGreater(np.interp(3.5, old.path[:, 0], old.path[:, 1]),
                           np.interp(3.5, new.path[:, 0], new.path[:, 1])+.12)
        self.assertEqual(set(metadata["policy_hits"].values()), {0})
