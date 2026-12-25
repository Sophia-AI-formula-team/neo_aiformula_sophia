import unittest

import cv2
import numpy as np

from aiformula_frontend_demo.entry_paint_recovery import entry_paint_recovery
from test_single_frame_paint import CAMERA, ground_rect


class EntryPaintRecoveryTest(unittest.TestCase):
    def setUp(self):
        shape = (CAMERA.height, CAMERA.width)
        patch = np.zeros(shape, np.uint8)
        cv2.fillConvexPoly(patch, ground_rect(1.40, 1.53, -.25, .30), 1)
        self.patch = patch != 0
        self.allowed = np.ones(shape, dtype=bool)
        self.allowed[:CAMERA.height//2] = False
        self.allowed[self.patch] = False
        self.image = np.full((*shape, 3), 110, np.uint8)
        self.image[self.patch] = (194, 196, 190)
        self.protected = np.zeros(shape, dtype=bool)

    def recover(self):
        return entry_paint_recovery(self.image, self.allowed, self.protected, CAMERA)

    def test_restores_only_enclosed_white_fragment_with_asphalt_flanks(self):
        recovered = self.recover()
        np.testing.assert_array_equal(recovered, self.patch)

    def test_protected_pixels_veto_the_fragment(self):
        u, v = ground_rect(1.46, 1.46, 0., 0.)[0]
        self.protected[v, u] = True
        self.assertFalse(self.recover().any())

    def test_fragment_without_dark_asphalt_flanks_remains_blocked(self):
        self.image[self.allowed] = 203
        self.assertFalse(self.recover().any())

    def test_fragment_joined_to_forbidden_region_remains_blocked(self):
        u, v = ground_rect(1.46, 1.46, 0., 0.)[0]
        self.allowed[:v, u] = False
        self.assertFalse(self.recover().any())



class EntryElbowRecoveryTest(unittest.TestCase):
    def paint(self, thickness=.11, *, bent=True):
        lateral = np.array([-.46, -.04, .46])
        forward = np.array([1.54, 1.32, 1.68]) if bent else np.full(3, 1.40)
        low = np.column_stack((forward-thickness/2, lateral))
        high = np.column_stack((forward+thickness/2, lateral))[::-1]
        uv, _ = CAMERA.ground_to_image(np.vstack((low, high)))
        mark = np.zeros((CAMERA.height, CAMERA.width), np.uint8)
        cv2.fillPoly(mark, [np.rint(uv).astype(np.int32)], 1)
        mark = mark != 0
        allowed = ~mark
        allowed[:CAMERA.height//2] = False
        image = np.full((*mark.shape, 3), 108, np.uint8)
        image[mark] = (194, 196, 190)
        return image, allowed, np.zeros_like(mark), mark

    def test_elbow_requires_opt_in_to_restore_complete_stroke(self):
        image, allowed, protected, mark = self.paint()
        self.assertFalse(entry_paint_recovery(image, allowed, protected, CAMERA).any())
        recovered = entry_paint_recovery(image, allowed, protected, CAMERA, allow_elbow=True)
        np.testing.assert_array_equal(recovered, mark)

    def test_elbow_with_excess_local_thickness_remains_blocked(self):
        image, allowed, protected, _ = self.paint(.31)
        self.assertFalse(entry_paint_recovery(image, allowed, protected, CAMERA, allow_elbow=True).any())

    def test_long_straight_stroke_is_not_an_elbow(self):
        image, allowed, protected, _ = self.paint(bent=False)
        self.assertFalse(entry_paint_recovery(image, allowed, protected, CAMERA, allow_elbow=True).any())

    def test_protected_pixel_in_elbow_vetoes_entire_stroke(self):
        image, allowed, protected, mark = self.paint()
        paint_pixels = np.argwhere(mark)
        v, u = paint_pixels[len(paint_pixels)//2]
        protected[v, u] = True
        self.assertFalse(entry_paint_recovery(image, allowed, protected, CAMERA, allow_elbow=True).any())
