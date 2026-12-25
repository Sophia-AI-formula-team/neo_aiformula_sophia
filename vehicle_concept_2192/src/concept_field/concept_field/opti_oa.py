"""Use the archived Opti OA camera-space planner with Concept 2.19.2 frames."""
from copy import copy

import cv2
import numpy as np

from aiformula_frontend_demo.common import encode_mask
from aiformula_frontend_demo.oa_stage import OaStage
from aiformula_frontend_demo.semantic import CorridorExtractor, RULE_SET, green_surface
from concept_yolop.geometry import HEIGHT, REFERENCE_K
from optimization_oa.geometry import GroundCamera
from .perception import BODY_W


CLEARANCE = .10
CAMERA = dict(width=640, height=360, roi_top_ratio=.5,
              projection=np.column_stack((REFERENCE_K, np.zeros(3))).tolist(),
              origin=[0., 0., HEIGHT],
              rotation=[[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


class FieldOa:
    def __init__(self):
        self.camera = GroundCamera(**CAMERA)
        self.extractor = CorridorExtractor(near=1., far=9.)
        self.planner = OaStage(
            width=2 * BODY_W, clearance=CLEARANCE, lookahead=4.5, origin_x=0.,
            straight_lookahead_m=3.5, curvature_rate_weight=.15, switch_cost=.28,
            refresh_interval_s=.60, direction_weight=.75, solid_crossing_weight=1.25,
            lane_keep_s=.85, max_strip_checks=500, detour_side_weight=5.,
            line_trend_weight=2.2, line_curvature_weight=4., early_detour_enabled=True,
        )

    def step(self, stamp, image, road, lane, det, memory):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        green = green_surface(image, hsv, self.camera.roi_top_ratio)
        obstacle = np.zeros(road.shape, np.uint8)
        classes = {91: ('orange_cone_candidate', .50), 3: ('vehicle', .45), 1: ('human', .45)}
        boxes = []
        for box, label, score in zip(det['boxes'], det['labels'], det['scores']):
            if label not in classes:
                continue
            name, minimum = classes[label]
            if score < minimum:
                continue
            x0, y0, x1, y1 = map(int, np.rint(box))
            x0, x1 = max(0, x0), min(CAMERA['width'] - 1, x1)
            y0, y1 = max(0, y0), min(CAMERA['height'] - 1, y1)
            if x0 >= x1 or y0 >= y1:
                continue
            cv2.rectangle(obstacle, (x0, y0), (x1, y1), 1, -1)
            boxes.append(dict(label=name, score=float(score), xyxy=[x0, y0, x1, y1]))
        blocked = green | (obstacle != 0)
        _, _, _, markings, surface, _, _, _, _, lines = self.extractor.extract(
            image, hsv, road, lane, blocked, self.camera, road, green)
        allowed = surface & ~blocked & (markings['double_white'] == 0)
        allowed[:180] = False
        masks = dict(road=surface, drivable=allowed, green=green, obstacle=obstacle)
        masks.update((key, markings[key]) for key in ('double_white', 'solid', 'dashed', 'unknown'))
        semantic = dict(stamp_ns=stamp, calibration=CAMERA, body_frame='base_link',
                        boxes=boxes, markings=lines, rule_set=RULE_SET)
        semantic.update({key + '_png': encode_mask(mask) for key, mask in masks.items()})
        pose = (float(memory.xy[0]), float(memory.xy[1]), float(memory.yaw))
        status, result = self.planner.step(semantic, pose, history_pose=pose,
                                           history_frame=('concept_survey', 'base_link'))
        path = np.asarray(status['path'], dtype=float).reshape(-1, 3)
        checked = (status['band_checked'] and status['status'] in ('full_band', 'limited_band')
                   and len(path) > 1 and np.isfinite(path).all() and np.all(np.diff(path[:, 0]) > 0))
        path = path[:, :2] if checked else np.empty((0, 2))
        preview = self.planner.early.preview
        view = (status, allowed, obstacle != 0, result.band if checked else None,
                preview[1] if preview is not None and not checked else None)
        return path, view


def constrain_road(road, path):
    """Retain the native road checks and constrain rollouts to OA's single route."""
    if len(path) < 2:
        return None
    supported = road.x <= path[-1, 0]
    if np.count_nonzero(supported) < 3:
        return None
    narrowed = copy(road)
    for key in ('x', 'left', 'right', 'axis', 'left_seen', 'right_seen'):
        setattr(narrowed, key, getattr(road, key)[supported].copy())
    narrowed.axis = np.interp(narrowed.x, path[:, 0], path[:, 1])
    observed = narrowed.x >= path[0, 0]
    half = BODY_W + CLEARANCE
    narrowed.left[observed] = np.minimum(narrowed.left[observed], narrowed.axis[observed] + half)
    narrowed.right[observed] = np.maximum(narrowed.right[observed], narrowed.axis[observed] - half)
    if np.any(narrowed.left <= narrowed.right):
        return None
    narrowed.width = float(np.median(narrowed.left - narrowed.right))
    narrowed.paired_rows = min(getattr(narrowed, 'paired_rows', len(narrowed.x)), len(narrowed.x))
    narrowed.oa_center = True
    return narrowed


def render(image, view):
    output = image.copy()
    if view is None:
        caption = 'OA   waiting for synchronized frame'
    else:
        status, allowed, obstacle, band, preview = view
        layers = [(allowed, (200, 110, 45), .13), (obstacle, (55, 85, 250), .55)]
        if band is not None:
            layers.append((band != 0, (145, 220, 18), .55))
        if preview is not None:
            layers.append((preview != 0, (45, 210, 250), .62))
        for mask, color, alpha in layers:
            output[mask] = (1. - alpha) * output[mask] + alpha * np.asarray(color)
        points = status.get('early_preview_path', []) if preview is not None else status['path']
        if (band is not None or preview is not None) and len(points) > 1:
            camera = GroundCamera(**CAMERA)
            uv, depth = camera.ground_to_image(np.asarray(points)[:, :2])
            valid = (depth > .05) & np.isfinite(uv).all(axis=1) & (np.abs(uv) < 10000).all(axis=1)
            for i in np.flatnonzero(valid[:-1] & valid[1:]):
                a, b = np.rint(uv[i:i + 2]).astype(int)
                cv2.line(output, tuple(a), tuple(b), (235, 255, 240), 2, cv2.LINE_AA)
        caption = ('OA PREVIEW   ' if preview is not None else 'OA   ') + status['status']
    cv2.putText(output, caption, (10, 26), cv2.FONT_HERSHEY_SIMPLEX,
                .58, (235, 255, 240), 2, cv2.LINE_AA)
    return output
