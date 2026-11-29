"""Select a camera-space band directly from the current semantic mask."""
import cv2
import numpy as np

from optimization_oa.geometry import GroundCamera
from optimization_oa.planner import PlannerConfig

from .band_search import search_band
from .common import decode_mask
from .semantic import RULE_SET


def policy_layers(semantic):
    if semantic.get("rule_set") != RULE_SET:
        raise ValueError("semantic observation uses obsolete lane rules")
    road = decode_mask(semantic["road_png"]) != 0
    obstacle = decode_mask(semantic["obstacle_png"]) != 0
    double_white = decode_mask(semantic["double_white_png"]) != 0
    green = decode_mask(semantic["green_png"]) != 0
    return {"off_road": ~road, "green": green, "double_white": double_white, "obstacle": obstacle}


def marking_curve(mark, origin_x):
    if not mark.get("curve_m"):
        return None
    curve = np.asarray(mark["curve_m"], dtype=float)
    if curve.ndim != 2 or curve.shape[1] != 2 or len(curve) < 5 or not np.isfinite(curve).all():
        return None
    x, y = curve.T
    if np.any(np.diff(x) <= 0):
        return None
    return x-origin_x, y


def preferred_lane(camera, markings, origin_x, config):
    # Track only separators observed nearby. A single separator suffices;
    # its near side gives the route the car can continue from this frame.
    guides = {}
    for mark in markings:
        if mark.get("kind") != "dashed" or mark.get("painted_samples", 0) < 5:
            continue
        curve = marking_curve(mark, origin_x)
        if curve is None:
            continue
        x, y = curve
        if x[-1]-x[0] < 2.5 or x[0] > 4.1:
            continue
        start, end = max(.55, x[0]-1.7), min(config.lookahead_m, x[-1]+.65)
        if end-start < 1.:
            continue
        stations = np.linspace(start, end, int(np.ceil((end-start)/.15))+1)
        slope = np.clip((y[4]-y[0])/(x[4]-x[0]), -.4, .4)
        divider = np.interp(stations, x, y) + slope*np.minimum(0., stations-x[0])
        near_y = float(np.interp(max(.9, start), stations, divider))
        if not .12 <= abs(near_y) <= 3.:
            continue
        side = 1 if near_y > 0 else -1
        if side in guides and abs(near_y) >= guides[side][0]:
            continue

        # Keep an initial connection if the ego footprint already overlaps the paint.
        # Ease that extra room out so the candidate returns to its own side.
        half_width = config.vehicle_width_m/2 + config.clearance_m
        overlap = max(0., half_width + .12 - abs(near_y))
        taper = np.clip((2.7-stations)/(2.7-min(1., start)), 0., 1.)
        divider += side*overlap*taper
        outline = np.vstack((np.column_stack((stations, divider)),
                             np.column_stack((stations[::-1], side*np.full_like(stations, 20.)))))
        uv, depth = camera.ground_to_image(outline)
        if np.isfinite(uv).all() and np.all(depth > .05):
            guides[side] = (abs(near_y), np.rint(uv).astype(np.int32))

    if not guides:
        return None
    mask = np.ones((camera.height, camera.width), dtype=np.uint8)
    for _, points in guides.values():
        cv2.fillPoly(mask, [points], 0)
    return mask != 0


def obstacle_within_lane(camera, boxes, preferred, horizon):
    for box in boxes:
        kind = box.get("label")
        if kind != "orange_cone_candidate" and (kind != "vehicle" or (box.get("score") or 0.) < .45):
            continue
        left, _, right, bottom = box["xyxy"]
        u, v = round((left+right)/2), round(bottom)
        if not (0 <= u < camera.width and 0 <= v < camera.height and preferred[v, u]):
            continue
        try:
            forward = camera.image_to_ground([[u, v]])[0, 0]
        except ValueError:
            continue
        if .5 <= forward <= horizon + 1.:
            return True
    return False


class OaStage:
    def __init__(self, width, clearance=.10, lookahead=11.5, max_lane_gap=4., origin_x=0.,
                 length_weight=1., curvature_weight=.25, line_clearance_m=.25):
        self.origin_x = float(origin_x)
        self.line_clearance_m = float(line_clearance_m)
        if not np.isfinite(self.line_clearance_m) or self.line_clearance_m < 0.:
            raise ValueError("invalid longitudinal line clearance")
        self.config = PlannerConfig(vehicle_width_m=width, clearance_m=clearance,
                                    lookahead_m=lookahead, min_lookahead_m=min(2.5, lookahead),
                                    max_lane_gap_m=max_lane_gap, length_weight=length_weight,
                                    smoothness_weight=curvature_weight, reference_weight=0.)
        self.config.validate()

    def step(self, semantic):
        metadata = dict(stamp_ns=semantic["stamp_ns"], body_frame=semantic["body_frame"],
                        path=[], metrics={}, band_checked=False)
        calibration = dict(semantic["calibration"])
        origin = np.array(calibration["origin"], dtype=float)
        origin[0] -= self.origin_x
        calibration["origin"] = origin
        camera = GroundCamera(**calibration)
        layers = policy_layers(semantic)
        allowed = decode_mask(semantic["drivable_png"]) != 0
        shape = (camera.height, camera.width)
        if allowed.shape != shape or any(layer.shape != shape for layer in layers.values()):
            raise ValueError("semantic mask does not match camera")
        if np.any(allowed & np.logical_or.reduce(list(layers.values()))):
            raise ValueError("semantic allowed area overlaps a forbidden layer")
        markings = semantic.get("markings", ())
        preferred = preferred_lane(camera, markings, self.origin_x, self.config)
        line_curves = []
        for mark in markings:
            if mark.get("kind") in ("dashed", "solid"):
                curve = marking_curve(mark, self.origin_x)
                if curve is not None:
                    line_curves.append(curve)
        result = search_band(camera, allowed, self.config, preferred=preferred,
                             line_curves=line_curves, line_gap_m=self.line_clearance_m)
        lane_policy = "unobserved" if preferred is None else "stay"
        if preferred is not None:
            # A shorter valid main-lane band can be tracked at reduced speed.
            # Allow crossing only when a camera-supported obstacle is in that lane
            # and the alternate branch adds enough forward room.
            needed = min(4.5, self.config.lookahead_m)
            remaining = result.metrics.get("verified_end_m", 0.)
            if remaining < needed and obstacle_within_lane(camera, semantic.get("boxes", ()), preferred, needed):
                alternative = search_band(camera, allowed, self.config, line_curves=line_curves,
                                          line_gap_m=self.line_clearance_m)
                end = alternative.metrics.get("verified_end_m", 0.)
                if end >= needed and end >= remaining + .6:
                    result, lane_policy = alternative, "obstacle_detour"
        result.metrics["lane_policy"] = lane_policy
        valid = result.band > 0
        if len(result.path):
            hits = {key: int(np.count_nonzero(valid & layer)) for key, layer in layers.items()}
            if not valid.any() or np.any(valid & ~allowed):
                raise RuntimeError("Selected path band violates the semantic occupancy constraints")
            result.path[:, 0] += self.origin_x
            metadata.update(path=result.path.round(5).tolist(), band_checked=True, policy_hits=hits,
                            uncertain_mark_overlap_px=int(np.count_nonzero(
                                valid & (decode_mask(semantic["unknown_png"]) != 0))),
                            crossable_dash_overlap_px=int(np.count_nonzero(
                                valid & (decode_mask(semantic["dashed_png"]) != 0))),
                            crossable_solid_overlap_px=int(np.count_nonzero(
                                valid & (decode_mask(semantic["solid_png"]) != 0))))
        metadata.update(status=result.reason, metrics=result.metrics)
        return metadata, result
