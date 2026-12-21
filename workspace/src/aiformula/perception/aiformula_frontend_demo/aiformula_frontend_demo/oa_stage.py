"""Select a camera-space band directly from the current semantic mask."""
from dataclasses import replace

import cv2
import numpy as np

from optimization_oa.geometry import GroundCamera
from optimization_oa.planner import PlannerConfig

from .band_search import search_band
from .branch_reference import select_branch_reference
from .common import decode_mask
from .detour import DetourTracker
from .near_detour import NearDetour
from .center_crossing import CenterCrossing
from .red_detour import RedDetour
from .semantic import RULE_SET


def policy_layers(semantic):
    if semantic.get("rule_set") not in (
        RULE_SET,
        "asphalt-green-crosswalk-v32", "asphalt-green-crosswalk-v31", "asphalt-green-crosswalk-v30",
        "asphalt-green-crosswalk-v29", "asphalt-green-crosswalk-v28", "asphalt-green-crosswalk-v27",
    ):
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


def _divider(camera, kind, curve, config):
    x, y = curve
    if x[-1]-x[0] < (2.25 if kind == "unknown" else 2.5) or x[0] > 4.1:
        return None
    start, end = max(.55, x[0]-1.7), min(config.lookahead_m, x[-1]+.65)
    if end-start < 1.:
        return None
    stations = np.linspace(start, end, int(np.ceil((end-start)/.15))+1)
    slope = np.clip((y[4]-y[0])/(x[4]-x[0]), -.4, .4)
    divider = np.interp(stations, x, y) + slope*np.minimum(0., stations-x[0])
    near_y = float(np.interp(max(.9, start), stations, divider))
    if not .12 <= abs(near_y) <= (3.5 if kind == "solid" else 3.):
        return None
    side = 1 if near_y > 0 else -1

    # Ease out the initial room when the current footprint overlaps the stripe.
    half_width = config.vehicle_width_m/2 + config.clearance_m
    overlap = max(0., half_width + .12 - abs(near_y))
    taper = np.clip((2.7-stations)/(2.7-min(1., start)), 0., 1.)
    divider += side*overlap*taper
    outline = np.vstack((np.column_stack((stations, divider)),
                         np.column_stack((stations[::-1], side*np.full_like(stations, 20.)))))
    uv, depth = camera.ground_to_image(outline)
    if not np.isfinite(uv).all() or np.any(depth <= .05):
        return None
    return side, (abs(near_y), kind, curve, np.rint(uv).astype(np.int32))


def _observed_guides(camera, markings, origin_x, config, include_solid=False):
    guides = {}
    for mark in markings:
        kind = mark.get("kind")
        if kind != "dashed" and not (include_solid and kind in ("solid", "unknown")):
            continue
        if mark.get("painted_samples", 0) < (5 if kind == "dashed" else 8):
            continue
        curve = marking_curve(mark, origin_x)
        fitted = _divider(camera, kind, curve, config) if curve is not None else None
        if fitted is not None:
            side, divider = fitted
            if side not in guides or divider[0] < guides[side][0]:
                guides[side] = divider
    return guides


def _preferred_mask(camera, guides):
    if not guides:
        return None
    mask = np.ones((camera.height, camera.width), dtype=np.uint8)
    for _, _, _, points in guides.values():
        cv2.fillPoly(mask, [points], 0)
    return mask != 0


def preferred_lane(camera, markings, origin_x, config):
    return _preferred_mask(camera, _observed_guides(camera, markings, origin_x, config))


def _pose_transform(points, old_pose, pose):
    delta = old_pose[:2]-pose[:2]
    dx, dy = np.cos(pose[2]), np.sin(pose[2])
    yaw = (old_pose[2]-pose[2]+np.pi) % (2*np.pi)-np.pi
    if np.hypot(*delta) > 2. or abs(yaw) > .5:
        return None
    c, s = np.cos(yaw), np.sin(yaw)
    x, y = points.T
    return np.column_stack((c*x-s*y+dx*delta[0]+dy*delta[1],
                            s*x+c*y-dy*delta[0]+dx*delta[1])), yaw


def _grounded_obstacles(camera, boxes):
    for box in boxes:
        kind = box.get("label")
        if kind != "orange_cone_candidate" and (kind != "vehicle" or (box.get("score") or 0.) < .45):
            continue
        left, _, right, bottom = box["xyxy"]
        u, v = int(round((left+right)/2)), int(round(bottom))
        if not (0 <= u < camera.width and 0 <= v < camera.height):
            continue
        try:
            ground = camera.image_to_ground([[u, v]])[0, :2]
        except ValueError:
            continue
        if np.isfinite(ground).all():
            yield u, v, ground


def obstacle_within_lane(camera, boxes, preferred, horizon):
    return any(preferred[v, u] and .5 <= ground[0] <= horizon+1.
               for u, v, ground in _grounded_obstacles(camera, boxes))


def _obstacle_ahead(camera, boxes, obstacle_mask, preferred, previous, config):
    # Use the current obstacle mask and correlate each detected contact with
    # the driving corridor. A cone in another lane should not weaken guidance.
    half_width = config.vehicle_width_m/2 + config.clearance_m
    horizon = min(config.lookahead_m, 6.)
    for u, v, (forward, lateral) in _grounded_obstacles(camera, boxes):
        if not .5 <= forward <= horizon or not obstacle_mask[v, u]:
            continue
        if preferred is not None and not preferred[v, u]:
            continue
        center = np.interp(forward, previous[:, 0], previous[:, 1]) if previous is not None else 0.
        if abs(lateral-center) <= half_width+.65:
            return True
    return False


class OaStage:
    def __init__(self, width, clearance=.10, lookahead=11.5, max_lane_gap=4., origin_x=0.,
                 length_weight=1., curvature_weight=.25, line_clearance_m=.25,
                 curvature_rate_weight=0., switch_cost=0., refresh_interval_s=.60, direction_weight=0.,
                 solid_crossing_weight=0., lane_keep_s=0., max_strip_checks=0, line_trend_weight=0.,
                 detour_side_weight=0., line_curvature_weight=0., straight_lookahead_m=0.,
                 red_detour_enabled=False, red_detour_trigger_m=8.5, red_detour_interior_side=0,
                 red_detour_interior_offset_m=1.65, red_detour_layout="center", red_use_lya_sweep=False,
                 red_center_hybrid=False, red_center_first_lap_wait=False,
                 red_enforce_motion_reachability=True, red_trace_candidates=False, red_keep_corridor=False,
                 band_bottom_width_ratio=0., red_track_exit=False, red_track_exit_connectivity=False,
                 red_entry_paint_recovery=False, red_seek_reanchor=False, red_entry_paint_elbow=False,
                 red_semantic_exit=False, red_rolling_corridor=False, red_independent_exit_direction=False,
                 early_detour_enabled=False, early_history_s=2., early_max_checks=96):
        self.red_entry_paint_recovery = red_entry_paint_recovery
        self.red_entry_paint_elbow = red_entry_paint_elbow
        self.red_enforce_motion_reachability = red_enforce_motion_reachability
        self.origin_x = float(origin_x)
        if early_detour_enabled and abs(self.origin_x) > 1e-6:
            raise ValueError("early detour requires planning_origin_x_m=0")
        self.early = NearDetour(early_history_s, early_max_checks) if early_detour_enabled else None
        self.line_clearance_m = float(line_clearance_m)
        if not np.isfinite(self.line_clearance_m) or self.line_clearance_m < 0.:
            raise ValueError("invalid longitudinal line clearance")
        self.config = PlannerConfig(vehicle_width_m=width, clearance_m=clearance,
                                    lookahead_m=lookahead, min_lookahead_m=min(2.5, lookahead),
                                    max_lane_gap_m=max_lane_gap, length_weight=length_weight,
                                    smoothness_weight=curvature_weight, reference_weight=0.)
        self.config.validate()
        self._base_config = self.config
        self.band_bottom_width_ratio = float(band_bottom_width_ratio)
        if not 0. <= self.band_bottom_width_ratio < 1.:
            raise ValueError("invalid bottom band width ratio")
        self.curvature_rate_weight = float(curvature_rate_weight)
        self.switch_cost = float(switch_cost)
        self.direction_weight = float(direction_weight)
        self.line_trend_weight = float(line_trend_weight)
        self.line_curvature_weight = float(line_curvature_weight)
        self.straight_lookahead_m = float(straight_lookahead_m)
        line_weights = (self.direction_weight, self.line_trend_weight, self.line_curvature_weight)
        if (not np.isfinite(self.straight_lookahead_m) or self.straight_lookahead_m < 0. or
                0. < self.straight_lookahead_m <= self.config.min_lookahead_m):
            raise ValueError("invalid straight lookahead")
        if not np.isfinite(line_weights).all() or min(line_weights) < 0.:
            raise ValueError("invalid line direction or trend weight")
        self.refresh_interval_ns = int(float(refresh_interval_s)*1e9)
        if (not np.isfinite((self.curvature_rate_weight, self.switch_cost)).all() or
                min(self.curvature_rate_weight, self.switch_cost, self.refresh_interval_ns) < 0):
            raise ValueError("continuity parameters must be finite and nonnegative")
        self.solid_crossing_weight = float(solid_crossing_weight)
        lane_keep_s = float(lane_keep_s)
        self.max_strip_checks = int(max_strip_checks)
        if not np.isfinite((self.solid_crossing_weight, lane_keep_s)).all() or min(
                self.solid_crossing_weight, lane_keep_s, self.max_strip_checks) < 0:
            raise ValueError("invalid lane-keeping parameters")
        self.lane_keep_ns = int(lane_keep_s*1e9)
        self.lane_guides = {}
        self.previous = None
        self.last_search_ns = None
        self.previous_straight = False
        detour_side_weight = float(detour_side_weight)
        if not np.isfinite(detour_side_weight) or detour_side_weight < 0.:
            raise ValueError("invalid obstacle side weight")
        self.detour = DetourTracker(detour_side_weight) if detour_side_weight else None
        if red_detour_layout not in ("center", "apron"):
            raise ValueError("invalid red detour layout")
        self.red_detour = None
        if red_detour_enabled:
            self.red_detour = (CenterCrossing(red_detour_trigger_m, calibrated_turns=red_use_lya_sweep,
                                             hybrid=red_center_hybrid, first_lap_wait=red_center_first_lap_wait,
                                             interior_side=red_detour_interior_side,
                                             enforce_motion_reachability=red_enforce_motion_reachability,
                                             trace_candidates=red_trace_candidates, keep_corridor=red_keep_corridor,
                                             track_exit=red_track_exit, track_exit_connectivity=red_track_exit_connectivity,
                                             seek_reanchor=red_seek_reanchor, semantic_exit=red_semantic_exit,
                                             rolling_corridor=red_rolling_corridor,
                                             independent_exit_direction=red_independent_exit_direction)
                               if red_detour_layout == "center" else
                               RedDetour(red_detour_trigger_m, red_detour_interior_side, red_detour_interior_offset_m))

    def _aligned_previous(self, pose, stamp, frame):
        if self.previous is None or pose is None:
            return None
        old_pose, old_stamp, old_frame, path = self.previous
        if old_frame != frame or not 0 < stamp-old_stamp <= 750_000_000:
            return None
        transformed = _pose_transform(path[:, :2], old_pose, pose)
        if transformed is None:
            return None
        points, yaw = transformed
        points[:, 0] -= self.origin_x
        if not np.all(np.diff(points[:, 0]) > 1e-5):
            return None
        return np.column_stack((points, path[:, 2]+yaw))

    def _lane_preference(self, camera, markings, pose, stamp, frame):
        # New observations carry the boundary policy independently of the
        # type of visible paint used by normal direction and curvature costs.
        boundaries = [mark for mark in markings if mark.get("green_boundary", True)]
        guides = _observed_guides(camera, boundaries, self.origin_x, self.config,
                                  include_solid=bool(self.solid_crossing_weight))
        if pose is None or not self.lane_keep_ns:
            self.lane_guides.clear()
            return guides, 0
        observed = {side: (pose.copy(), stamp, frame, divider[1], divider[2])
                    for side, divider in guides.items()}
        held = 0
        for side, (old_pose, old_stamp, old_frame, kind, curve) in self.lane_guides.items():
            if side in guides or old_frame != frame or not 0 < stamp-old_stamp <= self.lane_keep_ns:
                continue
            x, y = curve
            transformed = _pose_transform(np.column_stack((x+self.origin_x, y)), old_pose, pose)
            if transformed is None:
                continue
            points, _ = transformed
            points[:, 0] -= self.origin_x
            if not np.all(np.diff(points[:, 0]) > 1e-5):
                continue
            fitted = _divider(camera, kind, points.T, self.config)
            # An old divider on the opposite side means the car crossed it.
            if fitted is None or fitted[0] != side:
                continue
            guides[side] = fitted[1]
            observed[side] = (old_pose, old_stamp, old_frame, kind, curve)
            held += 1
        self.lane_guides = observed
        return guides, held

    def _align_obstacle(self, point, old_pose, pose):
        if pose is None and old_pose is None:
            return point
        if pose is None or old_pose is None:
            return None
        offset = np.array([self.origin_x, 0.])
        transformed = _pose_transform((point+offset)[None, :], old_pose, pose)
        return transformed[0][0]-offset if transformed is not None else None

    def _obstacle_detections(self, camera, boxes, obstacle, preferred, previous):
        horizon = min(9., self.config.lookahead_m - .25)
        half_width = self.config.vehicle_width_m/2 + self.config.clearance_m
        for u, v, point in _grounded_obstacles(camera, boxes):
            x, y = point
            if not -.10 <= x <= horizon or not obstacle[v, u]:
                continue
            center = np.interp(x, previous[:, 0], previous[:, 1]) if previous is not None else 0.
            in_lane = preferred is not None and preferred[v, u]
            conflicts = x >= .5 and ((preferred is None or in_lane) and abs(y-center) <= half_width+.65)
            yield point, conflicts

    def step(self, semantic, ego_pose=None, *, image=None, history_pose=None, history_frame=None):
        stamp = int(semantic["stamp_ns"])
        frame = semantic["body_frame"]
        use_pose = self.switch_cost or self.lane_keep_ns or self.detour or self.red_detour
        pose = np.asarray(ego_pose, dtype=float) if ego_pose is not None and use_pose else None
        if pose is not None and (pose.shape != (3,) or not np.isfinite(pose).all()):
            pose = None
        previous = self._aligned_previous(pose, stamp, frame) if self.switch_cost else None
        reuse = (previous is not None and self.last_search_ns is not None and
                 0 < stamp-self.last_search_ns < self.refresh_interval_ns)
        metadata = dict(stamp_ns=semantic["stamp_ns"], body_frame=semantic["body_frame"],
                        path=[], metrics={}, band_checked=False)
        calibration = dict(semantic["calibration"])
        origin = np.array(calibration["origin"], dtype=float)
        origin[0] -= self.origin_x
        calibration["origin"] = origin
        camera = GroundCamera(**calibration)
        if self.band_bottom_width_ratio:
            # Convert the desired near-image width to meters once per calibration
            # frame. All searches use this width on the ground, including turns.
            center = (camera.width - 1) / 2
            radius = center * self.band_bottom_width_ratio
            bottom = camera.height - 1
            edges = camera.image_to_ground([[center-radius, bottom], [center+radius, bottom]])
            half_width = np.linalg.norm(edges[1]-edges[0]) / 2
            base = self._base_config
            self.config = replace(base, clearance_m=max(base.clearance_m, half_width-base.vehicle_width_m/2))
        layers = policy_layers(semantic)
        allowed = decode_mask(semantic["drivable_png"]) != 0
        shape = (camera.height, camera.width)
        if allowed.shape != shape or any(layer.shape != shape for layer in layers.values()):
            raise ValueError("semantic mask does not match camera")
        if np.any(allowed & np.logical_or.reduce(list(layers.values()))):
            raise ValueError("semantic allowed area overlaps a forbidden layer")
        if self.early is not None:
            self.early.prepare(camera, self.config)
            self.early.observe(stamp, history_frame, camera, allowed, history_pose)
        red_completion = None
        if self.red_detour is not None:
            red_camera = GroundCamera(**semantic["calibration"])
            signal_options = {}
            if isinstance(self.red_detour, CenterCrossing):
                signal_options["signals_green"] = semantic.get("green_signals", ())
                if self.red_entry_paint_recovery and image is not None:
                    def repair_entry():
                        from .entry_paint_recovery import entry_paint_recovery
                        protected = layers["green"] | layers["obstacle"] | layers["double_white"]
                        if self.red_entry_paint_elbow:
                            return entry_paint_recovery(image, allowed, protected, red_camera, allow_elbow=True)
                        return entry_paint_recovery(image, allowed, protected, red_camera)
                    signal_options["entry_paint"] = repair_entry
            red = self.red_detour.step(red_camera, allowed, self.config,
                                       semantic.get("red_signals", ()), pose, stamp, green=layers["green"], **signal_options)
            red_completion = self.red_detour.take_completion()
            if red is not None:
                self.previous = None
                self.previous_straight = False
                self.lane_guides.clear()
                if self.detour is not None:
                    self.detour.clear()
                if len(red.path):
                    valid_red = red.band > 0
                    if not valid_red.any() or np.any(valid_red & ~red.allowed):
                        raise RuntimeError("Red bypass band violates occupancy constraints")
                    if self.red_enforce_motion_reachability and red.metrics.get("red_motion_reachable") is False:
                        red.reason = ("red_brake_for_reachable_turn" if red.metrics.get("red_motion_observed")
                                      else "red_wait_for_motion")
                    else:
                        metadata.update(path=red.path.round(5).tolist(), band_checked=True,
                                        policy_hits={key: int(np.count_nonzero(valid_red & layer))
                                                     for key, layer in layers.items()})
                metadata.update(status=red.reason, metrics=red.metrics)
                return metadata, red
        markings = semantic.get("markings", ())
        guides, held_guides = self._lane_preference(camera, markings, pose, stamp, frame)
        preferred = _preferred_mask(camera, guides)
        solid = decode_mask(semantic["solid_png"]) != 0 if self.solid_crossing_weight else None
        if solid is not None and solid.shape != shape:
            raise ValueError("solid marking mask does not match camera")
        references, line_curve_weights = [], []
        for mark in markings:
            kind = mark.get("kind")
            if kind in ("dashed", "solid") or (self.solid_crossing_weight and kind == "unknown"):
                curve = marking_curve(mark, self.origin_x)
                if curve is not None:
                    references.append((kind, mark.get("painted_samples", 0), curve))
                    line_curve_weights.append({"solid": 1.2, "dashed": 1., "unknown": .45}[kind])
        line_curves = [curve for _, _, curve in references]
        options = dict(curvature_rate_weight=self.curvature_rate_weight, previous=previous,
                       switch_cost=self.switch_cost, direction_weight=self.direction_weight,
                       solid=solid, solid_weight=self.solid_crossing_weight,
                       line_curves=line_curves, line_gap_m=self.line_clearance_m)
        if self.max_strip_checks:
            options["max_strip_checks"] = self.max_strip_checks
        boxes = semantic.get("boxes", ())
        obstacle_ahead = _obstacle_ahead(camera, boxes, layers["obstacle"], preferred, previous, self.config)
        detour_context = None
        if self.detour is not None:
            detections = list(self._obstacle_detections(camera, boxes, layers["obstacle"], preferred, previous))
            detour_context = self.detour.observe(detections, pose, stamp, frame, self._align_obstacle)
            if detour_context is not None:
                options["detour"] = detour_context
                obstacle_ahead = True
                # A new obstacle requires comparing checked candidates, even if the old band fits.
                reuse = reuse and bool(detour_context.side) and not (
                    detour_context.moving and detour_context.forward <= 6.)
        through, branches, forward = (None, set(), None)
        if not obstacle_ahead and (self.line_trend_weight or self.line_curvature_weight or self.direction_weight):
            through, branches, forward = select_branch_reference(camera, allowed, self.config, references, previous)
        if branches:
            keep = [index for index in range(len(references)) if index not in branches]
            options.update(steering_curves=[line_curves[index] for index in keep], forward_tangent=forward)
            line_curve_weights = [line_curve_weights[index] for index in keep]
        line_scale = .2 if obstacle_ahead else 1.
        trend_weight = self.line_trend_weight*line_scale
        if self.line_trend_weight:
            options["trend_weight"] = trend_weight
        if self.line_curvature_weight or self.straight_lookahead_m:
            options.update(line_curve_weights=line_curve_weights, obstacle_ahead=obstacle_ahead)
        if self.line_curvature_weight:
            options["line_curvature_weight"] = self.line_curvature_weight*line_scale
        if self.straight_lookahead_m:
            options.update(straight_lookahead_m=self.straight_lookahead_m,
                           hold_straight=self.previous_straight and previous is not None)
        result = search_band(camera, allowed, self.config, preferred=preferred,
                             reuse_before_search=reuse, **options)
        searched = result.metrics.get("searched", True)
        lane_policy = "unobserved" if preferred is None else "stay"
        allow_early_crossing = False
        if preferred is not None:
            # A usable in-lane band takes priority. An observed obstacle may
            # justify a detour. Solid or briefly held geometry remains soft
            # when no complete in-lane candidate survives the current checks.
            needed = min(4.5, self.config.lookahead_m)
            remaining = result.metrics.get("verified_end_m", 0.)
            detour = remaining < needed and obstacle_within_lane(camera, boxes, preferred, needed)
            relaxed = (held_guides or any(guide[1] in ("solid", "unknown") for guide in guides.values())) and (
                not len(result.path) or result.metrics.get("path_update") == "safe_prefix")
            if detour or relaxed:
                allow_early_crossing = True
                alternate_options = options.copy()
                if detour:
                    alternate_options.pop("steering_curves", None)
                    alternate_options.pop("forward_tangent", None)
                    if "line_curve_weights" in alternate_options:
                        alternate_options["line_curve_weights"] = [
                            {"solid": 1.2, "dashed": 1., "unknown": .45}[kind] for kind, _, _ in references]
                    if self.line_trend_weight:
                        alternate_options["trend_weight"] = .2*self.line_trend_weight
                    if self.line_curvature_weight:
                        alternate_options["line_curvature_weight"] = .2*self.line_curvature_weight
                    if self.line_curvature_weight or self.straight_lookahead_m:
                        alternate_options["obstacle_ahead"] = True
                alternative = search_band(camera, allowed, self.config, **alternate_options)
                searched = True
                end = alternative.metrics.get("verified_end_m", 0.)
                if len(alternative.path) and ((detour and end >= needed and end >= remaining+.6) or
                                              (relaxed and end >= remaining+.6)):
                    result = alternative
                    lane_policy = "obstacle_detour" if detour else "lane_fallback"
                    obstacle_ahead = obstacle_ahead or detour
                    if detour:
                        through, branches, forward = (None, set(), None)
                    trend_weight = alternate_options.get("trend_weight", 0.)
                    self.lane_guides.clear()
        if (self.early is not None and not len(result.path) and obstacle_ahead and
                result.reason in ("insufficient_visible_band", "no_feasible_band", "start_footprint_blocked")):
            early_allowed = allowed if preferred is None else allowed & preferred
            fallback = self.early.plan(camera, early_allowed, self.config, history_pose)
            if fallback is None and preferred is not None and allow_early_crossing:
                fallback = self.early.plan(camera, allowed, self.config, history_pose)
                if fallback is not None:
                    lane_policy = "obstacle_detour"
            if fallback is not None:
                fallback.metrics["early_baseline_status"] = result.reason
                result = fallback
                searched = True
            elif self.early.preview is not None:
                preview_path, _, diagnostics = self.early.preview
                result.metrics.update(diagnostics, early_candidate_status="prefix_unobserved",
                                      path_update="early_preview")
                metadata["early_preview_path"] = preview_path.round(5).tolist()
        result.metrics.update(lane_policy=lane_policy, searched=searched,
                              lane_reference_kinds=sorted(guide[1] for guide in guides.values()),
                              lane_guides_held=held_guides,
                              obstacle_ahead=obstacle_ahead, line_trend_weight=trend_weight,
                              branch_reference_kind=(references[through][0] if through is not None else None),
                              branch_suppressed_kinds=sorted(references[index][0] for index in branches),
                              branch_forward_yaw_rad=(float(np.arctan(forward)) if forward is not None else None))
        if isinstance(self.red_detour, CenterCrossing) and self.red_detour.lap is not None:
            result.metrics.update(red_lap_reference_ready=self.red_detour.lap.ready,
                                  red_lap_reference_length_m=self.red_detour.lap.length_m)
        if red_completion is not None:
            result.metrics.update(red_completion)
        if searched:
            self.last_search_ns = stamp
        self.previous_straight = bool(len(result.path) and result.metrics.get("horizon_mode") == "straight")
        result.metrics["avoidance_active"] = False
        if self.detour is not None:
            self.detour.update(detour_context, result.path, result.metrics)
        valid = result.band > 0
        if len(result.path):
            hits = {key: int(np.count_nonzero(valid & layer)) for key, layer in layers.items()}
            if not valid.any() or np.any(valid & ~allowed):
                raise RuntimeError("Selected path band violates the semantic occupancy constraints")
            result.path[:, 0] += self.origin_x
            if pose is not None and self.switch_cost:
                self.previous = (pose.copy(), stamp, frame, result.path.copy())
            if preferred is not None:
                result.metrics["lane_preference_overlap_px"] = int(np.count_nonzero(valid & ~preferred))
            metadata.update(path=result.path.round(5).tolist(), band_checked=True, policy_hits=hits,
                            uncertain_mark_overlap_px=int(np.count_nonzero(
                                valid & (decode_mask(semantic["unknown_png"]) != 0))),
                            crossable_dash_overlap_px=int(np.count_nonzero(
                                valid & (decode_mask(semantic["dashed_png"]) != 0))),
                            crossable_solid_overlap_px=int(np.count_nonzero(valid & (
                                solid if solid is not None else decode_mask(semantic["solid_png"]) != 0))))
        metadata.update(status=result.reason, metrics=result.metrics)
        return metadata, result
