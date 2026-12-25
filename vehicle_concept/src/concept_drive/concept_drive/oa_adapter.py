"""Plan with Opti OA using the synchronized Concept B1.4 frames."""
from dataclasses import replace

import cv2
import numpy as np

from aiformula_frontend_demo.common import encode_mask
from aiformula_frontend_demo.oa_stage import OaStage
from aiformula_frontend_demo.semantic import CorridorExtractor, RULE_SET, green_surface
from concept_candidates.belief61515 import braking_branch
from concept_candidates.field_controls import (
    TRACKING_HEADROOM, forward_ceiling, forward_control, forward_request,
)
from concept_candidates.tracking import controller_record, first_lya_depth, tracking_request
from concept_control_gate.core import COMMAND_TIMEOUT
from concept_feasibility.response61515 import (
    inverse_yaw, physical_applied_command, physical_motor_enabled,
)
from concept_road.v3_model import BODY_HALF_WIDTH, DEFAULT_PARAMETERS
from concept_yolop.geometry import HEIGHT, REFERENCE_K
from optimization_oa.geometry import GroundCamera


FRAME = 'base_footprint'
VIEW_TOPIC = '/concept/view/camera'
CLEARANCE_M = .10
YAW_LIMIT = 1.55
# Concept already rectifies to its level, forward-facing reference image.
REFERENCE_CAMERA = dict(width=640, height=360, roi_top_ratio=.5,
                        projection=np.column_stack((REFERENCE_K, np.zeros(3))).tolist(),
                        origin=[0., 0., HEIGHT], rotation=[[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


def detection_layers(detections, shape):
    objects = {91: ('orange_cone_candidate', .50), 3: ('vehicle', .45), 1: ('human', .45)}
    obstacle = np.zeros(shape, np.uint8)
    boxes = []
    for rectangle, label, score in zip(detections['boxes'], detections['labels'], detections['scores']):
        if label not in objects:
            continue
        kind, threshold = objects[label]
        if score < threshold:
            continue
        x0, y0, x1, y1 = np.rint(rectangle).astype(int)
        x0, x1 = np.clip([x0, x1], 0, shape[1] - 1)
        y0, y1 = np.clip([y0, y1], 0, shape[0] - 1)
        if x1 <= x0 or y1 <= y0:
            continue
        cv2.rectangle(obstacle, (int(x0), int(y0)), (int(x1), int(y1)), 1, -1)
        boxes.append(dict(label=kind, score=float(score), xyxy=[int(x0), int(y0), int(x1), int(y1)]))
    return obstacle != 0, boxes


def band_observation(obs, path):
    """Check the held command using Concept's observed road and OA's selected corridor."""
    road = obs.road[obs.road[:, 0] <= path[-1, 0]].copy()
    observed = road[:, 0] >= path[0, 0]
    right = np.interp(road[observed, 0], path[:, 0], -path[:, 1])
    half_width = BODY_HALF_WIDTH + CLEARANCE_M
    road[observed, 1] = np.maximum(road[observed, 1], right - half_width)
    road[observed, 2] = np.minimum(road[observed, 2], right + half_width)
    empty = np.flatnonzero(road[:, 1] >= road[:, 2])
    if len(empty):
        road = road[:empty[0]]
    # Keep same-length heading for consumers of the frozen observation.
    return replace(obs, road=road, heading=obs.heading[:len(road)])


class ConceptOa:
    def __init__(self, controller, min_nonzero, lya_v_t):
        self.controller = controller
        self.min_nonzero = min_nonzero
        self.lya_v_t = lya_v_t
        self.camera = GroundCamera(**REFERENCE_CAMERA)
        self.extractor = CorridorExtractor(near=1., far=9.)
        self.planner = OaStage(
            width=2 * BODY_HALF_WIDTH, clearance=CLEARANCE_M, lookahead=4.5, origin_x=0.,
            straight_lookahead_m=3.5, curvature_rate_weight=.15, switch_cost=.28,
            refresh_interval_s=.60, direction_weight=.75, solid_crossing_weight=1.25,
            lane_keep_s=.85, max_strip_checks=500, detour_side_weight=5.,
            line_trend_weight=2.2, line_curvature_weight=4., early_detour_enabled=True,
        )
        self.last_command = np.zeros(2)
        self.stop_age = 0.
        self.view = None

    def step(self, image, road, lane, detections, obs, pose, capture_ns, pace, initial_ramp):
        if capture_ns is None:
            raise ValueError('Opti OA needs the Concept capture stamp')
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        green = green_surface(image, hsv, self.camera.roi_top_ratio)
        obstacles, boxes = detection_layers(detections, road.shape)
        blocked = green | obstacles
        (_, _, _, markings_masks, surface, _, _, _, _, markings) = self.extractor.extract(
            image, hsv, road, lane, blocked, self.camera, road, green)
        allowed = surface & ~blocked & (markings_masks['double_white'] == 0)
        allowed[:int(self.camera.height * self.camera.roi_top_ratio)] = False
        masks = dict(road=surface, drivable=allowed, green=green, obstacle=obstacles)
        for kind in ('double_white', 'solid', 'dashed', 'unknown'):
            masks[kind] = markings_masks[kind]
        semantic = dict(stamp_ns=int(capture_ns), body_frame=FRAME, calibration=REFERENCE_CAMERA,
                        boxes=boxes, markings=markings, rule_set=RULE_SET)
        semantic.update({name + '_png': encode_mask(mask) for name, mask in masks.items()})
        # RuntimeMap uses a right-positive lateral axis and yaw. OA is ROS left-positive.
        oa_pose = np.asarray(pose, dtype=float) * (1., -1., -1.)
        state, band = self.planner.step(semantic, oa_pose, history_pose=oa_pose,
                                        history_frame=('concept_start', FRAME))
        self.view = allowed, obstacles, state, band, self.planner.early.preview
        self.stop_age = self.stop_age + obs.dt if self.last_command[0] == 0. else 0.
        control = np.zeros(2)
        tracking = controller_record(self.controller, control, 'stop')
        note = state['status']
        path = np.asarray(state['path'], dtype=float).reshape(-1, 3)
        checked = (state['band_checked'] and state['status'] in ('full_band', 'limited_band')
                   and len(path) >= 2 and np.isfinite(path).all() and np.all(np.diff(path[:, 0]) > 0.))
        if checked:
            control, tracking, note = self.checked_command(path, obs, pace, initial_ramp, pose[2])
        self.last_command = control
        return dict(planner='opti_oa', oa_status=state['status'], oa_band_checked=bool(checked),
                    oa_metrics=state['metrics'], oa_preview_path=state.get('early_preview_path', []),
                    reason=note, command_native=control.tolist(), tracking_controller=tracking,
                    selected_path=(path[:, :2] * (1., -1.)).tolist() if checked else [])

    def checked_command(self, path, obs, pace, initial_ramp, heading):
        stop = np.zeros(2)
        stopped = controller_record(self.controller, stop, 'stop')

        def no_command(reason):
            return stop, stopped, reason

        depth, left = path[:, :2].T
        lya_start = first_lya_depth(depth[0], depth[-1])
        if self.controller == 'lya' and lya_start is None:
            return no_command('oa_lya_needs_three_points')
        if self.controller == 'pure_pursuit' and not depth[0] <= np.clip(1. + .7*obs.speed, 1.2, 3.) <= depth[-1]:
            return no_command('oa_pursuit_point_outside_band')
        checked_obs = band_observation(obs, path)
        if len(checked_obs.road) < 3:
            return no_command('oa_no_concept_road_support')

        physical = physical_motor_enabled()
        prior = physical_applied_command() if physical else self.last_command
        target = pace
        if physical:
            ceiling = forward_ceiling(obs.speed, obs.dt, pace, initial_reference=initial_ramp)
            target = forward_request(ceiling, self.min_nonzero, min(pace, max(0., obs.speed) + TRACKING_HEADROOM))
        target = forward_request(target, self.min_nonzero, pace)
        if target == 0.:
            return no_command('oa_speed_below_concept_floor')

        parameters = dict(DEFAULT_PARAMETERS, pace=pace, tracking_controller=self.controller,
                          min_nonzero_speed_mps=self.min_nonzero, forward_command_ceiling=target,
                          lya_v_t_mps=self.lya_v_t, lya_odom_heading_right_rad=heading)
        zero = np.zeros(1)
        capture = {}
        drive, desired = tracking_request(
            zero, zero, zero, np.array([obs.speed]), np.array([obs.yaw]), np.array([target]),
            None, None, None, None, parameters, lya_start, capture,
            path_lateral=lambda forward: np.interp(forward, depth, -left),
        )
        if physical:
            drive, steering = forward_control(
                desired, drive, np.array([obs.speed]), prior[1], obs.dt,
                previous_drive=min(prior[0], target),
            )
        else:
            slew = parameters['slew'] * obs.dt
            steering = inverse_yaw(desired, drive, current_yaw=np.array([obs.yaw]), dt=obs.dt,
                                   lower=max(-YAW_LIMIT, prior[1]-slew), upper=min(YAW_LIMIT, prior[1]+slew))
        if not np.isfinite([drive[0], steering[0]]).all() or drive[0] <= 0. or abs(steering[0]) > YAW_LIMIT:
            return no_command('oa_tracking_command_unavailable')
        command = np.array((drive[0], steering[0]))
        # Concept models the motion in 50 ms steps. After the gate's freshness
        # window expires, the physical gate releases both command axes.
        hold_steps = int(np.ceil(COMMAND_TIMEOUT / .05))
        command_sequence = np.zeros((1, hold_steps + 1, 2))
        command_sequence[0, :hold_steps] = command
        safe, _ = braking_branch(checked_obs, drive, steering, self.stop_age, uncertainty=1.,
                                 control_sequence=command_sequence)
        if not safe[0]:
            return no_command('oa_concept_braking_check_failed')
        tracking = controller_record(self.controller, command, 'candidate', (capture, [0]), 0)
        return command, tracking, 'oa_tracking_checked'

    def render(self, image):
        allowed, obstacles, state, result, early = self.view
        output = image.copy()
        overlay = [(allowed, (200, 110, 45), .13), (obstacles, (55, 85, 250), .55)]
        is_preview = not state['band_checked'] and early is not None
        if is_preview:
            overlay.append((early[1] != 0, (45, 210, 250), .62))
        if state['band_checked'] and result is not None:
            overlay.append((result.band != 0, (145, 220, 18), .55))
        for mask, color, alpha in overlay:
            output[mask] = (1. - alpha) * output[mask] + alpha * np.asarray(color)
        points = np.asarray(state.get('early_preview_path', []) if is_preview else state['path'])
        if len(points) > 1:
            uv, depth = self.camera.ground_to_image(points[:, :2])
            valid = (depth > .05) & np.isfinite(uv).all(axis=1) & (np.abs(uv) < 10000).all(axis=1)
            for index in np.flatnonzero(valid[:-1] & valid[1:]):
                a, b = np.rint(uv[index:index + 2]).astype(int)
                cv2.line(output, tuple(a), tuple(b), (235, 255, 240), 2, cv2.LINE_AA)
        caption = ('OA PREVIEW  ' if is_preview else 'OA  ') + state['status']
        cv2.putText(output, caption, (12, 24), cv2.FONT_HERSHEY_SIMPLEX,
                    .55, (235, 255, 240), 2, cv2.LINE_AA)
        return output
