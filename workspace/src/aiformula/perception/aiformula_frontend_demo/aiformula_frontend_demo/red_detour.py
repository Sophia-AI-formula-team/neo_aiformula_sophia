"""Closed-course bypass with a frozen approach axis and checked exit."""
from dataclasses import dataclass, replace
from itertools import product

import cv2
import numpy as np

from optimization_oa.planner import PlanResult

from .band_search import _checked_strip, _visible_stations


EXIT_HEADING_LIMIT = np.deg2rad(10.)
EXIT_LATERAL_LIMIT_M = .32
CONFIRM_FRAMES = 3
CONFIRM_GAP_NS = 800_000_000


def wrap(angle):
    return (angle+np.pi) % (2*np.pi)-np.pi


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def to_world(points, pose):
    return np.asarray(points) @ rotation(pose[2]).T + pose[:2]


def from_world(points, pose):
    return (np.asarray(points)-pose[:2]) @ rotation(pose[2])


def smoothstep(t):
    t = np.clip(t, 0., 1.)
    return t**3*(10.-15.*t+6.*t*t)


@dataclass(frozen=True)
class BypassRoute:
    side: int
    points: np.ndarray
    length: float
    gate_exit: float
    inside_station: float
    merge_end: float


class RedSignalGate:
    def __init__(self, trigger_m, max_trigger_m=12.):
        self.trigger_m = float(trigger_m)
        if not 4. <= self.trigger_m <= max_trigger_m:
            raise ValueError("invalid closed-course red signal trigger")
        self.votes = 0
        self.last_vote = None
        self.latched_pose = None
        self.signal = None
        self.completed_signal = None
        self.completion = None

    def _complete(self, **metrics):
        self.completed_signal = to_world(self.signal, self.latched_pose)
        self.completion = dict(red_exit_complete=True, **metrics)
        self.latched_pose = self.signal = self.last_vote = None
        self.votes = 0

    def _observe(self, signals, pose, stamp):
        if (pose is not None and self.completed_signal is not None and
                np.linalg.norm(pose[:2]-self.completed_signal) > 22.):
            self.completed_signal = None
        near = []
        for signal in signals:
            try:
                forward, lateral = float(signal["forward_m"]), float(signal["lateral_m"])
            except (KeyError, TypeError, ValueError):
                continue
            if np.isfinite((forward, lateral)).all() and .8 <= forward <= self.trigger_m and abs(lateral) <= 5.:
                if pose is not None and self.completed_signal is not None and np.linalg.norm(
                        to_world([forward, lateral], pose)-self.completed_signal) <= 2.:
                    continue
                near.append((forward, lateral))
        if not near:
            self.votes, self.last_vote = 0, None
            return None
        hit = np.asarray(min(near, key=lambda p: p[0]))
        if pose is None:
            return hit
        world = to_world(hit, pose)
        if (self.last_vote is not None and 0 < stamp-self.last_vote[0] <= CONFIRM_GAP_NS and
                np.linalg.norm(world-self.last_vote[1]) <= 1.35):
            self.votes += 1
        else:
            self.votes = 1
        self.last_vote = (stamp, world)
        if self.votes >= CONFIRM_FRAMES:
            self.latched_pose = pose.copy()
            self.signal = hit
        return hit

    def _gate_stations(self):
        return max(2.15, self.signal[0]-1.65), self.signal[0]+1.05

    def _gate_rectangles(self, half_width):
        start, end = self._gate_stations()
        sx, sy = self.signal
        return ((start, end, -half_width, half_width),
                (sx-.43, sx+.43, sy-.34, sy+.34))

    def _gate_mask(self, camera, pose, shape, *, half_width=1.02):
        gate = np.zeros(shape, np.uint8)
        for first, last, low, high in self._gate_rectangles(half_width):
            polygon = np.array([[first, low], [last, low], [last, high], [first, high]])
            body = from_world(to_world(polygon, self.latched_pose), pose)
            uv, depth = camera.ground_to_image(body)
            if np.isfinite(depth).all() and np.max(depth) > .06:
                # Clip near-plane portions in ego ground coordinates before projection.
                if np.min(depth) <= .06:
                    clipped = []
                    for index, point in enumerate(body):
                        before = index-1
                        if (depth[before] >= .06) != (depth[index] >= .06):
                            ratio = (.06-depth[before])/(depth[index]-depth[before])
                            clipped.append(body[before]+ratio*(point-body[before]))
                        if depth[index] >= .06:
                            clipped.append(point)
                    if len(clipped) < 3:
                        continue
                    uv, _ = camera.ground_to_image(clipped)
                if np.isfinite(uv).all():
                    cv2.fillPoly(gate, [np.rint(np.clip(uv, -8192., 8192.)).astype(np.int32)], 1)
        return gate != 0

    def _result(self, reason, allowed, gate=None):
        permitted = allowed if gate is None else allowed & ~gate
        result = PlanResult(reason, allowed=permitted, obstacles=~permitted,
                            band=np.zeros(allowed.shape, np.uint8))
        result.metrics.update(red_detour_active=self.latched_pose is not None, red_phase=reason,
                              red_gate_pixels=int(np.count_nonzero(gate)) if gate is not None else 0)
        return result

    def take_completion(self):
        completion = self.completion
        self.completion = None
        return completion


class RedDetour(RedSignalGate):
    def __init__(self, trigger_m=8.5, interior_side=0, interior_offset_m=1.65):
        super().__init__(trigger_m)
        self.interior_side = int(interior_side)
        self.interior_offset_m = float(interior_offset_m)
        if self.interior_side not in (-1, 0, 1) or not 1.55 <= self.interior_offset_m <= 5.5:
            raise ValueError("invalid closed-course red bypass settings")
        self.route = None
        self.exit_votes = 0
        self.candidates_by_side = {}

    def _candidates(self, config, side):
        gate_start, gate_end = self._gate_stations()
        minimum = self.interior_offset_m if side == self.interior_side else 1.55
        offsets = np.unique(np.r_[minimum, np.arange(1.75, 6.01, .35)])
        choices = []
        staged = side == self.interior_side
        for offset, start, settle, merge, deepen in product(
                offsets[offsets >= minimum], (0., .8, 1.6, 2.4),
                (.55, 1.45, 1.90) if staged else (-.25, .55),
                (3.5, 4.4, 5.1, 6.0), (0., 1.65) if staged else (0.,)):
            entry_end = gate_start+settle
            if entry_end-start < 2.35:
                continue
            inside_station = max(entry_end, gate_end+(1.25 if staged and not deepen else deepen))
            exit_start = inside_station+.28
            merge_end = exit_start+merge
            x = np.linspace(0., merge_end+8.0, int(np.ceil((merge_end+8.0)/.08))+1)
            approach_offset = min(offset, 2.65) if deepen else offset
            y = approach_offset*smoothstep((x-start)/(entry_end-start))
            if deepen:
                inside_start = max(entry_end, gate_start+.85)
                y += (offset-approach_offset)*smoothstep((x-inside_start)/(inside_station-inside_start))
            if staged and np.interp(self.signal[0]+.18, x, y) < minimum-.42:
                continue
            y = side*(y-offset*smoothstep((x-exit_start)/merge))
            slope = np.gradient(y, x, edge_order=2)
            curvature = np.gradient(slope, x, edge_order=2)/(1.+slope*slope)**1.5
            if np.max(np.abs(curvature)) > min(.70, config.max_curvature_inv_m):
                continue
            length = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
            # Shortest distance to the common merge station, excluding the straight tail.
            extra_length = length-(x[-1]-x[0])
            choices.append((merge_end+extra_length, BypassRoute(
                side, to_world(np.column_stack((x, y)), self.latched_pose),
                merge_end+extra_length, gate_end, inside_station, merge_end)))
        return [route for _, route in sorted(choices, key=lambda item: item[0])]

    def _check(self, camera, permitted, route, pose, config, near, minimum_end, try_short,
               prefix_only=False):
        local = from_world(route.points, pose)
        before = np.where(local[:, 0] <= near)[0]
        if not len(before):
            return None
        local = local[before[-1]:]
        if len(local) < 4 or np.any(np.diff(local[:, 0]) <= 1e-4):
            return None
        floor = max(minimum_end, near+1.55)
        end = min(local[-1, 0], floor if prefix_only else 17.)
        while end >= floor-1e-6:
            x = np.linspace(near, end, int(np.ceil((end-near)/.045))+1)
            reference = np.interp(x, local[:, 0], local[:, 1])
            if abs(reference[0]) > 1.6:
                return None
            anchored = reference-reference[0]*(1.-smoothstep((x-near)/1.75))
            options = [anchored] if abs(reference[0]) <= .35 else []
            # Follow the selected world route through the changing camera view,
            # with a checked join from today's actual car position and heading.
            options.extend(reference*smoothstep((x-near)/length)
                           for length in (1.8, 2.6, 3.4) if length < end-near-.25)
            for y in options:
                slope = np.gradient(y, x, edge_order=2)
                curvature = np.gradient(slope, x, edge_order=2)/(1.+slope*slope)**1.5
                if np.max(np.abs(curvature)) <= min(.90, config.max_curvature_inv_m):
                    check = _checked_strip(camera, permitted, x, y, slope, config)
                    if check is not None:
                        return check, curvature
            if not try_short or end <= floor+1e-6:
                break
            end = max(floor, end-.60)
        return None

    def _return_candidates(self, progress, lateral, heading_error, config):
        # Refit from the measured posture while holding the original exit
        # axis. Endpoint lateral position, heading and curvature are zero.
        derivative = np.tan(heading_error)
        for distance in (3.8, 4.5, 5.2, 6.0, 6.8, 7.6):
            merge_end = progress+distance
            x = np.linspace(progress, merge_end+8.0, int(np.ceil((distance+8.0)/.065))+1)
            t = np.clip((x-progress)/distance, 0., 1.)
            tangent = distance*derivative
            y = (lateral*(1.-smoothstep(t))+
                 tangent*(t-6.*t**3+8.*t**4-3.*t**5))
            slope = np.gradient(y, x, edge_order=2)
            curvature = np.gradient(slope, x, edge_order=2)/(1.+slope*slope)**1.5
            if np.max(np.abs(curvature)) <= min(.78, config.max_curvature_inv_m):
                yield BypassRoute(self.route.side, to_world(np.column_stack((x, y)), self.latched_pose),
                                  self.route.length, self.route.gate_exit,
                                  self.route.inside_station, merge_end)

    def _exit_heading_join(self, camera, permitted, config, near, lateral, heading_error):
        # Build a short forward arc in the current camera view before asking
        # the vehicle to follow the full return, which may lie out of view.
        target = np.clip(-heading_error-np.sign(lateral)*.28, -.75, .75)
        for end in (3.6, 3.15, 2.75, near+1.55):
            x = np.linspace(near, end, int(np.ceil((end-near)/.045))+1)
            for gain in (1., .8, .6, .4):
                heading = gain*target*smoothstep((x-near)/1.50)
                slope = np.tan(heading)
                y = np.r_[0., np.cumsum(.5*(slope[:-1]+slope[1:])*np.diff(x))]
                curvature = np.gradient(heading, x, edge_order=2)*np.cos(heading)
                if np.max(np.abs(curvature)) > min(.78, config.max_curvature_inv_m):
                    continue
                check = _checked_strip(camera, permitted, x, y, slope, config)
                if check is not None:
                    return check, curvature
        return None

    def step(self, camera, allowed, config, signals, pose, stamp, *, green=None, lane_guides=()):
        if self.latched_pose is None:
            hit = self._observe(signals, pose, stamp)
            if self.latched_pose is None:
                if hit is not None and (pose is None or hit[0] <= 4.5):
                    return self._result("red_wait_for_pose" if pose is None else "red_confirming", allowed)
                return None
        if pose is None:
            return self._result("red_wait_for_pose", allowed)
        progress, lateral = from_world(pose[:2], self.latched_pose)
        heading_error = float(wrap(pose[2]-self.latched_pose[2]))
        gate = self._gate_mask(camera, pose, allowed.shape)
        result = self._result("red_no_checked_route", allowed, gate)
        result.metrics.update(red_progress_m=float(progress), red_exit_lateral_m=float(lateral),
                              red_heading_error_rad=heading_error)
        near_options = _visible_stations(camera, config)
        if not len(near_options):
            return result
        near = near_options[0]
        candidate = None
        if self.route is None:
            checked_sides = []
            for side in (1, -1):
                if side not in self.candidates_by_side:
                    self.candidates_by_side[side] = self._candidates(config, side)
                for route in self.candidates_by_side[side]:
                    # Check entry through the side corridor, not just the part before the gate.
                    side_progress = from_world(to_world(
                        [route.inside_station+.15, 0.], self.latched_pose), pose)[0]
                    check = self._check(camera, result.allowed, route, pose, config, near,
                                        side_progress, try_short=False, prefix_only=True)
                    if check is not None:
                        checked_sides.append((route, check))
                        break
            result.metrics["red_checked_side_lengths_m"] = {
                "left" if route.side > 0 else "right": route.length for route, _ in checked_sides}
            valid = [item for item in checked_sides
                     if self.interior_side in (0, item[0].side)]
            if valid:
                self.route, prefix = min(valid, key=lambda item: item[0].length)
                candidate = self._check(camera, result.allowed, self.route, pose, config, near,
                                        prefix[0][0][-1, 0], try_short=True) or prefix
        else:
            candidate = self._check(camera, result.allowed, self.route, pose, config, near,
                                    near+1.55, try_short=True)
            if candidate is None and progress < self._gate_stations()[0]:
                for route in self.candidates_by_side[self.route.side]:
                    side_end = from_world(to_world(
                        [route.inside_station+.15, 0.], self.latched_pose), pose)[0]
                    check = self._check(camera, result.allowed, route, pose, config, near,
                                        side_end, try_short=True)
                    if check is not None:
                        self.route, candidate = route, check
                        result.metrics["red_same_side_replan"] = True
                        break
        close_to_merge = (self.route is not None and progress >= self.route.merge_end-.60 and
                          (abs(lateral) > EXIT_LATERAL_LIMIT_M or
                           (candidate is None and abs(heading_error) > EXIT_HEADING_LIMIT)))
        early_return = (self.route is not None and (candidate is None or candidate[0][0][-1, 0] < 3.65) and
                        progress >= self._gate_stations()[0]+.35 and self.route.side*lateral >= 1.5)
        if (early_return or close_to_merge) and abs(heading_error) <= .85:
            for route in self._return_candidates(progress, lateral, heading_error, config):
                check = self._check(camera, result.allowed, route, pose, config, near,
                                    near+3.3, try_short=True)
                if check is not None:
                    self.route, candidate = route, check
                    result.metrics["red_exit_replan"] = True
                    break
        heading_join = False
        if (self.route is not None and (candidate is None or candidate[0][0][-1, 0] < 3.2) and
                progress >= self._gate_stations()[0]+.35 and self.route.side*lateral >= 1.5):
            join = self._exit_heading_join(camera, result.allowed, config, near, lateral, heading_error)
            if join is not None:
                candidate, heading_join = join, True
        if self.route is None or candidate is None:
            self.exit_votes = 0
            if self.route is not None:
                result.metrics["red_side"] = self.route.side
            return result
        (result.path, result.center_uv, result.band), curvature = candidate
        enough_progress = progress >= self.route.merge_end-.15
        exit_aligned = (enough_progress and abs(lateral) <= EXIT_LATERAL_LIMIT_M and
                        abs(heading_error) <= EXIT_HEADING_LIMIT)
        self.exit_votes = self.exit_votes+1 if exit_aligned else 0
        phase = ("turn_to_exit" if heading_join else "enter" if progress < self._gate_stations()[0]
                 else "pass" if progress < self.route.gate_exit else "align_exit")
        result.reason = "red_bypass"
        near_path = result.path[result.path[:, 0] <= near+2.5]
        spare = 0.
        if len(near_path) >= 3:
            for margin in (.24, .10):
                if _checked_strip(camera, result.allowed, near_path[:, 0], near_path[:, 1],
                                  np.tan(near_path[:, 2]), replace(config, clearance_m=config.clearance_m+margin)):
                    spare = margin
                    break
        result.metrics.update(red_phase=phase, red_side=self.route.side, red_exit_target_m=self.route.merge_end,
                              red_exit_aligned=bool(exit_aligned), red_route_length_m=self.route.length,
                              verified_end_m=float(result.path[-1, 0]),
                              near_clearance_m=spare, max_curvature_inv_m=float(np.max(np.abs(curvature))),
                              path_update="safe_prefix" if heading_join or result.path[-1, 0] < 3.65 else "red_bypass")
        if self.exit_votes >= 2:
            self._complete(red_exit_heading_error_rad=heading_error,
                           red_exit_lateral_m=float(lateral), red_exit_side=self.route.side)
            self.route = None
            self.exit_votes = 0
            self.candidates_by_side.clear()
            return None
        return result
