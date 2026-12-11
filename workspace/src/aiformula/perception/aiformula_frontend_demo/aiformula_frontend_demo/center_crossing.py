"""Red-gate avoidance using bands searched in the current vehicle frame."""
from dataclasses import dataclass, replace

import numpy as np

from .band_search import _checked_strip, _visible_stations, heading_preference_cost, search_band
from .crossing_reachability import (
    LYA_CRAWL_CURVATURE_LIMIT, LYA_EFFICIENT_CURVATURE, LYA_EXCESS_CURVATURE_WEIGHT,
    assess_reachability, motion_from_poses,
)
from .directed_lap import DirectedLap
from .exit_direction import ExitDirection
from .exit_tracking import OdomExitTrack, same_exit_pavement, visible_free as _visible_free
from .red_detour import EXIT_HEADING_LIMIT, RedSignalGate, from_world, rotation, to_world, wrap
from .semantic_exit import semantic_branch_evidence
from .rolling_corridor import RollingCorridor


GATE_HALF_WIDTH_M = 5.
CALIBRATED_TURN_PHASES = ("seek_heading", "follow_heading", "merge")
GATE_START_BEFORE_SIGNAL_M = 3.4
GATE_END_BEFORE_SIGNAL_M = .65
ENTRY_SWITCH_CONFIRM_FRAMES = 3
ENTRY_SWITCH_MIN_CONTINUATION_M = 1.25
INTENT_CONFIRM_FRAMES = 2
BRANCH_ASSOCIATION_M = 3.
SIGNAL_CONFIRM_INTERVAL_NS = 800_000_000
MERGE_EXIT_AXIS_MAX_ERROR_RAD = .55
MERGE_EXIT_HEADING_WEIGHT = 12.
MERGE_EXIT_CURVATURE_LIMIT = .23
CORRIDOR_MAX_AGE_NS = 1_050_000_000
CORRIDOR_MAX_SHIFT_M = 2.6
CORRIDOR_CROSS_TRACK_M = .78
SEMANTIC_BRANCH_WEIGHT = 3.0
SEMANTIC_ALTERNATE_MIN_SCORE = .55
SEMANTIC_ALTERNATE_COST = 1.0


@dataclass(frozen=True)
class CorridorGuide:
    phase: str
    stamp: int
    pose: np.ndarray
    path: np.ndarray
    tail_world: np.ndarray
    yaw_world: float

    def in_frame(self, pose, stamp):
        shift = np.linalg.norm(pose[:2]-self.pose[:2])
        yaw_shift = float(wrap(self.pose[2]-pose[2]))
        if not 0 < stamp-self.stamp <= CORRIDOR_MAX_AGE_NS or shift > CORRIDOR_MAX_SHIFT_M or abs(yaw_shift) > .75:
            return None
        xy = from_world(to_world(self.path[:, :2], self.pose), pose)
        previous = None
        if np.all(np.diff(xy[:, 0]) > 1e-5):
            previous = np.column_stack((xy, wrap(self.path[:, 2]+yaw_shift)))
        return from_world(self.tail_world, pose), float(wrap(self.yaw_world-pose[2])), previous


def _openings(camera, allowed, width):
    """Find connected lateral mouths on either side in this image."""
    forward = np.arange(2.8, 13.01, .20)
    reach = max(3.4, 4.*width)
    goals = []
    for side in (1, -1):
        lateral = side*np.linspace(0., reach, 14)
        ground = np.stack(np.broadcast_arrays(forward[:, None], lateral), axis=-1)
        visible, free = _visible_free(camera, allowed, ground)
        edges = np.flatnonzero(np.diff(np.r_[False, free.all(axis=1), False]))
        for start, end in edges.reshape(-1, 2):
            if end-start < 9 or end == len(forward) or not visible[end, -1]:
                continue
            # A far edge in view distinguishes a junction opening from a
            # parallel lane continuing all the way along the image.
            if start > 0 and visible[start-1, -1]:
                station = .5*(forward[start]+forward[end-1])
            else:
                station = max(forward[start], forward[end-1]-2.6)
            goals.append((float(station), float(lateral[-1])))
    return goals


def _forward_sector(camera, permitted, config, preferred_yaw=0.):
    angles = np.deg2rad(np.arange(-48., 49., 8.))
    distances = np.arange(2.2, min(9., config.lookahead_m)+.01, .20)
    if len(distances) < 10:
        return None
    forward = np.column_stack((np.cos(angles), np.sin(angles)))
    normal = np.column_stack((-np.sin(angles), np.cos(angles)))
    half_width = config.vehicle_width_m/2+config.clearance_m
    cross = np.linspace(-half_width, half_width, 5)
    probes = forward[:, None, None, :]*distances[None, :, None, None] + normal[:, None, None, :]*cross[None, None, :, None]
    _, free = _visible_free(camera, permitted, probes)
    available = np.logical_and.accumulate(free.all(axis=2), axis=1).sum(axis=1)
    straight = len(angles)//2
    best = int(np.argmax(available - 4.*np.abs(wrap(angles-preferred_yaw))))
    if available[best] < max(available[straight]+4, 10):
        return None
    goal = forward[best]*min(distances[available[best]-1], 6.5)
    goal[1] = np.clip(goal[1], -3.4, 3.4)
    return tuple(map(float, goal))


def _arc_candidates(near, maximum, limit):
    """Integrate (x, y, yaw) by distance, independent of the viewing axis."""
    s = np.arange(0., maximum+2., .055)
    ds = s[1]-s[0]
    for bend in limit*np.array([0., .18, -.18, .28, -.28, .40, -.40, .55, -.55, .75, -.75, 1., -1.]):
        for lead in ((0.,) if bend == 0. else (0., .65, 1.25)):
            onset = np.clip((s-lead)/.65, 0., 1.)
            yaw = np.r_[0., np.cumsum(.5*(onset[:-1]+onset[1:])*bend*ds)]
            direction = .5*(yaw[:-1]+yaw[1:])
            x = near+np.r_[0., np.cumsum(np.cos(direction)*ds)]
            y = np.r_[0., np.cumsum(np.sin(direction)*ds)]
            # The current camera and LYA can use the forward-visible part
            # of a turn. A newly oriented view extends it on the next cycle.
            visible = (np.abs(yaw) <= np.deg2rad(74.)) & (x <= maximum)
            count = int(np.count_nonzero(np.logical_and.accumulate(visible)))
            if count > 3:
                yield x[:count], y[:count], yaw[:count], float(abs(bend))


def _curved_prefix(camera, permitted, config, current_end, heading, heading_weight,
                   *, turn_side=0., preferred_curvature=None):
    visible = _visible_stations(camera, config)
    if not len(visible):
        return None
    near = visible[0]
    floor = max(near+1.3, current_end+.30)
    maximum = min(config.lookahead_m, 7.0)
    profiles = list(_arc_candidates(near, maximum, min(.60, config.max_curvature_inv_m)))
    for end in np.arange(maximum-.20, floor-.001, -.40):
        choices = []
        for x, y, yaw, bend in profiles:
            count = int(np.searchsorted(x, end, side="right"))
            if count < 4 or x[count-1] < end-.09:
                continue
            if turn_side and turn_side*yaw[count-1] < .15:
                continue
            center, tangent = y[:count], np.tan(yaw[:count])
            checked = _checked_strip(camera, permitted, x[:count], center, tangent, config)
            if checked is not None:
                ds = np.hypot(np.diff(x[:count]), np.diff(center))
                energy = float(np.sum(np.diff(yaw[:count])**2/ds))
                length = float(ds.sum())
                cost = heading_weight*heading_preference_cost(x[:count], center, tangent, heading)
                turn_cost = 0.
                if preferred_curvature is not None:
                    excess = np.maximum(0., np.abs(np.diff(yaw[:count])/ds)-preferred_curvature)
                    turn_cost = LYA_EXCESS_CURVATURE_WEIGHT*float(np.sum(excess**2*ds))
                choices.append((length+config.smoothness_weight*energy+cost+turn_cost,
                                checked, bend, length, cost, turn_cost))
        if not choices:
            continue
        cost, checked, curvature, length, heading_cost, turn_cost = min(choices, key=lambda item: item[0])
        path = checked[0]
        spare = 0.
        for margin in (.32, .18, .08):
            if _checked_strip(camera, permitted, path[:, 0], path[:, 1], np.tan(path[:, 2]),
                              replace(config, clearance_m=config.clearance_m+margin)) is not None:
                spare = margin
                break
        return checked, dict(score=cost, verified_end_m=float(path[-1, 0]), near_clearance_m=spare,
                             max_curvature_inv_m=curvature, length_m=length, path_update="safe_prefix",
                             heading_preference_cost=float(heading_cost), turn_effort_cost=float(turn_cost),
                             red_curved_prefix=True)
    return None


def _junction_ahead(camera, permitted, heading, width, distance):
    """Look for an observed end to the through corridor in the saved direction."""
    x = np.arange(2.2, distance+.01, .20)
    y = np.linspace(-max(.9, width), max(.9, width), 9)
    grid = np.stack(np.broadcast_arrays(x[:, None], y), axis=-1) @ rotation(heading).T
    visible, road = _visible_free(camera, permitted, grid)
    blocked = visible.all(axis=1) & (road.sum(axis=1) <= 2)
    for index in range(4, len(x)-3):
        approach = road[max(0, index-9):index-1].sum(axis=1) >= 7
        if blocked[index:index+4].all() and np.count_nonzero(approach) >= 3:
            return float(x[index])
    return None


def _observed_exit_axis(camera, permitted, config):
    """Fit the axis from two observed asphalt boundaries around the vehicle."""
    # From the inside lane, the far border of the two-lane exit often
    # enters a frontal camera's field of view only farther down the road.
    x = np.arange(1.8, min(9.6, config.lookahead_m)+.01, .26)
    y = .12*np.arange(-70, 71)
    grid = np.stack(np.broadcast_arrays(x[:, None], y), axis=-1)
    visible, road = _visible_free(camera, permitted, grid)
    center = len(y)//2
    widths, midpoints, stations = [], [], []
    half_width = config.vehicle_width_m/2+config.clearance_m
    for station, known, free in zip(x, visible, road):
        if not free[center]:
            continue
        # Require three adjoining samples of a boundary instead of trusting
        # a single dark pixel from unresolved paint within the road.
        edge = np.convolve((known & ~free).astype(np.int8), np.ones(3, dtype=np.int8), mode="same") >= 3
        left = np.flatnonzero(edge[:center])
        right = np.flatnonzero(edge[center:])+center
        if not len(left) or not len(right):
            continue
        low, high = y[left[-1]+1], y[right[0]-1]
        if not .95 <= high-low <= 10.6 or max(low, -high) >= -half_width:
            continue
        stations.append(station)
        midpoints.append(.5*(low+high))
        widths.append(high-low)
    if len(stations) < 8 or stations[-1]-stations[0] < 2.8:
        return None
    slope, offset = np.polyfit(stations, midpoints, 1)
    residual = np.asarray(midpoints)-slope*np.asarray(stations)-offset
    if np.quantile(np.abs(residual), .82) > .35 or np.ptp(widths) > 1.9:
        return None
    half_road = .5*float(np.median(widths))
    if abs(offset)+half_width+.10 > half_road:
        return None
    return float(np.arctan(slope))


def _outer_green_axis(camera, permitted, green, interior_side):
    # Sample the physical outside edge. Internal paint cannot provide this cue.
    x = np.arange(1.8, 9.61, .26)
    distances = .12*np.arange(71)
    lateral = -interior_side*distances
    positions = np.stack(np.broadcast_arrays(x[:, None], lateral), axis=-1)
    _, asphalt = _visible_free(camera, permitted, positions)
    _, verge = _visible_free(camera, green, positions)
    edges = []
    for station, free, outside in zip(x, asphalt, verge):
        if not free[0]:
            continue
        adjacent = np.flatnonzero(outside[:-2] & outside[1:-1] & outside[2:])+1
        if len(adjacent) and adjacent[0] >= 4 and free[adjacent[0]-4:adjacent[0]-1].any():
            edges.append((station, lateral[adjacent[0]-1]+interior_side*.06))
    if len(edges) < 10:
        return None
    xx, yy = np.asarray(edges).T
    i, j = np.triu_indices(len(xx), 1)
    spread = xx[j]-xx[i]
    i, j = i[spread >= 2.6], j[spread >= 2.6]
    if not len(i):
        return None
    slope = (yy[j]-yy[i])/(xx[j]-xx[i])
    residual = np.abs(yy-(yy[i, None]+slope[:, None]*(xx-xx[i, None])))
    inlier = residual <= .16
    counts = inlier.sum(axis=1)
    best = int(np.lexsort((np.where(inlier, residual, 0.).sum(axis=1), -counts))[0])
    stable = inlier[best]
    if counts[best] < max(10, .65*len(xx)) or np.ptp(xx[stable]) < 3.:
        return None
    return float(np.arctan(np.polyfit(xx[stable], yy[stable], 1)[0]))


def _turn_advances(path, reference):
    improvement = abs(reference)-abs(wrap(reference-path[-1, 2]))
    lateral = np.sign(reference)*(path[-1, 1]-path[0, 1])
    return improvement >= .32 and lateral >= .45


def _rolling_mouth_evidence(camera, permitted, green, goal, half_width, *, direction=None, pose_yaw=0.):
    """Check lateral continuity beyond the opening, including its outer edge."""
    side = np.sign(goal[1])
    for yaw in side*np.deg2rad((70., 55., 90., 35.)):
        if direction is not None and not direction.compatible(float(wrap(pose_yaw+yaw))):
            continue
        cue = semantic_branch_evidence(camera, permitted, green, goal, yaw, side, half_width)
        if (cue["road_run_m"] >= 3.1 and cue["outer_green_run_m"] >= 1.5
                and cue["road_end"] != "blocked"):
            return cue
    return None


def _continuation(camera, permitted, config, endpoint, target_heading):
    distance = np.arange(.35, 3.4, .25)
    half = config.vehicle_width_m/2+config.clearance_m
    y = np.array([-half, 0., half])
    station = np.stack(np.broadcast_arrays(distance[:, None], y), axis=-1)
    angles = np.r_[endpoint[2], np.linspace(endpoint[2]-.7, endpoint[2]+.7, 9)]
    grids = np.stack([station @ rotation(angle).T + endpoint[:2] for angle in angles])
    _, free = _visible_free(camera, permitted, grids)
    reaches = .25*np.logical_and.accumulate(free.all(axis=2), axis=1).sum(axis=1)
    best = int(np.argmax(reaches-.5*np.abs(wrap(angles-endpoint[2]))+
                         .25*np.cos(angles-target_heading)))
    return float(reaches[best]), float(angles[best])


def _comparable_cost(result, config, full_horizon, heading, phase):
    path = result.path
    dx, dy = path[-1, :2]-path[0, :2]
    cost = result.metrics["score"] - config.length_weight*dx
    cost += .15*max(0., full_horizon-path[-1, 0])
    if phase == "merge":
        forward = dx*np.cos(heading)+dy*np.sin(heading)
        cost += 1.5*max(0., -forward)
    return cost


class CenterCrossing(RedSignalGate):
    def __init__(self, trigger_m=9.8, *, calibrated_turns=False,
                 hybrid=False, first_lap_wait=False, interior_side=1,
                 enforce_motion_reachability=True, trace_candidates=False, keep_corridor=False,
                 track_exit=False, track_exit_connectivity=False, seek_reanchor=False, semantic_exit=False,
                 rolling_corridor=False, independent_exit_direction=False):
        self.rolling = RollingCorridor() if rolling_corridor and hybrid else None
        self.exit_direction = ExitDirection() if independent_exit_direction and self.rolling is not None else None
        self.rolling_junction = None
        self.rolling_seek_axis = OdomExitTrack() if self.rolling is not None else None
        self.semantic_exit = semantic_exit
        self.track_exit_connectivity = track_exit_connectivity
        self.exit_track = OdomExitTrack() if track_exit and hybrid else None
        self.exit_mouth = None
        self.exit_mouth_evidence = None
        self.seek_track = OdomExitTrack() if seek_reanchor and hybrid else None
        self.seek_progress_start = None
        self.seek_stale = False
        self.seek_course_yaw = None
        self.entry_path_misses = 0
        self.keep_corridor = keep_corridor
        self.corridor_guide = None
        self.enforce_motion_reachability = enforce_motion_reachability
        self.trace_candidates = trace_candidates
        super().__init__(trigger_m, max_trigger_m=20.)
        self.calibrated_turns = calibrated_turns
        self.hybrid = hybrid
        self.first_lap_wait = first_lap_wait
        self.interior_side = 1 if interior_side >= 0 else -1
        self.lap = DirectedLap() if hybrid else None
        self.branch_world = None
        self.branch_observation = None
        self.branch_votes = 0
        self.branch_yaw = None
        self.green_votes = 0
        self.last_green_stamp = None
        self.wait_holding = False
        self.entry_confirmed = False
        self.entry_observation = None
        self.entry_votes = 0
        self.merge_yaw = None
        self.merge_side = self.interior_side
        self.phase = "approach"
        self.heading_votes = 0
        self.junction_votes = 0
        self.exit_votes = 0
        self.exit_axis_world = None
        self.exit_axis_position = None
        self.last_motion_observation = None
        self.aligned_position = None
        self.merge_position = None
        self.entry_side = 0.
        self.entry_switch_votes = 0

    def _gate_stations(self):
        station = float(self.signal[0])
        return max(0., station-GATE_START_BEFORE_SIGNAL_M), station-GATE_END_BEFORE_SIGNAL_M

    def _gate_rectangles(self, half_width):
        start, end = self._gate_stations()
        return ((start, end, -half_width, half_width),)

    def _start(self):
        if self.exit_direction is not None:
            self.exit_direction.clear()
        if self.rolling is not None:
            self.rolling.clear()
            self.rolling_junction = None
            self.rolling_seek_axis.samples.clear()
        if self.exit_track is not None:
            self.exit_track.samples.clear()
        self.exit_mouth = self.exit_mouth_evidence = None
        if self.seek_track is not None:
            self.seek_track.samples.clear()
        self.seek_progress_start = None
        self.seek_stale = False
        self.seek_course_yaw = None
        self.entry_path_misses = 0
        self.corridor_guide = None
        self.phase = "approach"
        self.heading_votes = self.junction_votes = self.exit_votes = 0
        self.aligned_position = self.merge_position = None
        self.exit_axis_world = self.exit_axis_position = None
        self.entry_side = 0.
        self.entry_switch_votes = 0
        self.branch_world = self.branch_observation = self.branch_yaw = None
        self.branch_votes = 0
        self.green_votes = 0
        self.last_green_stamp = None
        self.wait_holding = self.entry_confirmed = False
        self.entry_observation = None
        self.entry_votes = 0
        self.merge_yaw = None
        self.merge_side = self.interior_side

    def _green_release(self, greens, reds, pose, stamp):
        origin = to_world(self.signal, self.latched_pose)

        def same_head(observations):
            for obs in observations:
                try:
                    point = np.asarray([obs["forward_m"], obs["lateral_m"]], dtype=float)
                except (KeyError, TypeError, ValueError):
                    continue
                if np.isfinite(point).all() and np.linalg.norm(to_world(point, pose)-origin) <= 1.5:
                    return True
            return False

        if not same_head(greens) or same_head(reds):
            self.green_votes = 0
            self.last_green_stamp = None
            return False
        consecutive = self.last_green_stamp is not None and 0 < stamp-self.last_green_stamp <= SIGNAL_CONFIRM_INTERVAL_NS
        self.green_votes = self.green_votes+1 if consecutive else 1
        self.last_green_stamp = stamp
        if self.green_votes < 3:
            return False
        self.completed_signal = origin
        self.latched_pose = self.signal = self.last_vote = None
        self.votes = 0
        self.completion = dict(red_signal_released=True, red_lap_reference_ready=self.lap.ready)
        return True

    def _wait_route(self, camera, allowed, gate, config, available):
        permitted = allowed & ~gate
        if available > 2.65 and not self.wait_holding:
            horizon = min(config.lookahead_m, available-.25)
            if horizon >= config.min_lookahead_m:
                result = search_band(camera, permitted, replace(config, lookahead_m=horizon),
                                     max_strip_checks=80, heading_reference_rad=0., heading_weight=2.)
                if len(result.path):
                    result.reason = "red_approach_stop_line"
                    result.metrics.update(red_reachable_speed_m_s=.85, red_motion_reachable=True)
                    return result
        self.wait_holding = True
        return self._result("red_wait_for_green", allowed, gate)

    def _observe_goal(self, world_goal, previous, votes):
        if previous is None or np.linalg.norm(world_goal-previous) > BRANCH_ASSOCIATION_M:
            return world_goal.copy(), 1
        return .55*previous+.45*world_goal, votes+1

    def _intended_choice(self, choices, pose):
        if not choices:
            if self.branch_world is None:
                self.branch_observation, self.branch_votes = None, 0
            return []
        if self.phase == "merge" and self.lap.ready:
            choices = sorted(choices, key=lambda item: (item[1].metrics.get("red_downstream_advance_m") is None, item[0]))
        else:
            choices = sorted(choices, key=lambda item: item[0])
        best = choices[0]
        reach = best[1].metrics["red_branch_continuation_m"]
        if self.exit_track is not None and self.phase == "merge" and self.exit_mouth is None:
            if best[1].metrics.get("red_exit_detected_mouth"):
                self.exit_mouth_evidence = to_world(best[2], pose)
            if (self.branch_world is not None and self.exit_mouth_evidence is not None and
                    np.linalg.norm(self.exit_mouth_evidence-self.branch_world) <= BRANCH_ASSOCIATION_M):
                self.exit_mouth = self.exit_mouth_evidence.copy()
        if self.branch_world is None and reach >= ENTRY_SWITCH_MIN_CONTINUATION_M:
            if self.phase == "merge" and (self.lap.ready or self.semantic_exit) and self.merge_side != best[4]:
                self.merge_side = best[4]
                self.branch_observation, self.branch_votes = None, 0
            world_goal = to_world(best[2], pose)
            self.branch_observation, self.branch_votes = self._observe_goal(
                world_goal, self.branch_observation, self.branch_votes)
            if self.branch_votes >= INTENT_CONFIRM_FRAMES:
                self.branch_world = self.branch_observation.copy()
                if self.phase == "seek_heading":
                    self.branch_yaw = float(self.latched_pose[2])
                else:
                    yaw = best[1].metrics.get("red_downstream_yaw_rad")
                    fallback = self.merge_yaw+self.merge_side*np.pi/2
                    self.branch_yaw = float(wrap(fallback if yaw is None else yaw))
                    if (self.exit_track is not None and self.exit_mouth_evidence is not None and
                            np.linalg.norm(self.exit_mouth_evidence-self.branch_world) <= BRANCH_ASSOCIATION_M):
                        self.exit_mouth = self.exit_mouth_evidence.copy()
        elif self.branch_world is None:
            self.branch_observation, self.branch_votes = None, 0
        return [best]

    def _locked_recovery(self, camera, permitted, motion, pose, heading_weight, efficient_curvature, target_yaw):
        heading = float(wrap(target_yaw-pose[2]))
        side = np.sign(heading) if abs(heading) > .24 else 0.
        prefix = _curved_prefix(camera, permitted, motion, 0., heading, max(heading_weight, 8.),
                                turn_side=side, preferred_curvature=efficient_curvature)
        result = self._result("red_wait_for_branch", permitted)
        if prefix is not None:
            (result.path, result.center_uv, result.band), metrics = prefix
            result.metrics.update(metrics)
        else:
            result.metrics["red_branch_wait"] = True
        return result

    def _merge_turn_done(self, pose, heading):
        if not self.hybrid:
            return abs(heading) >= np.deg2rad(55.)
        return self.branch_world is not None and self.merge_side*wrap(pose[2]-self.merge_yaw) >= np.deg2rad(44.)

    def _aligned_exit_route(self, camera, permitted, config, axis):
        motion, options = self._route_options(config, "merge", axis)
        motion = replace(motion, lookahead_m=min(8., motion.lookahead_m),
                         max_curvature_inv_m=min(MERGE_EXIT_CURVATURE_LIMIT, motion.max_curvature_inv_m))
        options["heading_weight"] = MERGE_EXIT_HEADING_WEIGHT
        tangent = np.tan(axis)
        end = motion.lookahead_m
        target = (end, max(0., end-1.5)*tangent)
        result = search_band(camera, permitted, motion, forward_tangent=tangent,
                             terminal_target=target, **options)
        path = result.path
        if not len(path):
            return None
        tail = np.median(path[path[:, 0] >= path[-1, 0]-1.4, 2])
        near = np.interp(2.5, path[:, 0], path[:, 2])
        if abs(wrap(tail-axis)) > .15 or (abs(axis) > .05 and np.sign(axis)*near < .02):
            return None
        if path[-1, 0] < 4.8:
            result.metrics["path_update"] = "safe_prefix"
        result.metrics["red_exit_axis_guided"] = True
        return result

    def _entry_choices(self, choices, lateral):
        if not self.entry_side:
            return choices
        same_side = [choice for choice in choices if choice[4] == self.entry_side]
        if same_side:
            self.entry_switch_votes = 0
            return same_side
        # A single missing view cannot flip the selected entrance. A visible,
        # reachable alternative can take over before the vehicle has moved far across.
        alternatives = [choice for choice in choices if choice[4] == -self.entry_side and choice[3]
                        and choice[1].metrics["red_branch_continuation_m"] >= ENTRY_SWITCH_MIN_CONTINUATION_M]
        self.entry_switch_votes = self.entry_switch_votes+1 if alternatives and abs(lateral) < .8 else 0
        return alternatives if self.entry_switch_votes >= ENTRY_SWITCH_CONFIRM_FRAMES else []

    def _route_options(self, config, phase, heading):
        heading_weight = {"approach": .30, "enter_corridor": .30, "seek_heading": 9.,
                          "follow_heading": 6., "merge": .85}[phase]
        curvature_limit = LYA_CRAWL_CURVATURE_LIMIT if self.calibrated_turns else .60
        efficient_curvature = LYA_EFFICIENT_CURVATURE if self.calibrated_turns else None
        motion = replace(config, max_curvature_inv_m=min(curvature_limit, config.max_curvature_inv_m),
                         smoothness_weight=max(.80, config.smoothness_weight))
        options = dict(curvature_rate_weight=.24, max_strip_checks=180,
                       heading_reference_rad=heading, heading_weight=heading_weight,
                       lya_preferred_curvature=efficient_curvature)
        return motion, options

    def _opening_path(self, camera, permitted, motion, goal, options):
        horizon = np.clip(goal[0]+.35, motion.min_lookahead_m, motion.lookahead_m)
        local = search_band(camera, permitted, replace(motion, lookahead_m=horizon),
                            terminal_target=goal, **options)
        return local if len(local.path) and abs(local.path[-1, 1]-goal[1]) <= 1.65 else None

    def _downstream_exit(self, local, pose, reach, branch_axis):
        if reach < .75:
            return None
        look = local.path[-1, :2]+min(reach, 2.)*np.array([np.cos(branch_axis), np.sin(branch_axis)])
        return self.lap.match_downstream(to_world(self.signal, self.latched_pose), self.latched_pose[2],
                                         to_world(look, pose), float(wrap(branch_axis+pose[2])),
                                         fallback_anchor_xy=self.latched_pose[:2],
                                         fallback_anchor_advance_m=float(self.signal[0]))

    def _opposite_exit_visible(self, camera, permitted, config, pose, heading, mouths):
        motion, options = self._route_options(config, "merge", heading)
        for goal in mouths:
            local = self._opening_path(camera, permitted, motion, goal, options)
            if local is None or np.linalg.norm(local.path[-1, :2]-goal) > 1.05:
                continue
            reach, branch_axis = _continuation(camera, permitted, motion, local.path[-1], heading)
            if (reach >= ENTRY_SWITCH_MIN_CONTINUATION_M and
                    self._downstream_exit(local, pose, reach, branch_axis) is not None):
                return True
        return False

    def _same_corridor_route(self, camera, permitted, motion, options, guide, pose, stamp):
        context = guide.in_frame(pose, stamp) if guide is not None else None
        if context is None:
            return None
        tail, axis, previous = context
        if abs(axis) > 1.12:
            return None
        direction = np.array([np.cos(axis), np.sin(axis)])
        normal = np.array([-direction[1], direction[0]])
        x = min(motion.lookahead_m, 7.7, max(4.6, tail[0]+2.4))
        slope = np.tan(axis)
        if abs(slope) > .02:
            # A large forward projection turns into mostly lateral distance
            # while entering. Keep the target on the observed axis and shorten it.
            x = min(x, tail[0]+(3.55-np.sign(slope)*tail[1])/abs(slope))
        if x < motion.min_lookahead_m:
            return None
        target = tail + ((x-tail[0])/direction[0])*direction
        if abs(target[1]) > 4.2:
            return None
        settings = dict(options, max_strip_checks=64, heading_reference_rad=axis,
                        heading_weight=max(5., options["heading_weight"]), previous=previous,
                        switch_cost=2.4)
        result = search_band(camera, permitted, replace(motion, lookahead_m=x),
                             terminal_target=tuple(target), **settings)
        if not len(result.path):
            return None
        end = result.path[-1]
        progress = float((end[:2]-tail) @ direction)
        drift = float(abs((end[:2]-tail) @ normal))
        common = result.metrics.get("near_prefix_verified", False)
        # The freshly checked strip must either overlap the previous strip and
        # reach its outlet, or finish farther along the same observed outlet.
        if (drift > CORRIDOR_CROSS_TRACK_M or abs(wrap(end[2]-axis)) > .50 or
                progress < (-.65 if common else .20)):
            return None
        result.metrics.update(red_corridor_continued=True, red_corridor_progress_m=progress,
                              red_corridor_cross_track_m=drift, red_corridor_prior_overlap=bool(common),
                              red_corridor_scope=guide.phase)
        return result

    def _remember_corridor(self, result, goal, pose, stamp):
        if not self.keep_corridor or not len(result.path):
            return
        selected = goal is not None and result.metrics.get("red_branch_continuation_m", 0.) >= 1.25
        if selected and self.phase == "approach" and self.entry_confirmed:
            scope = "entry"
        elif selected and self.phase in ("seek_heading", "merge") and self.branch_world is not None:
            scope = self.phase
        elif result.metrics.get("red_corridor_continued"):
            guide = self.corridor_guide
            # Keep the original lateral anchor and direction for extrapolation.
            # Only the most recent verified curve and pose are refreshed.
            self.corridor_guide = replace(guide, stamp=stamp, pose=pose.copy(), path=result.path.copy())
            return
        else:
            return
        tail = result.path[-1, :2]
        axis = float(wrap(result.metrics["red_branch_axis_rad"]+pose[2]))
        self.corridor_guide = CorridorGuide(scope, stamp, pose.copy(), result.path.copy(), to_world(tail, pose), axis)

    def _rolling_route_cost(self, result, pose, stamp):
        match = self.rolling.association(result.path, pose, stamp)
        end = result.path[-1, 0]
        result.metrics["red_rolling_matched"] = bool(match and match.matched)
        if match is not None:
            result.metrics["red_rolling_overlap_m"] = match.overlap_m
            result.metrics["red_rolling_extension_m"] = match.extension_m
        # A short checked prefix is still legal, but it should not retain a
        # corridor preference as its useful horizon collapses.
        return -.95 if match and match.matched and end >= 4.1 else 0.

    def _remember_rolling_branch(self, result, goal, pose, stamp):
        self._rolling_route_cost(result, pose, stamp)
        if not self.rolling.remember(result.path, pose, stamp):
            return
        tail = result.path[-1]
        self.branch_world = to_world(tail[:2], pose)
        self.branch_yaw = float(wrap(pose[2]+result.metrics.get("red_branch_axis_rad", tail[2])))
        if self.phase != "merge" or goal is None or not result.metrics.get("red_exit_detected_mouth"):
            return
        mouth = to_world(goal, pose)
        if self.exit_mouth is None:
            self.exit_mouth = mouth
        elif (not result.metrics.get("red_rolling_matched")
              and result.metrics.get("red_rolling_outlet_evidence")
              and np.linalg.norm(mouth-self.exit_mouth) > BRANCH_ASSOCIATION_M):
            self.exit_mouth = mouth
            if self.exit_track is not None:
                self.exit_track.samples.clear()

    def _route(self, camera, allowed, permitted, config, pose, lateral, heading, motion_state,
               *, candidate_trace=None, stamp=None, green=None):
        phase = self.phase
        calibrated_motion = self.calibrated_turns and phase in CALIBRATED_TURN_PHASES
        motion, options = self._route_options(config, phase, heading)
        heading_weight = options["heading_weight"]
        efficient_curvature = options["lya_preferred_curvature"]
        goals = (_openings(camera, allowed, config.vehicle_width_m)
                 if phase in ("approach", "seek_heading", "merge") else [])
        observed_mouths = tuple(goals) if self.exit_track is not None and phase == "merge" else ()
        use_intent = self.hybrid and phase in ("seek_heading", "merge")
        rolling = self.rolling is not None and stamp is not None and phase in ("seek_heading", "follow_heading", "merge")
        odom_merge = use_intent and phase == "merge" and self.lap.ready
        rank_semantic = self.semantic_exit and use_intent and green is not None
        half_width = config.vehicle_width_m/2 + config.clearance_m
        merge_pose = np.r_[self.merge_position, self.merge_yaw] if odom_merge else None
        if use_intent and not rolling and self.branch_world is not None:
            remembered = from_world(self.branch_world, pose)
            if config.min_lookahead_m-.35 <= remembered[0] <= config.lookahead_m:
                goals.insert(0, tuple(map(float, remembered)))
        seed = None
        prior = self.rolling.in_frame(pose, stamp) if rolling else None
        turn_reference = heading
        if rolling and phase == "merge":
            reference = self.exit_direction.expected_axis() if self.exit_direction is not None else None
            if reference is None:
                reference = self.merge_yaw+self.merge_side*np.pi/2
            turn_reference = float(wrap(reference-pose[2]))
        if prior is not None and phase in ("seek_heading", "merge"):
            x, y, yaw = prior[-1]
            if motion.min_lookahead_m <= x <= config.lookahead_m and abs(y) <= 4.2 and abs(yaw) < 1.25:
                projected = (float(x), float(y))
                if all(np.linalg.norm(np.subtract(projected, goal)) >= .55 for goal in goals):
                    seed = projected
                    goals.insert(0, seed)
        if phase in ("seek_heading", "merge") or (phase == "approach" and abs(lateral) >= .4 and abs(heading) >= .16):
            preferred_yaw = heading if phase == "seek_heading" else 0.
            sector = _forward_sector(camera, permitted, config, preferred_yaw)
            if sector is not None:
                goals.append(sector)

        guide = self.corridor_guide if self.keep_corridor and stamp is not None else None
        clear_side = GATE_HALF_WIDTH_M+config.vehicle_width_m/2+config.clearance_m
        entry_continues = phase in ("approach", "enter_corridor") or (
            phase == "seek_heading" and self.branch_world is None and abs(lateral) <= clear_side+2.5)
        if guide is not None and guide.phase != phase and not (guide.phase == "entry" and entry_continues):
            guide = None
        if guide is not None and phase == "enter_corridor":
            continued = self._same_corridor_route(camera, permitted, motion, options, guide, pose, stamp)
            if continued is not None:
                return continued, None, heading_weight

        choices = []
        for goal in goals:
            world_goal = to_world(goal, pose)
            diagnostic = {}
            if candidate_trace is not None:
                diagnostic.update(goal_m=list(map(float, goal)), world_goal_m=world_goal.tolist(),
                                  decision="intent_filter")
                candidate_trace.append(diagnostic)
            if goal[0] > config.lookahead_m:
                if diagnostic:
                    diagnostic["decision"] = "outside_horizon"
                continue
            goal_lateral = from_world(world_goal, self.latched_pose)[1]
            choice_side = np.sign(goal_lateral)
            opposite_merge = False
            semantic_alternate = False
            if phase == "approach":
                required_side = self.interior_side if self.hybrid else np.sign(goal_lateral)
                if required_side*goal_lateral < .25:
                    continue
            if use_intent and not rolling:
                if self.branch_world is not None:
                    if np.linalg.norm(world_goal-self.branch_world) > BRANCH_ASSOCIATION_M:
                        continue
                elif odom_merge:
                    merge_lateral = from_world(world_goal, merge_pose)[1]
                    if abs(merge_lateral) < .65:
                        continue
                    choice_side = np.sign(merge_lateral)
                    opposite_merge = choice_side != self.interior_side
                    if not opposite_merge and goal[1]*self.interior_side < .65:
                        continue
                else:
                    expected_side = -self.interior_side if phase == "seek_heading" else self.interior_side
                    if goal[1]*expected_side < .65:
                        semantic_alternate = rank_semantic and goal[1]*expected_side <= -.65
                        if not semantic_alternate:
                            continue
                    if rank_semantic and phase == "merge":
                        choice_side = np.sign(goal[1])
            elif not rolling and phase == "seek_heading" and abs(lateral) >= .8 and lateral*goal_lateral < 0.:
                continue
            seeded = rolling and goal is seed
            settings = (dict(options, previous=prior, switch_cost=1.75, max_strip_checks=100)
                        if seeded else options)
            local = self._opening_path(camera, permitted, motion, goal, settings)
            if diagnostic:
                if rolling:
                    diagnostic["rolling_seed"] = seeded
                diagnostic["decision"] = "no_checked_band" if local is None else "branch_alignment_filter"
            if local is not None:
                if opposite_merge and np.linalg.norm(local.path[-1, :2]-goal) > 1.05:
                    continue
                if use_intent and not rolling and self.branch_world is not None and np.linalg.norm(goal) <= 4.25:
                    target_heading = float(wrap(self.branch_yaw-pose[2]))
                    remaining = abs(wrap(local.path[-1, 2]-target_heading))
                    if abs(target_heading) > .32 and remaining > abs(target_heading)-.12:
                        continue
                    if np.linalg.norm(local.path[-1, :2]-goal) > 1.05:
                        continue
                score = _comparable_cost(local, motion, config.lookahead_m, heading, phase)
                reach, branch_axis = _continuation(camera, permitted, motion, local.path[-1], heading)
                local.metrics.update(red_branch_continuation_m=reach, red_branch_axis_rad=branch_axis)
                if (goal in observed_mouths and reach >= ENTRY_SWITCH_MIN_CONTINUATION_M and
                        np.linalg.norm(local.path[-1, :2]-goal) <= 1.05):
                    local.metrics["red_exit_detected_mouth"] = True
                if phase == "approach":
                    # A complete-looking band can still point into a blind end.
                    score -= reach
                elif phase in ("seek_heading", "merge"):
                    score -= .45*reach
                hint = self._downstream_exit(local, pose, reach, branch_axis) if odom_merge else None
                if opposite_merge and (hint is None or reach < ENTRY_SWITCH_MIN_CONTINUATION_M):
                    continue
                if hint is not None:
                    score += .5*hint.score-2.
                    local.metrics.update(red_downstream_advance_m=hint.advance_m,
                                         red_downstream_yaw_rad=hint.yaw_rad)
                if phase == "seek_heading":
                    # Aim for the direction of the branch at the far end;
                    # early motion may still need to point across the gate.
                    branch_error = float(wrap((branch_axis if reach >= 1.25 else local.path[-1, 2])-heading))
                    score += 2.5*(1.-np.cos(branch_error))
                feasible = assess_reachability(local.path, motion_state, calibrated_turns=calibrated_motion).reachable
                if diagnostic:
                    diagnostic.update(geometry_score=float(score), reachable=bool(feasible),
                                      terminal_m=local.path[-1].tolist(), continuation_m=reach)
                if rank_semantic:
                    evidence = semantic_branch_evidence(camera, permitted, green, local.path[-1, :2],
                                                        branch_axis, self.interior_side, half_width)
                    local.metrics["red_semantic_branch"] = evidence
                    if diagnostic:
                        diagnostic.update(semantic=evidence, semantic_alternate=semantic_alternate)
                    if semantic_alternate:
                        follows_saved_heading = phase != "seek_heading" or abs(wrap(branch_axis-heading)) <= .55
                        if (not feasible or not follows_saved_heading or reach < ENTRY_SWITCH_MIN_CONTINUATION_M
                                or evidence["score"] < SEMANTIC_ALTERNATE_MIN_SCORE):
                            if diagnostic:
                                diagnostic["decision"] = "semantic_alternate_unconfirmed"
                            continue
                        score += SEMANTIC_ALTERNATE_COST
                    score -= SEMANTIC_BRANCH_WEIGHT * evidence["score"]
                if rolling:
                    score += self._rolling_route_cost(local, pose, stamp)
                    if seeded:
                        if not local.metrics["red_rolling_matched"]:
                            if diagnostic:
                                diagnostic["decision"] = "rolling_seed_mismatch"
                            continue
                        local.metrics["red_rolling_seed_rechecked"] = True
                    if phase == "seek_heading":
                        error = float(wrap(heading-local.path[-1, 2]))
                        score += 5.*(1.-np.cos(error))
                    if phase == "merge":
                        outlet = (_rolling_mouth_evidence(camera, permitted, green, goal, half_width,
                                                          direction=self.exit_direction, pose_yaw=pose[2])
                                  if goal in observed_mouths else None)
                        if outlet is not None:
                            local.metrics["red_rolling_outlet_evidence"] = outlet
                            score -= 2.8
                        score += 3.8*(1.-np.cos(branch_axis-turn_reference))
                    if diagnostic:
                        diagnostic["rolling_match"] = local.metrics["red_rolling_matched"]
                        diagnostic["outlet_evidence"] = bool(local.metrics.get("red_rolling_outlet_evidence"))
                choices.append((score, local, goal, feasible, choice_side))
                if diagnostic:
                    diagnostic.update(decision="eligible", score=float(score))

        if phase == "approach":
            choices = self._entry_choices(choices, lateral)
        if use_intent and not rolling:
            choices = self._intended_choice(choices, pose)
            target_yaw = self.branch_yaw
            if target_yaw is None and phase == "merge":
                target_yaw = float(wrap(self.merge_yaw+self.interior_side*np.pi/2))
            if target_yaw is not None and not choices:
                if guide is not None:
                    continued = self._same_corridor_route(camera, permitted, motion, options, guide, pose, stamp)
                    if continued is not None:
                        return continued, None, heading_weight
                result = self._locked_recovery(camera, permitted, motion, pose, heading_weight,
                                               efficient_curvature, target_yaw)
                return result, None, heading_weight
        if (guide is not None and not choices and phase in ("approach", "seek_heading")
                and guide.phase == "entry"):
            continued = self._same_corridor_route(camera, permitted, motion, options, guide, pose, stamp)
            if continued is not None:
                return continued, None, heading_weight
        opening_priority = phase == "approach" or (phase == "merge" and abs(heading) < .60) or use_intent
        if rolling or not opening_priority or not choices:
            direct = search_band(camera, permitted, motion, **options)
            if len(direct.path):
                score = _comparable_cost(direct, motion, config.lookahead_m, heading, phase)
                feasible = assess_reachability(direct.path, motion_state, calibrated_turns=calibrated_motion).reachable
                if rolling:
                    score += self._rolling_route_cost(direct, pose, stamp)
                    if phase == "seek_heading":
                        score += 5.*(1.-np.cos(wrap(heading-direct.path[-1, 2])))
                    if phase == "merge":
                        score += 3.8*(1.-np.cos(wrap(turn_reference-direct.path[-1, 2])))
                choices.append((score, direct, None, feasible, 0.))
        if rolling and phase in ("seek_heading", "merge") and abs(turn_reference) >= .52:
            advancing = [item for item in choices if _turn_advances(item[1].path, turn_reference)]
            if advancing:
                # Continue or brake for a checked maneuver before accepting
                # a straighter path that would carry the car past its opening.
                choices = advancing
                for _, item, _, _, _ in choices:
                    item.metrics["red_rolling_intent_progress"] = True
        if choices:
            best = min(choices, key=lambda item: item[0])
            # Wait for room to enter the selected branch at a lower speed;
            # taking the long through branch here can miss the turn entirely.
            ready = [item for item in choices if self.enforce_motion_reachability and item[3] and
                     (rolling or best[2] is None or item[2] is not None)]
            _, result, goal, _, _ = min(ready, key=lambda item: item[0]) if ready else best
        else:
            result = direct
            goal = None

        current_end = result.path[-1, 0] if len(result.path) else 0.
        entry_yaw = float(wrap(heading+self.entry_side*np.deg2rad(70.)))
        if phase == "approach" and goal is None and self.entry_side:
            # Search only new, full-width prefixes toward the remembered entrance.
            prefix = _curved_prefix(camera, permitted, motion, 0., entry_yaw, 6., turn_side=self.entry_side,
                                    preferred_curvature=efficient_curvature)
            if prefix is not None:
                (result.path, result.center_uv, result.band), metrics = prefix
                result.metrics.update(metrics)
            else:
                hold = self._result("red_wait_for_entry", permitted)
                hold.metrics["red_entry_wait"] = True
                return hold, None, heading_weight
            return result, None, heading_weight
        near_exit_heading = result.path[-1, 2] if len(result.path) else 0.
        seek_recovery = (phase == "seek_heading" and goal is None and abs(heading) > .45 and
                         np.sign(heading)*near_exit_heading < .20)
        if seek_recovery:
            corrective = _curved_prefix(camera, permitted, motion, 0., heading, heading_weight,
                                        preferred_curvature=efficient_curvature)
            if corrective is not None and np.sign(heading)*corrective[0][0][-1, 2] >= .20:
                (result.path, result.center_uv, result.band), metrics = corrective
                result.metrics.update(metrics)
                return result, goal, heading_weight
        if current_end < 3.5:
            locked = use_intent and not rolling and self.branch_yaw is not None
            reference = float(wrap(self.branch_yaw-pose[2])) if locked else heading
            side = np.sign(reference) if locked and abs(reference) > .24 else 0.
            prefix = _curved_prefix(camera, permitted, motion, current_end, reference, heading_weight,
                                    turn_side=side, preferred_curvature=efficient_curvature)
            if prefix is not None:
                replacement, metrics = prefix
                if not locked or abs(wrap(replacement[0][-1, 2]-reference)) <= abs(wrap(near_exit_heading-reference)):
                    result.path, result.center_uv, result.band = replacement
                    result.metrics.update(metrics)
                    if rolling:
                        goal = None
                        for name in ("red_branch_axis_rad", "red_branch_continuation_m",
                                     "red_exit_detected_mouth", "red_rolling_outlet_evidence",
                                     "red_rolling_seed_rechecked", "red_rolling_intent_progress"):
                            result.metrics.pop(name, None)
        return result, goal, heading_weight

    def _reobserve_seek(self, camera, permitted, config, result, goal, pose, stamp, heading):
        if self.branch_world is None or goal is not None:
            self.seek_progress_start = None
            self.seek_stale = False
            self.seek_track.samples.clear()
            return result, None
        branch_local = from_world(self.branch_world, pose)
        if branch_local[0] >= -2.5 or abs(heading) < np.deg2rad(28.):
            self.seek_progress_start = None
            return result, None

        if self.seek_progress_start is None:
            self.seek_progress_start = pose[:2].copy(), abs(heading)
        start, prior_error = self.seek_progress_start
        if np.linalg.norm(pose[:2]-start) >= 1.15:
            self.seek_stale = prior_error-abs(heading) < np.deg2rad(3.)
            self.seek_progress_start = pose[:2].copy(), abs(heading)
        if not self.seek_stale:
            return result, None
        result.metrics["red_seek_reanchor_triggered"] = True
        if not len(result.path) or result.path[-1, 0] < 2.5:
            return result, None

        motion, options = self._route_options(config, "seek_heading", heading)
        current_tail = float(np.median(result.path[result.path[:, 0] >= result.path[-1, 0]-1.4, 2]))
        observed_axis = _observed_exit_axis(camera, permitted, config)
        axis = current_tail if observed_axis is None else observed_axis
        if abs(axis) > .50 or abs(wrap(axis-heading)) > .66:
            self.seek_track.observe(pose, stamp, None)
            return result, None
        options.update(heading_reference_rad=axis, heading_weight=10., max_strip_checks=96)
        fresh = search_band(camera, permitted, motion, **options)
        path = fresh.path
        if not len(path) or path[-1, 0] < 4.8:
            return result, None
        shared = np.array([1.25, 1.8, 2.3])
        overlap_error = np.max(np.abs(np.interp(shared, path[:, 0], path[:, 1]) -
                                      np.interp(shared, result.path[:, 0], result.path[:, 1])))
        extension, tail_yaw = _continuation(camera, permitted, motion, path[-1], axis)
        if (overlap_error > .32 or extension < 1.25 or abs(wrap(tail_yaw-axis)) > .24 or
                abs(wrap(tail_yaw-heading)) > .66):
            return result, None
        track = self.seek_track.observe(pose, stamp, tail_yaw)
        if track is None:
            return result, None
        tracked_axis, samples = track
        fresh.metrics.update(red_seek_reanchor_triggered=True, red_seek_reanchor_samples=samples,
                             red_seek_reanchor_overlap_m=float(overlap_error),
                             red_seek_reanchor_axis_rad=tracked_axis)
        if samples < 2:
            result.metrics["red_seek_reanchor_samples"] = samples
            return result, None
        return fresh, tracked_axis

    def step(self, camera, allowed, config, signals, pose, stamp, *, green=None, signals_green=(), entry_paint=None):
        if pose is not None:
            if self.lap is not None:
                self.lap.observe(pose, stamp)
            motion_state = motion_from_poses(self.last_motion_observation, pose, stamp)
            self.last_motion_observation = (stamp, pose.copy())
        else:
            motion_state = None
            self.last_motion_observation = None
        if self.latched_pose is None:
            hit = self._observe(signals, pose, stamp)
            if self.latched_pose is None:
                if hit is not None and (pose is None or hit[0] <= 4.5):
                    return self._result("red_wait_for_pose" if pose is None else "red_confirming", allowed)
                return None
            self._start()
            if self.hybrid and self.first_lap_wait and not self.lap.ready:
                self.phase = "wait_signal"
        if pose is None:
            if self.exit_direction is not None:
                self.exit_direction.reset_motion()
            if self.rolling is not None:
                self.rolling.clear()
                self.rolling_junction = None
                self.rolling_seek_axis.samples.clear()
            self.corridor_guide = None
            if self.exit_track is not None:
                self.exit_track.samples.clear()
            self.heading_votes = self.junction_votes = self.exit_votes = 0
            self.exit_axis_world = self.exit_axis_position = None
            return self._result("red_wait_for_pose", allowed)

        if self.hybrid and self.phase in ("approach", "wait_signal"):
            if self._green_release(signals_green, signals, pose, stamp):
                return None
        gate = self._gate_mask(camera, pose, allowed.shape, half_width=GATE_HALF_WIDTH_M)
        permitted = allowed & ~gate
        longitudinal, lateral = from_world(pose[:2], self.latched_pose)
        heading = float(wrap(self.latched_pose[2]-pose[2]))
        clear_side = GATE_HALF_WIDTH_M+config.vehicle_width_m/2+config.clearance_m
        if self.phase == "approach" and (not self.hybrid or self.entry_confirmed) and abs(lateral) >= 2. and abs(heading) >= .52:
            self.phase = "enter_corridor"
        ready_to_cross = self.phase == "enter_corridor" or (not self.hybrid and self.phase == "approach")
        if ready_to_cross and abs(lateral) >= clear_side:
            self.phase = "seek_heading"

        if self.exit_direction is not None:
            self.exit_direction.observe_motion(pose, stamp)
            if self.phase in ("approach", "enter_corridor", "seek_heading"):
                self.exit_direction.observe_entry(pose, self.latched_pose, stamp)
            if self.phase == "follow_heading":
                self.exit_direction.observe_through(pose, stamp)

        junction = None
        follow_distance = 5. if self.hybrid else 1.6
        following = self.phase == "follow_heading" and np.linalg.norm(pose[:2]-self.aligned_position) >= follow_distance
        if following:
            follow_heading = heading if self.seek_course_yaw is None else float(wrap(self.seek_course_yaw-pose[2]))
            junction = _junction_ahead(camera, permitted, follow_heading, config.vehicle_width_m, config.lookahead_m)
        branch_mouths = _openings(camera, permitted, config.vehicle_width_m) if following else ()
        outlet_mouth = None
        if self.rolling is not None and following:
            half_width = config.vehicle_width_m/2+config.clearance_m
            mouth_limit = junction+.9 if junction else 8.
            if self.exit_direction is not None:
                mouth_limit = min(config.lookahead_m-.2, max(mouth_limit, 9.4))
            near_mouths = [goal for goal in branch_mouths if goal[0] <= mouth_limit]
            outlets = [(goal, cue) for goal in near_mouths
                       if (cue := _rolling_mouth_evidence(camera, permitted, green, goal, half_width,
                                                         direction=self.exit_direction, pose_yaw=pose[2]))]
            if outlets:
                outlet_mouth, _ = max(outlets, key=lambda item: item[1]["score"]+.22*(item[0][1]*self.interior_side > 0.))
            exit_visible = outlet_mouth is not None
        elif self.hybrid:
            near_mouths = [(x, y) for x, y in branch_mouths if x <= (junction+.9 if junction else 7.5)]
            exit_visible = any(y*self.interior_side >= .65 for _, y in near_mouths)
            if not exit_visible and self.lap.ready:
                opposite_mouths = [goal for goal in near_mouths if goal[1]*self.interior_side <= -.65]
                if opposite_mouths:
                    exit_visible = self._opposite_exit_visible(camera, permitted, config, pose, heading, opposite_mouths)
        else:
            exit_visible = junction is not None and any(x <= junction+.6 for x, _ in branch_mouths)
        if outlet_mouth is not None:
            world_mouth = to_world(outlet_mouth, pose)
            if (self.rolling_junction is not None and
                    np.sign(outlet_mouth[1]) == self.rolling_junction[0]):
                side, world, last_pose, last_stamp = self.rolling_junction
                if stamp-last_stamp <= 900_000_000 and np.linalg.norm(world_mouth-world) <= 2.5:
                    if np.linalg.norm(pose[:2]-last_pose) >= .10:
                        self.junction_votes += 1
                        self.rolling_junction = side, world_mouth, pose[:2].copy(), stamp
                else:
                    self.rolling_junction = None
            if self.rolling_junction is None or np.sign(outlet_mouth[1]) != self.rolling_junction[0]:
                self.junction_votes = 1
                self.rolling_junction = np.sign(outlet_mouth[1]), world_mouth, pose[:2].copy(), stamp
        else:
            self.junction_votes = self.junction_votes+1 if exit_visible else 0
            if self.rolling is not None:
                self.rolling_junction = None
        if self.junction_votes >= 3:
            self.phase = "merge"
            self.merge_position = pose[:2].copy()
            self.merge_yaw = float(pose[2])
            self.merge_side = self.interior_side if outlet_mouth is None else np.sign(outlet_mouth[1])
            if outlet_mouth is not None:
                self.exit_mouth = to_world(outlet_mouth, pose)
            self.branch_world = self.branch_observation = self.branch_yaw = None
            self.branch_votes = 0

        gate_start, gate_end = self._gate_stations()
        available = gate_start-longitudinal
        axis = aligned_exit = None
        axis_source = None
        tracked_samples = 0
        tracked_progress = tracked_cross_track = None
        merge_departed = False
        direction_observation = None
        if self.phase == "merge":
            gate_distance = np.hypot(longitudinal-np.clip(longitudinal, gate_start, gate_end),
                                     max(0., abs(lateral)-GATE_HALF_WIDTH_M))
            travelled = np.linalg.norm(pose[:2]-self.merge_position)
            merge_departed = travelled >= 2.0 and gate_distance >= 3.5
            axis = _observed_exit_axis(camera, permitted, config)
            if self.exit_track is not None:
                observed = axis
                if observed is not None:
                    axis_source = "bilateral"
                elif green is not None:
                    observed = _outer_green_axis(camera, permitted, green, self.interior_side)
                    if observed is not None:
                        axis_source = "outer_green"
                axis = None
                if observed is not None and self.exit_direction is not None:
                    direction_observation = float(wrap(observed+pose[2]))
                    if not self.exit_direction.compatible(direction_observation):
                        observed = axis_source = None
                if self.exit_mouth is not None and self.branch_yaw is not None:
                    if (self.rolling is None and observed is not None and
                            abs(wrap(observed+pose[2]-self.branch_yaw)) > MERGE_EXIT_AXIS_MAX_ERROR_RAD):
                        observed = axis_source = None
                    track = self.exit_track.observe(pose, stamp, observed)
                    if track is not None:
                        axis, tracked_samples = track
                        direction = np.array([np.cos(axis+pose[2]), np.sin(axis+pose[2])])
                        move = pose[:2]-self.exit_mouth
                        tracked_progress = float(move @ direction)
                        tracked_cross_track = float(abs(move @ np.array([-direction[1], direction[0]])))
            if (self.hybrid and merge_departed and self._merge_turn_done(pose, heading)
                    and axis is not None and abs(axis) <= MERGE_EXIT_AXIS_MAX_ERROR_RAD
                    and (self.rolling is not None or
                         abs(wrap(axis+pose[2]-self.branch_yaw)) <= MERGE_EXIT_AXIS_MAX_ERROR_RAD)):
                aligned_exit = self._aligned_exit_route(camera, permitted, config, axis)
        if self.hybrid and self.phase == "approach" and not self.entry_confirmed:
            speed = motion_state.speed if motion_state is not None else 0.
            if available <= max(3.3, 1.1+.30*speed+speed**2/1.3):
                self.phase = "wait_signal"
        candidate_trace = [] if self.trace_candidates or self.semantic_exit or self.rolling is not None else None
        at_gate = self.phase == "approach" and longitudinal >= gate_start
        if self.phase == "wait_signal":
            result, goal, heading_weight = self._wait_route(camera, allowed, gate, config, available), None, .30
        elif at_gate:
            result, goal, heading_weight = self._result("red_stop_at_gate", allowed, gate), None, .30
        elif aligned_exit is not None:
            result, goal, heading_weight = aligned_exit, None, MERGE_EXIT_HEADING_WEIGHT
        else:
            route_heading = heading
            if self.phase == "follow_heading" and self.seek_course_yaw is not None:
                route_heading = float(wrap(self.seek_course_yaw-pose[2]))
            result, goal, heading_weight = self._route(camera, allowed, permitted, config, pose, lateral,
                                                        route_heading, motion_state,
                                                        candidate_trace=candidate_trace, stamp=stamp,
                                                        **({"green": green} if self.semantic_exit or self.rolling is not None else {}))
        if self.phase == "enter_corridor" and not len(result.path):
            self.entry_path_misses += 1
            if entry_paint is not None and self.entry_path_misses >= 3:
                repair = entry_paint() & ~gate
                if repair.any():
                    recovered, recovered_goal, recovered_weight = self._route(
                        camera, allowed | repair, permitted | repair, config, pose, lateral, heading,
                        motion_state, stamp=stamp)
                    if len(recovered.path):
                        result, goal, heading_weight = recovered, recovered_goal, recovered_weight
                        result.metrics["red_entry_paint_recovered_px"] = int(np.count_nonzero(repair))
        else:
            self.entry_path_misses = 0
        seek_axis = None
        if self.seek_track is not None and self.phase == "seek_heading":
            result, seek_axis = self._reobserve_seek(camera, permitted, config, result, goal, pose, stamp, heading)
        if candidate_trace is not None:
            result.metrics["red_route_candidates"] = candidate_trace
        if self.phase == "approach" and goal is not None:
            world_goal = to_world(goal, pose)
            self.entry_side = np.sign(from_world(world_goal, self.latched_pose)[1])
            self.entry_switch_votes = 0
            if self.hybrid and result.metrics.get("red_branch_continuation_m", 0.) >= 1.25:
                self.entry_observation, self.entry_votes = self._observe_goal(world_goal, self.entry_observation,
                                                                             self.entry_votes)
                self.entry_confirmed |= self.entry_votes >= INTENT_CONFIRM_FRAMES
        elif self.hybrid and self.phase == "approach" and not self.entry_confirmed:
            self.entry_observation, self.entry_votes = None, 0
        self._remember_corridor(result, goal, pose, stamp)
        terminal_yaw = float(result.path[-1, 2]) if len(result.path) else 0.
        turn_preview = (goal is not None or result.metrics.get("red_curved_prefix", False) or
                        (aligned_exit is not None and abs(terminal_yaw) > .05) or
                        (self.phase == "seek_heading" and abs(heading) > .45 and
                         np.sign(heading)*terminal_yaw > .20))
        calibrated_motion = self.calibrated_turns and self.phase in CALIBRATED_TURN_PHASES
        result.metrics.update(red_detour_active=True, red_detour_layout="center", red_phase=self.phase,
                              red_turn_preview=bool(turn_preview), red_turn_direction=int(np.sign(terminal_yaw)),
                              red_gate_pixels=int(np.count_nonzero(gate)), red_local_goal_m=goal,
                              red_current_frame_search=True, red_saved_heading_error_rad=heading,
                              red_heading_weight=heading_weight, red_exit_junction_m=junction,
                              red_gate_start_ahead_m=gate_start-longitudinal,
                              red_gate_end_ahead_m=gate_end-longitudinal,
                              red_entry_side=int(self.entry_side), red_entry_switch_votes=self.entry_switch_votes,
                              red_exit_opening_seen=bool(exit_visible), red_use_lya_sweep=calibrated_motion)
        if self.hybrid:
            result.metrics.update(red_center_hybrid=True, red_lap_reference_ready=self.lap.ready,
                                  red_lap_reference_length_m=self.lap.length_m,
                                  red_entry_confirmed=self.entry_confirmed, red_branch_votes=self.branch_votes,
                                  red_maneuver_committed=bool(self.branch_world is not None),
                                  red_committed_branch_world_m=(self.branch_world.tolist() if self.branch_world is not None else None),
                                  red_waiting_for_green=self.phase == "wait_signal", red_green_votes=self.green_votes)
        direction_confirmed = self.exit_direction is None
        if self.exit_direction is not None:
            expected = self.exit_direction.expected_axis()
            result.metrics.update(red_exit_intent_axis_rad=expected,
                                  red_exit_intent_entry_side=self.exit_direction.entry_sign,
                                  red_exit_intent_through_axis_rad=self.exit_direction.through_axis)
            if self.phase == "merge":
                fresh_axis = float(wrap(axis+pose[2])) if axis is not None and axis_source is not None else None
                decision = self.exit_direction.verdict(fresh_axis, pose, stamp)
                result.metrics["red_exit_independent_direction"] = decision
                result.metrics["red_exit_observed_world_axis_rad"] = direction_observation
                direction_confirmed = decision["confirmed"]
        if self.exit_track is not None and self.phase == "merge":
            result.metrics.update(red_exit_track_samples=tracked_samples, red_exit_track_axis_source=axis_source,
                                  red_exit_track_progress_m=tracked_progress,
                                  red_exit_track_cross_track_m=tracked_cross_track,
                                  red_exit_track_mouth_world_m=(self.exit_mouth.tolist()
                                                               if self.exit_mouth is not None else None))
        if not len(result.path):
            self.heading_votes = self.exit_votes = 0
            self.exit_axis_world = self.exit_axis_position = None
            if not at_gate and self.phase != "wait_signal" and not (result.metrics.get("red_entry_wait") or
                                                                   result.metrics.get("red_branch_wait")):
                result.reason = "red_center_no_checked_path"
            return result

        if self.phase == "wait_signal":
            return result
        result.reason = "red_center_local"
        reach = assess_reachability(result.path, motion_state, calibrated_turns=calibrated_motion)
        result.metrics.update(red_motion_observed=motion_state is not None,
                              red_motion_reachable=bool(reach.reachable and motion_state is not None),
                              red_reachable_speed_m_s=reach.speed_limit,
                              red_motion_yaw_limit_rad_s=reach.requested_yaw_rate)
        end = result.path[-1, 0]
        if self.rolling is not None and reach.reachable and self.phase in ("seek_heading", "follow_heading", "merge"):
            self._remember_rolling_branch(result, goal, pose, stamp)
        if end-result.path[0, 0] < 2.75:
            result.metrics["path_update"] = "safe_prefix"
        exit_error = float(np.median(result.path[result.path[:, 0] >= end-1.4, 2]))
        result.metrics["red_local_exit_heading_error_rad"] = exit_error

        if self.rolling_seek_axis is not None and self.phase == "seek_heading":
            observed = None
            if end >= 4.8 and reach.reachable and abs(heading) <= .88:
                road_axis = _observed_exit_axis(camera, permitted, config)
                if (road_axis is not None and abs(wrap(road_axis-heading)) <= .68
                        and abs(wrap(road_axis-exit_error)) <= .30):
                    observed = road_axis
            track = self.rolling_seek_axis.observe(pose, stamp, observed)
            if observed is not None and track is not None and track[1] >= 2:
                seek_axis = track[0]
                result.metrics["red_rolling_seek_observed_axis_rad"] = seek_axis
        restore_axis = heading if seek_axis is None else seek_axis
        reanchor_reachable = seek_axis is None or (motion_state is not None and reach.reachable)
        restored = (self.phase == "seek_heading" and (not self.hybrid or self.branch_world is not None) and
                    reanchor_reachable and abs(lateral) >= clear_side and end >= 4.5 and
                    abs(restore_axis) <= np.deg2rad(23.) and abs(wrap(restore_axis-exit_error)) <= np.deg2rad(27.))
        self.heading_votes = self.heading_votes+1 if restored else 0
        if self.heading_votes >= 2:
            if seek_axis is not None:
                self.seek_course_yaw = float(wrap(pose[2]+seek_axis))
                result.metrics["red_seek_reanchor_committed"] = True
            self.phase = "follow_heading"
            self.corridor_guide = None
            self.aligned_position = pose[:2].copy()
            if self.hybrid:
                self.branch_world = self.branch_observation = self.branch_yaw = None
                self.branch_votes = 0

        if self.exit_track is not None and self.phase == "merge":
            evidence = (axis is not None and axis_source is not None and
                        tracked_samples >= (3 if self.rolling is not None else 2) and
                        tracked_progress is not None and tracked_progress >= .70 and
                        (self.track_exit_connectivity or tracked_cross_track <= 2.4))
            if (evidence and direction_confirmed and aligned_exit is result and merge_departed and motion_state is not None and
                    reach.reachable and abs(axis) <= .22 and end >= 4.8):
                if self.track_exit_connectivity:
                    connected = same_exit_pavement(
                        camera, permitted, result.path, from_world(self.exit_mouth, pose), axis,
                        config.vehicle_width_m/2+config.clearance_m)
                    result.metrics["red_exit_track_connected"] = connected
                    if not connected:
                        return result
                # Try the shared normal search against the full current mask before releasing the turn.
                normal_plan = search_band(camera, permitted, config, max_strip_checks=72)
                ordinary = normal_plan.path
                if len(ordinary) and ordinary[-1, 0] >= 4.8:
                    stations = np.array([1.5, 2.5, 4.])
                    disagreement = np.max(np.abs(np.interp(stations, ordinary[:, 0], ordinary[:, 1]) -
                                                  np.interp(stations, result.path[:, 0], result.path[:, 1])))
                    heading_error = abs(wrap(float(np.median(ordinary[ordinary[:, 0] >= 3.5, 2]))-axis))
                    if self.rolling is not None:
                        result.metrics.update(red_rolling_handoff_delta_m=float(disagreement),
                                              red_rolling_handoff_delta_rad=float(heading_error))
                    if disagreement <= .32 and heading_error <= .22:
                        self._complete(red_exit_heading_error_rad=axis, red_exit_layout="center",
                                       red_exit_handoff_mode=("independently_verified_outlet" if self.exit_direction is not None else
                                                              "rolling_connected_outlet" if self.rolling is not None else
                                                              "tracked_connected_outlet" if self.track_exit_connectivity
                                                              else "tracked_outlet"),
                                       red_exit_track_samples=tracked_samples,
                                       red_exit_track_axis_source=axis_source,
                                       red_exit_track_progress_m=tracked_progress,
                                       red_exit_track_cross_track_m=tracked_cross_track,
                                       red_exit_track_connected=result.metrics.get("red_exit_track_connected"),
                                       **({"red_exit_independent_direction": result.metrics["red_exit_independent_direction"]}
                                          if self.exit_direction is not None else {}))
                        return None
                result.metrics["red_exit_track_normal_trial_failed"] = True
        elif self.phase == "merge" and self.exit_direction is None:
            # Require the same independently observed road axis across
            # frames, a completed large heading change and remaining room.
            measured_axis = None if axis is None else float(wrap(axis+pose[2]))
            consistent = (self.exit_axis_world is None or measured_axis is None or
                          abs(wrap(measured_axis-self.exit_axis_world)) <= np.deg2rad(9.))
            aligned = (axis is not None and motion_state is not None and
                       (reach.reachable or not self.enforce_motion_reachability) and merge_departed and
                       end >= 4.8 and self._merge_turn_done(pose, heading) and abs(axis) <= EXIT_HEADING_LIMIT and
                       abs(wrap(exit_error-axis)) <= np.deg2rad(13.) and
                       result.metrics["max_curvature_inv_m"] <= MERGE_EXIT_CURVATURE_LIMIT)
            if aligned:
                if not self.exit_votes or not consistent:
                    self.exit_axis_position = pose[:2].copy()
                self.exit_votes = self.exit_votes+1 if consistent else 1
                self.exit_axis_world = measured_axis
                direction = np.array([np.cos(measured_axis), np.sin(measured_axis)])
                exit_advance = float((pose[:2]-self.exit_axis_position) @ direction)
            else:
                self.exit_votes = 0
                self.exit_axis_world = self.exit_axis_position = None
                exit_advance = 0.
            result.metrics.update(red_exit_axis_error_rad=axis, red_exit_confirm_frames=self.exit_votes,
                                  red_exit_confirmed_advance_m=exit_advance)
            if self.exit_votes >= 3 and exit_advance >= .35:
                self._complete(red_exit_heading_error_rad=axis, red_exit_layout="center")
                self.exit_votes = 0
                return None
        return result
