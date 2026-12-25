"""Keep a stable camera-derived passing side while an obstacle is ahead."""
from dataclasses import dataclass

import numpy as np


CLEAR_FRAMES = 3
TRACK_TIMEOUT_NS = 900_000_000
NEAR_COMMITTED_TIMEOUT_NS = 3_000_000_000
TRACK_GATE_M = 1.25
SIDE_DEADBAND_M = .15
PASS_BUFFER_M = .25
MIN_SWITCH_DISTANCE_M = 2.5


@dataclass(frozen=True)
class Detour:
    forward: float
    lateral: float
    side: int
    weight: float
    locked: bool
    lateral_speed: float = 0.
    sweep_speed: float = 0.

    def sides(self, stations, offsets):
        sides = np.zeros(len(offsets), dtype=np.int8)
        if stations[-1] < self.forward + PASS_BUFFER_M:
            return sides
        relative = self._offset_at(stations, offsets, self.forward)-self.lateral
        sides[relative > SIDE_DEADBAND_M] = 1
        sides[relative < -SIDE_DEADBAND_M] = -1
        return sides

    @staticmethod
    def _offset_at(stations, offsets, distance):
        upper = np.searchsorted(stations, distance)
        if upper <= 0:
            return offsets[:, 0]
        if upper >= len(stations):
            return offsets[:, -1]
        lower = upper - 1
        fraction = (distance-stations[lower])/(stations[upper]-stations[lower])
        return (1.-fraction)*offsets[:, lower] + fraction*offsets[:, upper]

    @property
    def moving(self):
        return self.sweep_speed >= .18

    @property
    def desired_gap(self):
        # Allow room for a recently observed lateral sweep, including a reversal.
        return .98 + min(.52, 1.2*self.sweep_speed)

    def motion_cost(self, stations, offsets, sides):
        cost = np.zeros(len(offsets))
        if not self.moving or self.forward < stations[0]:
            return cost
        for distance, weight in ((self.forward-1.7, 2.2), (self.forward, 3.8)):
            relative = self._offset_at(stations, offsets, distance)-self.lateral
            gap = relative*sides
            cost += np.where(sides != 0, weight*np.maximum(0., self.desired_gap-gap)**2, 0.)
        return cost

    def motion_seeds(self, stations, offsets):
        if not self.moving or not stations[0]+1.4 < self.forward < stations[-1]-.25:
            return None
        ramp = np.clip((stations-stations[0])/max(1.4, self.forward-stations[0]-1.7), 0., 1.)
        release = 1.-np.clip((stations-self.forward-.45)/2.6, 0., 1.)
        shape = (ramp**3*(10.-15.*ramp+6.*ramp**2))*(release**3*(10.-15.*release+6.*release**2))
        at_pass = self._offset_at(stations, offsets, self.forward)
        candidates = []
        for side in ((self.side,) if self.locked else (-1, 1)):
            target = self.lateral + side*self.desired_gap
            basis = np.argsort(np.abs(at_pass-target), kind="stable")[:3]
            shift = target-at_pass[basis]
            candidates.append(offsets[basis]+shift[:, None]*shape)
        return np.vstack(candidates)

    def side_cost(self, sides):
        if not self.side:
            return np.zeros(len(sides))
        return np.where(sides == -self.side, np.inf if self.locked else self.weight, 0.)


class DetourTracker:
    def __init__(self, weight):
        self.weight = weight
        self.sequence = 0
        self.clear()

    def clear(self):
        self.last = None
        self.side = 0
        self.misses = 0
        self.blocked = 0
        self.lateral_speed = 0.
        self.sweep_speed = 0.

    def observe(self, detections, pose, stamp, frame, align):
        expected = None
        if self.last is not None:
            ground, old_pose, old_stamp, old_frame = self.last
            timeout = NEAR_COMMITTED_TIMEOUT_NS if self.side and ground[0] <= 2.5 else TRACK_TIMEOUT_NS
            if old_frame == frame and 0 < stamp-old_stamp <= timeout:
                expected = align(ground, old_pose, pose)
            if expected is None or expected[0] < -.65:
                self.clear()
                expected = None
        visible = None
        if expected is not None:
            close = [point for point, _ in detections if np.linalg.norm(point-expected) <= TRACK_GATE_M]
            if close:
                visible = min(close, key=lambda point: np.linalg.norm(point-expected))
                if pose is not None and old_pose is not None:
                    dt = (stamp-old_stamp)*1e-9
                    velocity = np.clip((visible[1]-expected[1])/dt, -.85, .85)
                    self.lateral_speed = .68*self.lateral_speed+.32*velocity
                    self.sweep_speed = max(abs(self.lateral_speed), .9*self.sweep_speed)
            else:
                self.misses += 1
                if self.misses >= CLEAR_FRAMES and not (self.side and expected[0] <= 2.5):
                    self.clear()
                    expected = None
        if self.last is None:
            eligible = [point for point, conflicts in detections if conflicts]
            if eligible:
                visible = min(eligible, key=lambda point: point[0])
                self.sequence += 1
        if visible is not None:
            self.last = (visible.copy(), None if pose is None else pose.copy(), stamp, frame)
            self.misses = 0
        point = visible if visible is not None else expected
        if point is None:
            return None
        forward, lateral = point
        # A missed detection can preserve the choice, but cannot release it.
        locked = bool(self.side and (self.blocked < CLEAR_FRAMES or
                                    forward < MIN_SWITCH_DISTANCE_M or visible is None))
        return Detour(float(forward), float(lateral), self.side, self.weight, locked,
                      float(self.lateral_speed), float(self.sweep_speed))

    def update(self, context, path, metrics):
        if context is None:
            return
        side = int(context.sides(path[:, 0], path[None, :, 1])[0]) if len(path) else 0
        changed = bool(side and self.side and side != self.side)
        if side:
            self.side = side
            self.blocked = 0
        elif self.side and not self.misses:
            self.blocked += 1
            if len(path) and path[-1, 0] <= min(4.5, context.forward + PASS_BUFFER_M):
                # The worker applies its measured stopping-distance check to this prefix.
                metrics["path_update"] = "safe_prefix"
        metrics.update(avoidance_active=True, avoidance_track_id=self.sequence,
                       obstacle_forward_m=context.forward, obstacle_lateral_m=context.lateral,
                       obstacle_pass_side=side, obstacle_committed_side=self.side,
                       avoidance_side_locked=context.locked, avoidance_side_switch=changed,
                       obstacle_observed=self.misses == 0, obstacle_moving=context.moving,
                       obstacle_lateral_speed_m_s=context.lateral_speed,
                       obstacle_sweep_speed_m_s=context.sweep_speed,
                       obstacle_desired_gap_m=context.desired_gap if context.moving else None)
