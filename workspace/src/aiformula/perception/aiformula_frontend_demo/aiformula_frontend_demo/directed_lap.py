"""Record a directed odometry lap and offer downstream exit matches."""

from dataclasses import dataclass

import numpy as np


def _wrap(angle):
    return (angle+np.pi) % (2.*np.pi)-np.pi


@dataclass(frozen=True)
class DownstreamMatch:
    distance_m: float
    heading_error_rad: float
    advance_m: float
    yaw_rad: float
    score: float


class DirectedLap:
    """Store the first closed trace in the current odometry frame."""

    def __init__(self, min_lap_length_m=30., sample_spacing_m=.40):
        if min_lap_length_m <= 0. or sample_spacing_m <= 0.:
            raise ValueError("Lap length and sample spacing must be positive")
        self.min_lap_length_m = min_lap_length_m
        self.sample_spacing_m = sample_spacing_m
        self._reset()

    def _reset(self):
        self._last_pose = None
        self._last_stamp = None
        self._samples = []
        self._ring = None
        self.length_m = 0.
        self._distance = 0.

    @property
    def ready(self):
        return self._ring is not None

    def observe(self, pose, stamp_ns):
        """Record a timestamped pose. Return true once a directed lap closes."""
        if pose is None or stamp_ns is None:
            return self.ready
        current = np.asarray(pose, dtype=float)
        if current.shape != (3,) or not np.all(np.isfinite(current)):
            return self.ready
        if self._last_pose is not None:
            dt = (stamp_ns-self._last_stamp)*1e-9
            if dt == 0.:
                return self.ready
            displacement = np.linalg.norm(current[:2]-self._last_pose[:2])
            if dt < 0. or displacement > max(.65, 7.*dt+.35) or (dt > 2. and displacement > 2.):
                self._reset()
        previous = self._last_pose
        self._last_pose = current.copy()
        self._last_stamp = stamp_ns
        if previous is None:
            self._samples.append(current.copy())
        elif not self.ready:
            self._record(current, previous)
        return self.ready

    def _record(self, current, previous):
        start = self._samples[0]
        forward = np.array([np.cos(start[2]), np.sin(start[2])])
        before, after = (np.dot(p[:2]-start[:2], forward) for p in (previous, current))
        ends_at_start = False
        if self._distance >= self.min_lap_length_m and before < 0. <= after:
            alpha = -before/(after-before)
            crossing = previous[:2]+alpha*(current[:2]-previous[:2])
            dx, dy = current[:2]-previous[:2]
            travel_yaw = np.arctan2(dy, dx)
            ends_at_start = (
                np.linalg.norm(crossing-start[:2]) <= 2.
                and abs(_wrap(current[2]-start[2])) <= .55
                and abs(_wrap(travel_yaw-start[2])) <= .65
            )
        if ends_at_start:
            self._seal()
            return
        spacing = np.linalg.norm(current[:2]-self._samples[-1][:2])
        if spacing >= self.sample_spacing_m:
            self._samples.append(current.copy())
            self._distance += spacing

    def _seal(self):
        samples = np.asarray(self._samples)
        edges = np.roll(samples[:, :2], -1, axis=0)-samples[:, :2]
        lengths = np.linalg.norm(edges, axis=1)
        arclength = np.r_[0., np.cumsum(lengths)]
        keep = lengths > .05
        self._ring = (samples[keep, :2], edges[keep], lengths[keep], arclength[:-1][keep])
        self.length_m = float(arclength[-1])
        self._samples.clear()

    def _project(self, xy, yaw):
        starts, edges, lengths, station = self._ring
        offset = xy-starts
        fraction = np.clip(np.sum(offset*edges, axis=1)/lengths**2, 0., 1.)
        residual = offset-edges*fraction[:, None]
        dist = np.linalg.norm(residual, axis=1)
        tangents = np.arctan2(edges[:, 1], edges[:, 0])
        along_edge_residual = np.abs(np.sum(residual*edges, axis=1)/lengths)
        return station+fraction*lengths, dist, np.abs(_wrap(tangents-yaw)), tangents, along_edge_residual

    def _anchor_station(self, xy, yaw):
        station, distance, error, _, _ = self._project(xy, yaw)
        anchors = np.flatnonzero((distance <= 5.) & (error <= np.pi/3.))
        if not len(anchors):
            return None
        cost = distance**2+(2.*error)**2
        return float(station[anchors[np.argmin(cost[anchors])]])

    def match_downstream(self, anchor_xy, anchor_yaw, exit_xy, exit_yaw, *,
                         min_advance_m=2., max_advance_m=75., fallback_anchor_xy=None,
                         fallback_anchor_advance_m=0.):
        """Match a visible exit beyond a signal or its pre-entry virtual station."""
        if not self.ready:
            return None
        anchor_xy, exit_xy = np.asarray(anchor_xy, dtype=float), np.asarray(exit_xy, dtype=float)
        if (anchor_xy.shape != (2,) or exit_xy.shape != (2,) or
                not np.all(np.isfinite(np.r_[anchor_xy, anchor_yaw, exit_xy, exit_yaw]))):
            return None
        anchor_station = self._anchor_station(anchor_xy, anchor_yaw)
        if anchor_station is None and fallback_anchor_xy is not None:
            fallback = np.asarray(fallback_anchor_xy, dtype=float)
            if (fallback.shape == (2,) and np.all(np.isfinite(fallback)) and
                    np.isfinite(fallback_anchor_advance_m) and fallback_anchor_advance_m >= 0.):
                entry_station = self._anchor_station(fallback, anchor_yaw)
                if entry_station is not None:
                    # The first lap can turn away before reaching this lamp.
                    # Avoid counting the stretch from detection to the gate as downstream.
                    anchor_station = entry_station+fallback_anchor_advance_m
        if anchor_station is None:
            return None
        exit_s, exit_dist, exit_error, tangent, longitudinal_error = self._project(exit_xy, exit_yaw)
        visible_match = (exit_dist <= 5.) & (exit_error <= np.pi/3.) & (longitudinal_error <= .4)
        if not np.any(visible_match):
            return None
        nearest_match = np.min(exit_dist[visible_match])
        advance = (exit_s-anchor_station) % self.length_m
        upper = min(max_advance_m, .52*self.length_m)
        candidates = np.flatnonzero(
            (advance >= min_advance_m) & (advance <= upper)
            & visible_match & (exit_dist <= nearest_match+.75)
        )
        if not len(candidates):
            return None
        score = exit_dist**2+(2.*exit_error)**2
        best = candidates[np.argmin(score[candidates])]
        return DownstreamMatch(float(exit_dist[best]), float(exit_error[best]),
                               float(advance[best]), float(tangent[best]), float(score[best]))
