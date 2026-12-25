"""Short-lived association between freshly checked vehicle-width paths."""

from dataclasses import dataclass

import numpy as np

from .red_detour import from_world, to_world, wrap


MAX_AGE_NS = 1_050_000_000
MAX_POSE_SHIFT_M = 2.6
MAX_POSE_YAW_RAD = .75
MIN_OVERLAP_M = 1.10
MAX_COMPARISON_M = 4.
MAX_LATERAL_ERROR_M = .32
MAX_HEADING_ERROR_RAD = .22


@dataclass(frozen=True)
class CorridorAssociation:
    overlap_m: float
    max_lateral_error_m: float
    max_heading_error_rad: float
    extension_m: float

    @property
    def matched(self):
        return (self.max_lateral_error_m <= MAX_LATERAL_ERROR_M and
                self.max_heading_error_rad <= MAX_HEADING_ERROR_RAD)


@dataclass(frozen=True)
class _Observation:
    path: np.ndarray
    pose: np.ndarray
    stamp: int


def _path_samples(path):
    samples = np.asarray(path, dtype=float)
    if (samples.ndim != 2 or samples.shape[1] != 3 or len(samples) < 3 or
            not np.isfinite(samples).all() or np.any(np.diff(samples[:, 0]) <= 1e-5)):
        return None
    return samples


class RollingCorridor:
    """Remember one selected strip for association and candidate preference.

    The caller supplies only paths checked on the current mask. The remembered
    geometry can seed a new search, but never authorizes occupancy by itself.
    """

    def __init__(self):
        self.clear()

    def clear(self):
        self._observation = None

    def remember(self, path, pose, stamp):
        """Record a current checked path. A missing path cannot refresh the track."""
        samples = _path_samples(path)
        position = np.asarray(pose, dtype=float)
        previous = self._observation
        if (samples is None or position.shape != (3,) or not np.isfinite(position).all() or
                stamp is None or (previous is not None and stamp <= previous.stamp)):
            return False
        self._observation = _Observation(samples.copy(), position.copy(), stamp)
        return True

    def in_frame(self, pose, stamp):
        """Return the prior forward geometry in the current frame, while fresh."""
        previous = self._observation
        position = np.asarray(pose, dtype=float)
        if (previous is None or stamp is None or position.shape != (3,) or
                not np.isfinite(position).all()):
            return None
        yaw = float(wrap(previous.pose[2]-position[2]))
        if (not 0 < stamp-previous.stamp <= MAX_AGE_NS or
                np.linalg.norm(position[:2]-previous.pose[:2]) > MAX_POSE_SHIFT_M or
                abs(yaw) > MAX_POSE_YAW_RAD):
            return None
        projected = from_world(to_world(previous.path[:, :2], previous.pose), position)
        reversed_stations = np.flatnonzero(np.diff(projected[:, 0]) <= 1e-5)
        end = int(reversed_stations[0]+1) if len(reversed_stations) else len(projected)
        if end < 3:
            return None
        return np.column_stack((projected[:end], wrap(previous.path[:end, 2]+yaw)))

    def association(self, path, pose, stamp):
        """Compare current checked samples with the visible overlap of the prior.

        A short match may be cropped or blocked farther ahead. Its negative
        extension does not reject the match or grant a path beyond the current
        endpoint. No association is evidence of neither continuity nor conflict.
        """
        current = _path_samples(path)
        previous = self.in_frame(pose, stamp)
        if current is None or previous is None:
            return None
        start = max(.0, current[0, 0], previous[0, 0])
        end = min(current[-1, 0], previous[-1, 0], start+MAX_COMPARISON_M)
        overlap = float(end-start)
        if overlap < MIN_OVERLAP_M:
            return None

        stations = np.linspace(start, end, int(np.ceil(overlap/.12))+1)
        old_y = np.interp(stations, previous[:, 0], previous[:, 1])
        new_y = np.interp(stations, current[:, 0], current[:, 1])
        old_heading = np.interp(stations, previous[:, 0], np.unwrap(previous[:, 2]))
        new_heading = np.interp(stations, current[:, 0], np.unwrap(current[:, 2]))
        lateral_error = (new_y-old_y)*np.cos(old_heading)
        longitudinal = np.array([np.cos(previous[-1, 2]), np.sin(previous[-1, 2])])
        extension = float((current[-1, :2]-previous[-1, :2]) @ longitudinal)
        return CorridorAssociation(overlap, float(np.max(np.abs(lateral_error))),
                                   float(np.max(np.abs(wrap(new_heading-old_heading)))), extension)
