"""Forward acceleration and backward braking along a verified local centerline."""

from dataclasses import dataclass

import numpy as np

from .crossing_reachability import BRAKING_M_S2, RESPONSE_S, STOP_RESERVE_M, calibrated_bend_speed


@dataclass(frozen=True)
class LocalSpeedProfile:
    distance_m: np.ndarray
    speed_m_s: np.ndarray
    command_limit_m_s: float


ACCELERATION_M_S2 = .90
STATION_STEP_M = .20


def verified_speed_profile(path, measured_speed_m_s, maximum_speed_m_s, *, command_interval_s=.2):
    """Plan from the measured speed to a stop short of the observed endpoint."""
    path = np.asarray(path, dtype=float)
    if path.ndim != 2 or path.shape[1] != 3 or len(path) < 2:
        raise ValueError("Expected a verified path as x, y, yaw")
    if not np.all(np.isfinite(path)) or not np.isfinite([measured_speed_m_s, maximum_speed_m_s,
                                                        command_interval_s]).all():
        raise ValueError("Non-finite local speed input")
    x, y, yaw = np.vstack(([0., 0., 0.], path)).T
    arc = np.r_[0., np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    stop_at = arc[-1]-STOP_RESERVE_M
    if stop_at <= 0. or maximum_speed_m_s <= 0.:
        return LocalSpeedProfile(np.array([0.]), np.array([0.]), 0.)
    distance = np.r_[np.arange(0., stop_at, STATION_STEP_M), stop_at]
    # Measure signed curvature on a physical baseline rather than differencing
    # individual noisy heading samples. End-of-view geometry remains a brake.
    yaw = np.unwrap(yaw)
    lo = np.maximum(0., distance-.20)
    hi = np.minimum(arc[-1], distance+.20)
    curvature = (np.interp(hi, arc, yaw)-np.interp(lo, arc, yaw))/np.maximum(hi-lo, 1e-4)
    speed = np.minimum(maximum_speed_m_s, calibrated_bend_speed(curvature))
    speed[-1] = 0.
    intervals = np.diff(distance)
    for i in range(len(intervals)-1, -1, -1):
        speed[i] = min(speed[i], np.sqrt(speed[i+1]**2+2.*BRAKING_M_S2*intervals[i]))

    measured = max(0., float(measured_speed_m_s))
    delay_distance = RESPONSE_S*measured
    cap_at_actuation = float(np.interp(delay_distance, distance, speed, right=0.))
    interval = float(np.clip(command_interval_s, .05, .35))
    command_limit = min(cap_at_actuation, measured+ACCELERATION_M_S2*interval)
    speed[0] = min(speed[0], measured)
    for i, interval_m in enumerate(intervals):
        speed[i+1] = min(speed[i+1], np.sqrt(speed[i]**2+2.*ACCELERATION_M_S2*interval_m))
    return LocalSpeedProfile(distance, speed, command_limit)
