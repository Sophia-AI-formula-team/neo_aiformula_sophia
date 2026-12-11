"""Finite-view motion checks for the closed-course camera planner."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Motion:
    speed: float
    yaw_rate: float


@dataclass(frozen=True)
class Reachability:
    speed_limit: float
    requested_yaw_rate: float
    reachable: bool


# Conservative planning bounds for the isolated low-speed trial. Left/right
# yaw limits are separate because the recorded response is asymmetric.
BRAKING_M_S2 = .65
RESPONSE_S = .30
LEFT_YAW_RAD_S = .13
RIGHT_YAW_RAD_S = .065
YAW_SLEW_RAD_S2 = .45
STOP_RESERVE_M = .65

# Six-second Unity arc sweeps with the existing three-point LYA adapter and
# direct wheel RPM. Reference angles are measured over 3.5 m of path.
LYA_EFFICIENT_CURVATURE = np.deg2rad(60.)/3.5
LYA_FAST_CURVATURE_LIMIT = np.deg2rad(80.)/3.5
LYA_CRAWL_CURVATURE_LIMIT = np.deg2rad(90.)/3.5
LYA_EXCESS_CURVATURE_WEIGHT = 8.


def calibrated_bend_speed(curvature):
    bend = np.maximum(.015, np.abs(curvature))
    yaw_cap = np.where(bend <= LYA_EFFICIENT_CURVATURE, .315, .39)
    speed = np.minimum(yaw_cap/bend, np.sqrt(.75/bend))
    speed = np.where(bend >= .15, np.minimum(speed, 1.05), speed)
    speed = np.where(bend > LYA_FAST_CURVATURE_LIMIT, np.minimum(speed, .35), speed)
    return np.where(bend > LYA_CRAWL_CURVATURE_LIMIT+.001, 0., speed)


def motion_from_poses(previous, pose, stamp):
    if previous is None:
        return None
    last_stamp, last_pose = previous
    dt = (stamp-last_stamp)*1e-9
    if not .045 <= dt <= .8:
        return None
    speed = float(np.linalg.norm(pose[:2]-last_pose[:2])/dt)
    yaw = float(((pose[2]-last_pose[2]+np.pi) % (2*np.pi)-np.pi)/dt)
    if speed > 3.4 or abs(yaw) > 1.5:
        return None
    return Motion(speed, yaw)


def assess_reachability(path, motion, *, calibrated_turns=False):
    """Back-propagate yaw and stopping limits through a verified band.

    Limits are on achievable motion. The caller still hard-checks occupancy
    independently and issues a stop if the current state cannot enter the band.
    """
    state = Motion(0., 0.) if motion is None else motion
    path = np.vstack(([0., 0., 0.], path))
    segment = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)
    distance = np.r_[0., np.cumsum(segment)]
    if distance[-1] < 1.2:
        return Reachability(0., 0., False)

    # A short baseline for estimating bend avoids derivative noise from the
    # densely sampled Opti OA path. Preserve the sign of each upcoming turn.
    yaw = np.unwrap(path[:, 2])
    preview = np.arange(.35, min(distance[-1]-.15, 7.5)+.01, .15)
    lower = np.maximum(0., preview-.20)
    upper = np.minimum(distance[-1], preview+.20)
    curvature = (np.interp(upper, distance, yaw)-np.interp(lower, distance, yaw))/(upper-lower)
    yaw_cap = np.where(curvature < 0., RIGHT_YAW_RAD_S, LEFT_YAW_RAD_S)
    bend = np.maximum(.015, np.abs(curvature))
    speed_on_bend = np.minimum(yaw_cap/bend, np.sqrt(.75/bend))
    if calibrated_turns:
        speed_on_bend = calibrated_bend_speed(curvature)
        yaw_cap = speed_on_bend*bend

    # Reserve additional time where the current yaw is opposed to the bend.
    ideal_yaw = np.sign(curvature)*yaw_cap
    reversed_turn = state.yaw_rate * curvature < 0.
    response = RESPONSE_S + np.where(reversed_turn, abs(state.yaw_rate)/YAW_SLEW_RAD_S2, 0.)
    braking_distance = np.maximum(0., preview-state.speed*response)
    admissible = np.sqrt(speed_on_bend**2+2.*BRAKING_M_S2*braking_distance)
    stop_distance = max(0., distance[-1]-STOP_RESERVE_M)
    stop_speed = np.sqrt((BRAKING_M_S2*RESPONSE_S)**2+2.*BRAKING_M_S2*stop_distance)-BRAKING_M_S2*RESPONSE_S
    critical = int(np.argmin(admissible))
    limit = float(min(admissible[critical], stop_speed))
    feasible = state.speed <= limit+.12
    return Reachability(limit, float(ideal_yaw[critical]), feasible)
