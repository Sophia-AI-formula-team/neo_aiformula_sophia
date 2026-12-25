"""Associate diverging paint with a checked continuation of the current corridor."""
import numpy as np

from .band_search import _checked_strip, _visible_stations
from .line_trend import forward_course


def select_branch_reference(camera, allowed, config, marks, previous):
    """Return the through marking, diverging marking indices and checked tangent."""
    if len(marks) < 2:
        return None, set(), None
    near_options = _visible_stations(camera, config)
    if not len(near_options):
        return None, set(), None
    near = near_options[0]
    prior_yaw = (np.median(np.interp([near+.35, near+.80], previous[:, 0], previous[:, 2]))
                 if previous is not None else 0.)
    half = config.vehicle_width_m/2 + config.clearance_m
    leaders = []
    for index, (kind, samples, (x, y)) in enumerate(marks):
        if kind not in ("dashed", "solid") or samples < (5 if kind == "dashed" else 8):
            continue
        if x[0] > near+5.55 or x[-1]-x[0] < 2.35:
            continue
        tangent, intercept = np.polyfit(x, y, 1)
        angle = np.arctan(tangent)
        if (abs(angle) > .23 or abs(angle-prior_yaw) > .27 or
                np.max(np.abs(y-(tangent*x+intercept))) > .24):
            continue
        # A parallel boundary of the continuing road stays one vehicle half
        # width or more away from the corridor centre.
        reference = tangent*(x-near-.65)
        gap = float(np.median(y-reference))
        if not half+.07 <= abs(gap) <= min(2.55, config.max_lane_gap_m*.72):
            continue
        side = np.sign(gap)
        forks = set()
        for other, (_, count, (xs, ys)) in enumerate(marks):
            if other == index or count < 7 or xs[0] > near+1.85 or xs[-1]-xs[0] < 2.1:
                continue
            start, end = max(x[0], xs[0]), min(x[-1], xs[-1])
            if end < start-.35:
                continue
            # Compare headings and ordering at the split. The inner marking
            # must lead toward the current tangent as the outside one departs.
            overlap = (start+end)/2
            near_x = min(xs[-1], max(xs[0], near+.7))
            near_y = np.interp(near_x, xs, ys)-tangent*max(0., near_x-near-.65)
            if not half-.10 <= side*near_y <= min(2.35, config.max_lane_gap_m*.68):
                continue
            tail = min(xs[-1], overlap+.55)
            origin = max(xs[0], tail-1.35)
            if tail-origin < .75:
                continue
            off_angle = np.arctan((np.interp(tail, xs, ys)-np.interp(origin, xs, ys))/(tail-origin))
            separation = side*(np.interp(overlap, xs, ys)-(tangent*overlap+intercept))
            if side*(off_angle-angle) >= .17 and separation >= .34:
                forks.add(other)
        if not forks:
            continue
        end = min(config.lookahead_m, x[-1]-.15)
        if end < max(x[0]+.55, near+3.7):
            continue
        stations = np.linspace(near, end, int(np.ceil((end-near)/.05))+1)
        center, slope = forward_course(stations, tangent)
        if _checked_strip(camera, allowed, stations, center, slope, config) is None:
            continue
        leaders.append((abs(angle-prior_yaw), abs(gap), index, forks, float(tangent)))
    if not leaders:
        return None, set(), None
    _, _, index, forks, tangent = min(leaders, key=lambda choice: choice[:3])
    return index, forks, tangent
