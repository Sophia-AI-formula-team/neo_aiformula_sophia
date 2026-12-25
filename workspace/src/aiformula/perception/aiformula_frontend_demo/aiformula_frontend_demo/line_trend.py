"""Build an ego-anchored steering reference from visible longitudinal paint."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class LineTrend:
    heading: np.ndarray
    curvature: np.ndarray
    offset: np.ndarray
    confidence: np.ndarray
    observed_curvature: np.ndarray
    curvature_confidence: np.ndarray
    span_m: float
    curve_count: int


def _smoothstep(t):
    t = np.clip(t, 0., 1.)
    return t**3 * (10. - 15.*t + 6.*t*t)


def forward_course(x, tangent):
    """Start at the visible ego footprint and ease into the continuation tangent."""
    distance = np.asarray(x)-x[0]
    transition = .65
    ease = -np.expm1(-distance/transition)
    return tangent*(distance-transition*ease), tangent*ease


def curvature_gain(curvature):
    """Increase the reference weight with the strength of an observed turn."""
    return .65 + 2.85*_smoothstep((np.abs(curvature)-.015)/.12)


def _measured_curvature(x, stations, lateral):
    # Compare chords on either side of the query. A chord is supported only
    # when both ends are within the observed line.
    station = x + .55
    reach = .70
    center = np.interp(station, stations, lateral)
    left = (center-np.interp(station-reach, stations, lateral))/reach
    right = (np.interp(station+reach, stations, lateral)-center)/reach
    curvature = (np.arctan(right)-np.arctan(left))/(reach*np.hypot(1., .5*(left+right)))
    margin = np.minimum(station-stations[0], stations[-1]-station)
    coverage = _smoothstep((margin-reach)/.35)
    coverage *= 1.-_smoothstep((np.abs(curvature)-.31)/.23)
    return np.clip(curvature, -.45, .45), coverage


def build_line_trend(x, curves, previous=None, curve_weights=None):
    """Estimate directional geometry; the caller must verify all candidate strips.

    The input is a sequence of longitudinal ground curves in ego coordinates.
    Their lateral positions are used to weight relevance, while their tangents
    define an offset relative to the ego vehicle. A single boundary can guide a
    turn without acting as the target centerline.
    """
    x = np.asarray(x, dtype=float)
    if x.ndim != 1 or len(x) < 3 or not np.isfinite(x).all() or np.any(np.diff(x) <= 0.):
        return None

    # Look past the scoring station, so the first part of a curve need not wait
    # until its direction is directly underneath the tracking point.
    ahead = x + 1.05
    directions, supports, spans = [], [], []
    curvature_values, curvature_supports = [], []
    for index, (stations, lateral) in enumerate(curves):
        stations, lateral = np.asarray(stations, dtype=float), np.asarray(lateral, dtype=float)
        if (stations.ndim != 1 or lateral.shape != stations.shape or len(stations) < 5 or
                not np.isfinite(stations).all() or not np.isfinite(lateral).all() or
                np.any(np.diff(stations) <= 0.)):
            continue
        start, end = stations[0], stations[-1]
        span = min(end, ahead[-1]+.5)-max(start, x[0])
        if span < 2.5 or start > x[0]+4. or end < x[0]+2.5:
            continue

        # Prefer the current lane's nearby geometry. The previous path supplies
        # lateral association only and never supplies the direction estimate.
        pick = min(end, max(start, x[0]+1.2))
        lane_y = 0. if previous is None else float(np.interp(pick, previous[:, 0], previous[:, 1]))
        gap = abs(float(np.interp(pick, stations, lateral))-lane_y)
        if gap > 4.:
            continue

        center = np.clip(ahead, start, end)
        before = np.maximum(start, center-.50)
        after = np.minimum(end, center+.50)
        slope = (np.interp(after, stations, lateral)-np.interp(before, stations, lateral))/(after-before)
        heading = np.arctan(slope)
        # Keep coverage separate from the angular estimate. Holding the end
        # tangent for the seed does not add a directional vote beyond the line.
        approach = _smoothstep(1.-np.maximum(0., start-ahead)/2.4)
        departure = _smoothstep(1.-np.maximum(0., ahead-end)/1.1)
        nearby = np.exp(-.5*(gap/2.5)**2)
        evidence = min(1., .45+span/10.)
        longitudinal = 1.-_smoothstep((np.abs(heading)-.68)/.23)
        supports.append(nearby*evidence*approach*departure*longitudinal)
        directions.append(heading)
        spans.append(float(span))
        measured, coverage = _measured_curvature(x, stations, lateral)
        reliability = 1. if curve_weights is None else curve_weights[index]
        curvature_values.append(measured)
        curvature_supports.append(reliability*nearby*evidence*longitudinal*coverage)

    if not spans:
        return None
    heading = np.stack(directions)
    support = np.stack(supports)
    total = support.sum(axis=0)
    denominator = np.maximum(total, 1e-12)
    average = (support*heading).sum(axis=0)/denominator
    spread = np.sqrt((support*(heading-average)**2).sum(axis=0)/denominator)
    confidence = np.minimum(total, 1.)*(1.-_smoothstep((spread-.10)/.25))
    active = confidence >= .05
    if not active.any():
        return None

    # Interpolating weak intervals gives a continuous candidate seed. Their
    # small or zero confidence keeps them from imposing an unsupported score.
    average = np.interp(x, x[active], average[active])
    average = .25*(np.interp(x-.18, x, average)+2.*average+np.interp(x+.18, x, average))
    slope = np.tan(average)*_smoothstep((x-x[0])/.95)
    offset = np.r_[0., np.cumsum(.5*(slope[:-1]+slope[1:])*np.diff(x))]
    heading = np.arctan(slope)
    curvature = np.gradient(heading, x, edge_order=2)/np.hypot(1., slope)
    values = np.stack(curvature_values)
    support_k = np.stack(curvature_supports)
    total_k = support_k.sum(axis=0)
    denom_k = np.maximum(total_k, 1e-12)
    observed = (support_k*values).sum(axis=0)/denom_k
    disagreement = np.sqrt((support_k*(values-observed)**2).sum(axis=0)/denom_k)
    confidence_k = np.minimum(total_k, 1.)*(1.-_smoothstep((disagreement-.035)/.09))
    return LineTrend(heading, curvature, offset, confidence, observed, confidence_k, max(spans), len(spans))
