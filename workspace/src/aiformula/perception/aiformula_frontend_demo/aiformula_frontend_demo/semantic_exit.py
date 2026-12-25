"""Camera-space evidence for ranking already checked red-detour outlets."""

import numpy as np

from .exit_tracking import visible_free


def _green_edge(visible, asphalt, green, distances):
    """Find the first verge reached from the legal strip on one side."""
    stopped = ~asphalt
    has_stop = stopped.any(axis=1)
    first = np.argmax(stopped, axis=1)
    rows = np.arange(len(first))
    columns = np.minimum(first[:, None]+np.arange(3), len(distances)-1)
    room = first+2 < len(distances)
    in_view = visible[rows[:, None], columns].all(axis=1)
    verge = has_stop & room & in_view & green[rows[:, None], columns].all(axis=1)
    first_is_known = visible[rows, first] & (~green[rows, first] | (room & in_view))
    observed = ~has_stop | first_is_known
    return np.where(verge, distances[first]-.06, np.nan), observed


def semantic_branch_evidence(camera, permitted, green, endpoint, axis, interior_side, half_width):
    """Score a proposed outlet axis using only present pavement and green verge.

    Positive scores rank an outlet higher. This sampling does not replace
    the planner's full raster, reachability, or physical handoff checks.
    """
    step = .22
    stations = step*np.arange(1, 23)
    side_distances = half_width+.12*np.arange(1, 40)
    core = np.linspace(-half_width, half_width, 9)
    offsets = np.r_[-side_distances[::-1], core, side_distances]
    direction = np.array([np.cos(axis), np.sin(axis)])
    outward = -np.sign(interior_side)*np.array([-direction[1], direction[0]])
    ground = (np.asarray(endpoint, dtype=float)[:2]+stations[:, None, None]*direction+
              offsets[None, :, None]*outward)
    visible, asphalt = visible_free(camera, permitted, ground)
    verge = np.zeros_like(asphalt)
    if green is not None:
        _, verge = visible_free(camera, green, ground)
        asphalt &= ~verge

    side_count = len(side_distances)
    strip = slice(side_count, side_count+len(core))
    full_rows = asphalt[:, strip].all(axis=1)
    prefix_count = int(np.count_nonzero(np.logical_and.accumulate(full_rows)))
    road_run = prefix_count*step
    road_fraction = prefix_count/len(stations)
    road_end = "horizon"
    if prefix_count != len(stations):
        stop = prefix_count
        occupied = np.any(visible[stop, strip] & ~asphalt[stop, strip])
        road_end = "blocked" if occupied else "crop"

    outer = np.s_[:prefix_count, -side_count:]
    inner = np.s_[:prefix_count, side_count-1::-1]
    outer_edge, outer_observed = _green_edge(visible[outer], asphalt[outer], verge[outer], side_distances)
    inner_edge, _ = _green_edge(visible[inner], asphalt[inner], verge[inner], side_distances)
    outer_green = np.isfinite(outer_edge)
    inner_only = (np.isfinite(inner_edge) & ~outer_green & outer_observed)
    bounds = np.flatnonzero(np.diff(np.r_[False, outer_green, False])).reshape(-1, 2)
    edge_run = edge_quality = inward_curl = 0.
    edge_slope = edge_rms = None
    if len(bounds):
        start, stop = bounds[np.argmax(bounds[:, 1]-bounds[:, 0])]
        edge_run = float((stop-start)*step)
        if stop-start >= 4:
            x = stations[start:stop]
            y = outer_edge[start:stop]
            slope, intercept = np.polyfit(x, y, 1)
            edge_slope = float(slope)
            edge_rms = float(np.sqrt(np.mean((y-(slope*x+intercept))**2)))
            edge_quality = min(edge_run/3., 1.)*max(0., 1.-abs(edge_slope)/.50)*max(0., 1.-edge_rms/.24)
            inward_curl = min(edge_run/2., 1.)*min(1., max(0., (-edge_slope-.20)/.35))

    observed_gaps = 0
    if len(bounds) > 1:
        between = slice(bounds[0, 0], bounds[-1, 1])
        observed_gaps = int(np.count_nonzero(outer_observed[between] & ~outer_green[between]))
    inner_only_m = float(np.count_nonzero(inner_only)*step)
    gap_m = observed_gaps*step
    score = (.30*road_fraction+.65*edge_quality-.25*inward_curl-
             .20*min(inner_only_m/2.5, 1.)-.15*min(gap_m/1.5, 1.))
    if road_end == "blocked":
        score -= .55*(1.-road_fraction)

    return dict(score=float(np.clip(score, -1., 1.)), road_run_m=road_run, road_end=road_end,
                outer_green_run_m=edge_run, outer_green_samples=int(np.count_nonzero(outer_green)),
                outer_green_slope=edge_slope, outer_green_rms_m=edge_rms,
                outer_observed_m=float(np.count_nonzero(outer_observed)*step),
                inner_only_green_m=inner_only_m, outer_visible_gap_m=gap_m)
