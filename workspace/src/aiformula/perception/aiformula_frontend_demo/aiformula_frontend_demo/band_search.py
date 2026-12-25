"""Find a connected full-width strip in the camera mask and extract its midpoint."""
import cv2
import numpy as np

from optimization_oa.planner import PlanResult

from .crossing_reachability import LYA_EXCESS_CURVATURE_WEIGHT

from .line_trend import build_line_trend, curvature_gain, forward_course


STATION_STEP = .20
LATERAL_STEP = .05
LATERAL_LIMIT = 7.
SHIFTS = np.arange(-4, 5)
SMOOTHING_M = (.10, .18, .28, .42, .60, .85, 1.15)
PREFERRED_CLEARANCE_M = .70
CLEARANCE_WEIGHT = 1.3
PLANNER_VERSION = "longitudinal-clearance-v3"
LINE_HALF_WIDTH_M = .075
LINE_CLEARANCE_WEIGHT = .8


def _clearance_cost(spare):
    deficit = np.maximum(0., 1. - spare/PREFERRED_CLEARANCE_M)
    return CLEARANCE_WEIGHT * deficit**2


def _line_distance(stations, lateral, curves):
    distance = np.full(np.broadcast(stations, lateral).shape, np.inf)
    for x, y in curves:
        center = np.interp(stations, x, y, left=np.nan, right=np.nan)
        edge_distance = np.maximum(0., np.abs(lateral-center) - LINE_HALF_WIDTH_M)
        np.fmin(distance, edge_distance, out=distance)
    return distance


def _heading_reference(x, curves, previous):
    reference_y = np.interp(x, previous[:, 0], previous[:, 1]) if previous is not None else np.zeros_like(x)
    weighted = np.zeros_like(x, dtype=complex)
    weight = np.zeros_like(x)
    for xs, ys in curves:
        if xs[-1]-xs[0] < 1.8:
            continue
        center = np.interp(x, xs, ys)
        interval = (x >= xs[0]+.25) & (x <= xs[-1]-.25)
        slope = (np.interp(x+.25, xs, ys)-np.interp(x-.25, xs, ys))/.5
        angle = np.arctan(slope)
        influence = np.exp(-((center-reference_y)/1.8)**2)*interval*(np.abs(angle) <= .80)
        weighted += influence*np.exp(2j*angle)
        weight += influence
    agreement = np.abs(weighted)/np.maximum(weight, 1e-9)
    confidence = np.minimum(weight, 1.)*np.clip((agreement-.90)/.10, 0., 1.)
    return np.angle(weighted)/2., confidence


def _line_cost(gap, target):
    return LINE_CLEARANCE_WEIGHT*np.clip(1. - gap/target, 0., 1.)**2


def _turn_weight(distance):
    # Put less curvature near the obstacle or boundary than in the approach,
    # where the controller can start steering while there is room.
    return 1. + 2.5*np.clip(distance/5., 0., 1.)


def _half_width(config, slope):
    return (config.vehicle_width_m/2 + config.clearance_m) * np.hypot(1., slope)


def _visible_stations(camera, config):
    probe = np.arange(.05, min(config.max_lane_gap_m, config.lookahead_m)+.001, .025)
    grid = np.stack(np.broadcast_arrays(probe[:, None], [-_half_width(config, 0), 0,
                                                        _half_width(config, 0)]), axis=-1)
    uv, depth = camera.ground_to_image(grid)
    visible = ((depth > .05) & np.isfinite(uv).all(axis=-1) &
               (uv[..., 0] >= 0) & (uv[..., 0] <= camera.width-1) &
               (uv[..., 1] >= camera.height*camera.roi_top_ratio) &
               (uv[..., 1] <= camera.height-1))
    starts = np.flatnonzero(visible.all(axis=1))
    if not len(starts):
        return np.empty(0)
    near = probe[starts[0]]
    return np.arange(near, config.lookahead_m + .001, STATION_STEP/2)


def _ground_clearance(camera, allowed, solid, stations, lateral):
    x, y = np.meshgrid(stations, lateral, indexing="ij")
    uv, depth = camera.ground_to_image(np.stack((x, y), axis=-1))
    usable = (depth > .05) & np.isfinite(uv).all(axis=-1)
    u = np.rint(np.where(usable, uv[..., 0], -1)).astype(int)
    v = np.rint(np.where(usable, uv[..., 1], -1)).astype(int)
    usable &= ((u >= 0) & (u < camera.width) &
               (v >= camera.height*camera.roi_top_ratio) & (v < camera.height))
    columns = np.arange(len(lateral))
    free = np.zeros(usable.shape, bool)
    free[usable] = allowed[v[usable], u[usable]]
    left = np.maximum.accumulate(np.where(free, -1, columns), axis=1)
    right = np.minimum.accumulate(np.where(free, len(lateral), columns)[:, ::-1], axis=1)[:, ::-1]
    free_width = (np.minimum(columns-left, right-columns)-.5) * LATERAL_STEP
    if not solid.any():
        return free_width, None
    paint = np.zeros(usable.shape, bool)
    paint[usable] = solid[v[usable], u[usable]]
    left = np.maximum.accumulate(np.where(paint, columns, -1), axis=1)
    right = np.minimum.accumulate(np.where(paint, columns, len(lateral))[:, ::-1], axis=1)[:, ::-1]
    left_dist = np.where(left >= 0, columns-left, np.inf)
    right_dist = np.where(right < len(lateral), right-columns, np.inf)
    solid_distance = np.maximum(0., np.minimum(left_dist, right_dist)-.5)*LATERAL_STEP
    return free_width, solid_distance


def _reachable_bands(free, lateral, config, solid_distance=None, solid_weight=0., road_free=None,
                     line_distance=None, line_gap_m=.25):
    """Stitch admissible transverse windows from the visible ego footprint forward."""
    road_free = free if road_free is None else road_free
    slopes = SHIFTS*LATERAL_STEP/STATION_STEP
    widths = _half_width(config, slopes)
    headings = np.arctan(slopes)
    lengths = STATION_STEP*np.hypot(1., slopes)
    center_index = len(lateral)//2
    straight = len(SHIFTS)//2
    if free[0, center_index] < widths[straight]:
        return [], []
    costs = np.full((len(SHIFTS), len(lateral)), np.inf)
    costs[straight, center_index] = 0.
    parents, history = [], [costs]
    columns = np.arange(len(lateral))
    transitions = []
    for h, shift in enumerate(SHIFTS):
        src = columns - shift
        usable = (src >= 0) & (src < len(lateral))
        dest, src = columns[usable], src[usable]
        midpoint = dest + src
        choices = np.arange(max(0, h-1), min(len(SHIFTS), h+2))
        turn_ds = (lengths[choices]+lengths[h])/2
        turn_energy = (headings[choices]-headings[h])**2/turn_ds
        transitions.append((dest, src, midpoint//2, (midpoint+1)//2, choices, turn_energy))
    for end in range(2, len(free), 2):
        following = np.full_like(costs, np.inf)
        parent = np.full(costs.shape, -1, dtype=np.int8)
        turn_weight = _turn_weight(end*STATION_STEP/2)
        for h, (dest, src, mid0, mid1, choices, turn_energy) in enumerate(transitions):
            spare = np.minimum.reduce((free[end, dest], free[end-2, src],
                                       free[end-1, mid0], free[end-1, mid1])) - widths[h]
            valid = spare >= 0
            target, source = dest[valid], src[valid]
            local_cost = config.length_weight*lengths[h] + config.smoothness_weight*turn_weight*turn_energy
            cross = costs[choices[:, None], source] + local_cost[:, None]
            real_spare = np.minimum.reduce((road_free[end, target], road_free[end-2, source],
                                            road_free[end-1, mid0[valid]],
                                            road_free[end-1, mid1[valid]])) - widths[h]
            cross += lengths[h]*_clearance_cost(real_spare)
            if solid_distance is not None:
                touches = np.minimum.reduce((solid_distance[end, target], solid_distance[end-1, mid0[valid]],
                                              solid_distance[end-1, mid1[valid]])) <= widths[h]
                cross += solid_weight*lengths[h]*touches
            if line_distance is not None:
                line_spare = np.minimum.reduce((line_distance[end, target], line_distance[end-2, source],
                                                line_distance[end-1, mid0[valid]],
                                                line_distance[end-1, mid1[valid]])) - widths[h]
                cross += lengths[h]*_line_cost(line_spare, line_gap_m)
            best = np.argmin(cross, axis=0)
            col = np.arange(len(target))
            active = np.isfinite(cross[best, col])
            target, best, col = target[active], best[active], col[active]
            following[h, target] = cross[best, col]
            parent[h, target] = choices[best]
        if not np.isfinite(following).any():
            break
        parents.append(parent)
        history.append(following)
        costs = following
    return parents, history


def _trace_windows(parents, depth, heading, column):
    columns = np.empty(depth+1, dtype=int)
    for row in range(depth, 0, -1):
        columns[row] = column
        heading, column = int(parents[row-1][heading, column]), column-SHIFTS[heading]
    columns[0] = column
    return columns


def _terminal_states(cost):
    order = np.argsort(cost, axis=None, kind="stable")
    order = order[np.isfinite(cost.ravel()[order])]
    if not len(order):
        return ()
    headings, columns = np.unravel_index(order, cost.shape)
    # Include a representative across the visible lateral extent. A single
    # cluster of cheap endpoints can otherwise hide the other side of an obstacle.
    group_width = int(round(.5/LATERAL_STEP))
    _, group_first = np.unique(columns//group_width, return_index=True)
    keep = np.union1d(np.arange(min(16, len(order))), group_first)
    return zip(headings[keep], columns[keep])


def _shape_candidates(x, offsets, ground_x):
    ds_x = ground_x[1]-ground_x[0]
    samples = np.array([np.interp(ground_x, x, row) for row in offsets])
    tail_slope = (offsets[:, -1]-offsets[:, -min(4, len(x))])/(x[-1]-x[-min(4, len(x))])
    t = np.clip((ground_x-ground_x[0])/.65, 0., 1.)
    anchor = 1.-t**3*(10.-15.*t+6.*t*t)
    curves = []
    # Also try beginning the same planned translation earlier. Every such
    # candidate still starts at ego heading and is checked on the original mask.
    preview_x = np.minimum(ground_x + .95*(1. - np.exp(-(ground_x-x[0])/.7)), x[-1])
    leading = np.array([np.interp(preview_x, ground_x, row) for row in samples])
    for seed, scales in ((samples, SMOOTHING_M), (leading, (.28, .60, 1.15))):
        for sigma_m in scales:
            sigma = sigma_m/ds_x
            radius = int(np.ceil(4*sigma))
            reflected_start = np.pad(seed, ((0, 0), (radius, 0)), mode="reflect")
            tail = seed[:, -1:] + tail_slope[:, None]*np.arange(1, radius+1)*ds_x
            padded = np.concatenate((reflected_start, tail), axis=1)
            smoothed = cv2.GaussianBlur(padded, (2*radius+1, 1), sigmaX=sigma)
            filtered = smoothed[:, radius:radius+len(ground_x)]
            curves.append(filtered-filtered[:, :1]*anchor)
    return np.vstack(curves)


def _trend_seeds(x, offsets, target, confidence, strength):
    near = x <= x[0]+3.8
    if np.mean(confidence[near]) < .18:
        return None
    match = np.sum((offsets[:, near]-target[near])**2*confidence[near], axis=1)
    best = offsets[np.argsort(match, kind="stable")[:4]]
    t = np.clip((x-x[0]-2.75)/2.6, 0., 1.)
    window = 1.-t*t*(3.-2.*t)
    gains = np.array([.55, .90])*strength
    blend = (best[None, :, :] + gains[:, None, None]*window*(target-best)[None, :, :])
    # With enough evidence try the full anchored line trend too.
    return np.vstack((blend.reshape((-1, len(x))), target[None, :])) if strength >= .75 else blend.reshape((-1, len(x)))


def _trend_score(x, offsets, slopes, reference_offset, reference_heading, confidence):
    lateral = np.abs(offsets-reference_offset)
    lateral_loss = np.where(lateral <= .65, lateral**2, .65*(2.*lateral-.65))
    heading_loss = np.sin(np.arctan(slopes)-reference_heading)**2
    approach = 1. + 1.8*np.exp(-(x-x[0])/2.7)
    return np.sum((.50*lateral_loss+1.65*heading_loss)*confidence*approach, axis=1)*(x[1]-x[0])


def _curvature_seeds(x, offsets, observed, confidence):
    supported_turn = (confidence >= .30) & (np.abs(observed) >= .035)
    if np.count_nonzero(supported_turn)*(x[1]-x[0]) < 1.05:
        return None
    measured = observed*np.clip((confidence-.14)/.56, 0., 1.)
    dx = np.diff(x)
    # For ground x as the independent variable, d(sin heading)/dx = curvature.
    sin_yaw = np.clip(np.r_[0., np.cumsum(.5*(measured[:-1]+measured[1:])*dx)], -.75, .75)
    slope = sin_yaw/np.sqrt(1.-sin_yaw**2)
    center = np.r_[0., np.cumsum(.5*(slope[:-1]+slope[1:])*dx)]
    near = x <= x[0]+4.6
    error = np.mean((offsets[:, near]-center[near])**2, axis=1)
    bases = offsets[np.argsort(error, kind="stable")[:4]]
    t = np.clip((x-x[0]-4.2)/2.4, 0., 1.)
    merge = 1.-t**3*(10.-15.*t+6.*t**2)
    blends = bases[None, :, :] + np.array([.65, 1.])[:, None, None]*merge*(center-bases)[None, :, :]
    return np.vstack((blends.reshape((-1, len(x))), center[None, :]))


def _curvature_reference_score(x, curvature, observed, confidence):
    # Keep the first few samples anchored to the vehicle. Beyond that, the
    # measured signed line curvature supplies a direct reference.
    ramp = np.clip((x-x[0]-.25)/.75, 0., 1.)
    weights = confidence*curvature_gain(observed)*ramp
    error = np.abs(curvature-observed)
    loss = np.where(error <= .18, error**2, .18*(2.*error-.18))
    return np.sum(loss*weights, axis=1)*(x[1]-x[0])


def _score_candidates(ground_x, offsets, config, free, line_curves, line_gap_m, rate_weight, detour=None):
    ds_x = ground_x[1]-ground_x[0]
    slope = np.gradient(offsets, ground_x, axis=1, edge_order=2)
    curvature = np.gradient(slope, ground_x, axis=1, edge_order=2)/(1.+slope*slope)**1.5
    ds = np.hypot(np.diff(ground_x), np.diff(offsets, axis=1))
    length = ds.sum(axis=1)
    curvature_sq = curvature**2
    energy = ((curvature_sq[:, :-1]+curvature_sq[:, 1:])*ds/2).sum(axis=1)
    late_turn = curvature_sq*_turn_weight(ground_x-ground_x[0])
    turn_energy = ((late_turn[:, :-1]+late_turn[:, 1:])*ds/2).sum(axis=1)
    curvature_change = np.diff(curvature, axis=1)
    curvature_variation = np.abs(curvature_change).sum(axis=1)
    curvature_rate_energy = (curvature_change**2/ds).sum(axis=1)
    lateral_index = (offsets/LATERAL_STEP + free.shape[1]//2).astype(np.float32)
    station_index = np.broadcast_to((ground_x-ground_x[0])/(STATION_STEP/2), offsets.shape).astype(np.float32)
    free_half_width = cv2.remap(free.astype(np.float32), lateral_index, station_index,
                               cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    spare = free_half_width - _half_width(config, slope)
    clearance = _clearance_cost(spare)
    clearance_cost = ((clearance[:, :-1]+clearance[:, 1:])*ds/2).sum(axis=1)
    now = np.flatnonzero(ground_x <= min(ground_x[0] + 1.8, ground_x[-1] - .30))
    ahead = np.minimum(now + int(round(2.2/ds_x)), len(ground_x)-1)
    mean_slope = (offsets[:, ahead]-offsets[:, now])/(ground_x[ahead]-ground_x[now])
    unused_turn = np.maximum(0., np.abs(mean_slope) - .9*np.sign(mean_slope)*slope[:, now] - .025)
    anticipation_cost = 3.0*ds_x*(unused_turn**2).sum(axis=1)
    max_curvature = np.max(np.abs(curvature), axis=1)
    rate_cost = rate_weight*(curvature_variation + .15*curvature_rate_energy)
    if detour is None:
        geometry_cost = config.length_weight*length + config.smoothness_weight*turn_energy + rate_cost
    else:
        # Optimization OA used length 1.0 and integrated squared curvature .25.
        geometry_cost = length + .25*energy + max(.20, rate_weight)*(
            curvature_variation + .15*curvature_rate_energy)
    score = geometry_cost + clearance_cost + anticipation_cost
    line_cost = np.zeros_like(length)
    minimum_line_gap = np.full_like(length, np.inf)
    if line_curves:
        gap = _line_distance(ground_x[None, :], offsets, line_curves) - _half_width(config, slope)
        proximity = _line_cost(gap, line_gap_m)
        line_cost = ((proximity[:, :-1]+proximity[:, 1:])*ds/2).sum(axis=1)
        minimum_line_gap = gap.min(axis=1)
        score += line_cost
    score[max_curvature > config.max_curvature_inv_m] = np.inf
    return (slope, length, energy, max_curvature, spare, clearance_cost, line_cost,
            minimum_line_gap, score, curvature_variation, curvature_rate_energy, curvature)


def _previous_on_grid(x, path):
    if path is None or x[0] < path[0, 0]-.08 or x[-1] > path[-1, 0]+.75:
        return None
    t, center, yaw = path.T
    idx = np.clip(np.searchsorted(t, x)-1, 0, len(t)-2)
    dx = t[idx+1]-t[idx]
    u = np.clip((x-t[idx])/dx, 0., 1.)
    slope = np.tan(yaw)
    # Hermite interpolation preserves the shifted route's tangents under resampling.
    y = ((1+2*u)*(1-u)**2*center[idx] + u*(1-u)**2*dx*slope[idx] +
         u**2*(3-2*u)*center[idx+1] + u**2*(u-1)*dx*slope[idx+1])
    y += np.minimum(0., x-t[0])*slope[0] + np.maximum(0., x-t[-1])*slope[-1]
    if abs(y[0]) > .14 or abs(np.tan(np.interp(x[0], t, yaw))) > .38:
        return None
    return y


def _prefix_splices(x, offsets, prefix, previous):
    available = min(prefix[0][-1], x[-1]-.35, x[0]+2.65)-x[0]
    if available < 1.25:
        return None, 0.
    retained = min(1.05, .43*available)
    prefix_samples = x <= x[0]+available
    old_y = _previous_on_grid(x[prefix_samples], previous)
    if old_y is None:
        return None, 0.
    t = np.clip((x[prefix_samples]-x[0]-retained)/(available-retained), 0., 1.)
    weight = 1.-t**3*(10.-15.*t+6.*t**2)
    # Try a few new tails whose value and direction are already close at the join.
    mismatch = (offsets[:, prefix_samples]-old_y)**2
    join = x[prefix_samples] >= x[0]+retained
    keep = np.argsort(mismatch[:, join].mean(axis=1), kind="stable")[:8]
    joined = offsets[keep].copy()
    joined[:, prefix_samples] += weight*(old_y-joined[:, prefix_samples])
    return joined, retained


def _checked_strip(camera, allowed, ground_x, center, slope, config):
    # Validate both physical boundaries and the complete raster footprint before
    # extracting the midpoint as the tracking path.
    half_width = _half_width(config, slope)
    edges = np.stack((np.column_stack((ground_x, center+half_width)),
                      np.column_stack((ground_x, center-half_width))))
    uv, depth = camera.ground_to_image(edges)
    if np.any(depth <= .05) or not np.isfinite(uv).all():
        return None
    vertices = np.rint(np.vstack((uv[0], uv[1, ::-1]))).astype(np.int32)
    if (np.any(vertices[:, 0] < 0) or np.any(vertices[:, 0] >= camera.width) or
            np.any(vertices[:, 1] < camera.height*camera.roi_top_ratio) or
            np.any(vertices[:, 1] >= camera.height)):
        return None
    if not allowed[vertices[:, 1], vertices[:, 0]].all():
        return None
    left, top = vertices.min(axis=0)
    right, bottom = vertices.max(axis=0) + 1
    raster = np.zeros((bottom-top, right-left), np.uint8)
    cv2.fillPoly(raster, [vertices-np.array([left, top], dtype=np.int32)], 255)
    if np.any((raster != 0) & ~allowed[top:bottom, left:right]):
        return None
    band = np.zeros(allowed.shape, np.uint8)
    band[top:bottom, left:right] = raster
    yaw = np.arctan(slope)
    path = np.column_stack((edges.mean(axis=0), yaw))
    center_uv, _ = camera.ground_to_image(path[:, :2])
    return path, center_uv, band


def _solid_contact(camera, band, solid):
    contact = (band != 0) & solid
    rows, cols = np.nonzero(contact)
    if not len(rows):
        return 0., 0
    occupied_rows, counts = np.unique(rows, return_counts=True)
    mean_col = np.bincount(rows, weights=cols, minlength=camera.height)[occupied_rows]/counts
    points = np.c_[mean_col, occupied_rows]
    bottom = camera.image_to_ground(points+[0., .5])
    top = camera.image_to_ground(points-[0., .5])
    return float(np.abs(top[:, 0]-bottom[:, 0]).sum()), len(rows)


def _straight_horizon(x, reference_x, trend, limit, minimum):
    full = len(x)-1
    if trend is None or not minimum < limit < x[full]:
        return full
    last = int(np.searchsorted(x, limit+1e-8, side="right")-1)
    if x[last] < minimum or x[last]-x[0] < 3.0:
        return full

    # Require a well-observed approach, then check just beyond the proposed
    # endpoint for an upcoming bend. Distant paint beyond that window cannot
    # by itself pull the straight segment into a new turn.
    near = (reference_x >= x[0]+.9) & (reference_x <= min(x[0]+4.3, x[last]-.3))
    if not near.any() or np.mean(trend.confidence[near] >= .32) < .72:
        return full
    guard = (reference_x >= x[0]+.9) & (reference_x <= x[last]+1.0)
    heading = trend.heading[guard & (trend.confidence >= .26)]
    if len(heading) < 3:
        return full
    low, high = np.quantile(heading, (.10, .90))
    if high-low > .13 or max(abs(low), abs(high)) > .19:
        return full

    observed = guard & (trend.curvature_confidence >= .25)
    strong = observed & (np.abs(trend.observed_curvature) > .055)
    if np.count_nonzero(strong)*(reference_x[1]-reference_x[0]) >= .35:
        return full
    return last


def heading_preference_cost(ground_x, offsets, slopes, heading):
    """Compare directed travel to a reference in the current vehicle frame."""
    last = ground_x >= ground_x[-1]-1.4
    error = np.arctan(slopes)-heading
    early = (ground_x >= ground_x[0]+1.) & (ground_x <= min(ground_x[0]+4., ground_x[-1]))
    facing = np.mean(np.cos(error[..., last]), axis=-1)
    if early.any():
        facing = .65*facing + .35*np.mean(np.cos(error[..., early]), axis=-1)
    forward = ground_x[-1]-ground_x[0]
    lateral = offsets[..., -1]-offsets[..., 0]
    progress = (forward*np.cos(heading)+lateral*np.sin(heading))/np.hypot(forward, lateral)
    return .70*(1.-facing)+.30*(1.-progress)


def lane_heading_cost(x, offsets, slopes, curves):
    """Use nearby, similarly oriented lane dividers as a soft reference."""
    shape = np.asarray(offsets).shape
    total = np.zeros(shape)
    support = np.zeros(shape)
    yaw = np.arctan(slopes)
    for xs, ys in curves:
        marking = np.interp(x, xs, ys)
        direction = np.interp(x, xs, np.arctan(np.gradient(ys, xs)))
        error = yaw-direction
        distance = np.abs(offsets-marking)
        present = (x >= xs[0]+.20) & (x <= xs[-1]-.20)
        # A lane across an intersection is irrelevant until the candidate is
        # near and generally follows its tangent. It cannot pull a turn back.
        weight = (present * np.clip(1.-distance/2.25, 0., 1.) *
                  np.clip((np.cos(error)-.48)/.28, 0., 1.))
        total += weight*np.sin(error)**2
        support += weight
    return np.mean(total/np.maximum(1., support), axis=-1)


def search_band(camera, allowed, config, solid=None, solid_weight=0., preferred=None,
                line_curves=(), line_gap_m=.25, curvature_rate_weight=0., previous=None,
                switch_cost=0., reuse_before_search=False, direction_weight=0., max_strip_checks=0,
                trend_weight=0., detour=None, line_curvature_weight=0., line_curve_weights=None,
                straight_lookahead_m=0., obstacle_ahead=False, hold_straight=False,
                steering_curves=None, forward_tangent=None, terminal_target=None,
                heading_reference_rad=None, heading_weight=0., lane_heading_curves=(), lane_heading_weight=0.,
                lya_preferred_curvature=None):
    """Check the complete raster strip on the native mask before returning a path."""
    result = PlanResult("no_feasible_band", allowed=allowed, obstacles=~allowed,
                        band=np.zeros(allowed.shape, np.uint8))
    stations = _visible_stations(camera, config)
    if not len(stations):
        result.reason = "no_visible_start"
        return result
    lateral = np.arange(-round(LATERAL_LIMIT/LATERAL_STEP),
                        round(LATERAL_LIMIT/LATERAL_STEP)+1)*LATERAL_STEP
    solid = np.zeros_like(allowed) if solid is None else solid & allowed
    road_free, solid_distance = _ground_clearance(camera, allowed, solid, stations, lateral)
    permitted = allowed if preferred is None else allowed & preferred
    free = road_free if preferred is None else _ground_clearance(
        camera, permitted, np.zeros_like(solid), stations, lateral)[0]
    steering = line_curves if steering_curves is None else steering_curves
    direction_curves = steering if direction_weight else ()
    reference_curves = steering if trend_weight or line_curvature_weight or straight_lookahead_m else ()
    if line_gap_m <= 0.:
        line_curves = ()
    line_distance = _line_distance(stations[:, None], lateral[None, :], line_curves) if line_curves else None
    x = stations[::2]
    trend_x = np.linspace(x[0], x[-1], max(3, int(np.ceil((x[-1]-x[0])/.04))+1))
    preview = None
    if reference_curves and len(x) > 2:
        preview = build_line_trend(trend_x, reference_curves, previous, line_curve_weights)
    trend = preview if trend_weight or line_curvature_weight else None
    full = len(x)-1
    target = full if obstacle_ahead or detour is not None else _straight_horizon(
        x, trend_x, preview, straight_lookahead_m, config.min_lookahead_m)
    result.metrics.update(visible_start_m=float(x[0]), candidates_checked=0,
                          target_end_m=float(x[target]), full_target_end_m=float(x[full]),
                          horizon_mode="straight" if target < full else "full",
                          planner_version=PLANNER_VERSION, line_gap_target_m=float(line_gap_m))
    result.metrics.update(candidates_scored=0, searched=False, path_update="unavailable",
                          search_budget_hit=False, retained_prefix_m=0.,
                          line_trend_span_m=float(trend.span_m) if trend else 0.,
                          line_trend_count=int(trend.curve_count) if trend else 0,
                          planner_version="adaptive-white-curvature-v5" if line_curvature_weight else
                          "white-line-preview-v4" if trend_weight else
                          "checked-prefix-v3" if switch_cost else
                          "line-direction-v2" if direction_weight else
                          "curvature-continuity-v1" if curvature_rate_weight else PLANNER_VERSION)

    prefix = None
    if previous is not None and len(x):
        # Evaluate the common near segment independently of the proposed endpoint.
        end = min(x[0]+4., previous[-1, 0])
        for trim in (0., .6, 1.2, 1.8):
            limit = end-trim
            if limit-x[0] < 1.20:
                break
            stations_near = np.linspace(x[0], limit, int(np.ceil((limit-x[0])/.04))+1)
            old_near = _previous_on_grid(stations_near, previous)
            if old_near is None:
                break
            tangent = np.gradient(old_near, stations_near, edge_order=2)
            if _checked_strip(camera, permitted, stations_near, old_near, tangent, config) is not None:
                prefix = (stations_near, old_near)
                break
    result.metrics["near_prefix_verified"] = prefix is not None

    def select(n, seed=None, short=False, steady=False, hold=False):
        ground_x = np.linspace(x[0], x[n], max(3, int(np.ceil((x[n]-x[0])/.04))+1))
        prior = _previous_on_grid(ground_x, previous)
        if seed is None and prior is None:
            return False
        offsets = _shape_candidates(x[:n+1], seed, ground_x) if seed is not None else prior[None, :]
        if terminal_target is not None:
            goal_x, goal_y = terminal_target
            length_x = ground_x[-1]-ground_x[0]
            progress = np.clip(length_x/max(goal_x-ground_x[0], .25), 0., 1.)
            goal_y *= progress
            if seed is not None:
                # Smooth alternatives with zero initial heading. The endpoint
                # comes from the mouth measured in this frame.
                t = (ground_x-ground_x[0])/length_x
                terminal = goal_y*np.array([.65, .82, 1.])[None, :, None]
                slope_x = terminal*np.array([1., 1.5, 2.])[None, None, :]
                t = t[:, None, None]
                curves = terminal*(3*t**2-2*t**3) + slope_x*(t**3-t**2)
                offsets = np.vstack((offsets, curves.reshape(len(ground_x), -1).T))
        trend_start = trend_end = len(offsets)
        target_y = target_heading = confidence = None
        if trend is not None:
            target_y = np.interp(ground_x, trend_x, trend.offset)
            target_heading = np.interp(ground_x, trend_x, trend.heading)
            confidence = np.interp(ground_x, trend_x, trend.confidence)
            if seed is not None:
                guided = _trend_seeds(ground_x, offsets, target_y, confidence, min(1., trend_weight/2.))
                if guided is not None:
                    offsets = np.vstack((offsets, guided))
                    trend_end = len(offsets)
        curvature_start = curvature_end = len(offsets)
        if trend is not None and line_curvature_weight:
            curvature_reference = np.interp(ground_x, trend_x, trend.observed_curvature)
            curvature_confidence = np.interp(ground_x, trend_x, trend.curvature_confidence)
            if seed is not None and detour is None and not obstacle_ahead:
                guided_curve = _curvature_seeds(ground_x, offsets, curvature_reference, curvature_confidence)
                if guided_curve is not None:
                    offsets = np.vstack((offsets, guided_curve))
                    curvature_end = len(offsets)
        else:
            curvature_reference = curvature_confidence = None
        if seed is not None and detour is not None:
            motion_seeds = detour.motion_seeds(ground_x, offsets)
            if motion_seeds is not None:
                offsets = np.vstack((offsets, motion_seeds))
        course_y = course_slope = None
        if forward_tangent is not None:
            course_y, course_slope = forward_course(ground_x, forward_tangent)
            if seed is not None:
                offsets = np.vstack((offsets, course_y))
        splice_start = splice_end = len(offsets)
        retained = 0.
        if seed is not None and prefix is not None and switch_cost:
            joined, retained = _prefix_splices(ground_x, offsets, prefix, previous)
            if joined is not None:
                offsets = np.vstack((offsets, joined))
                splice_end = len(offsets)
        if prior is not None and seed is not None:
            offsets = np.vstack((offsets, prior))
        (slopes, length, energy, max_curvature, spare, clearance_cost, line_cost, minimum_line_gap,
         scores, variation, rate_energy, curvature) = _score_candidates(
             ground_x, offsets, config, road_free, line_curves, line_gap_m, curvature_rate_weight, detour)
        side_cost = np.zeros_like(scores)
        motion_cost = np.zeros_like(scores)
        if detour is not None:
            passing_sides = detour.sides(ground_x, offsets)
            side_cost = detour.side_cost(passing_sides)
            motion_cost = detour.motion_cost(ground_x, offsets, passing_sides)
            scores += side_cost + motion_cost
        heading_support = 0.
        if direction_curves:
            target_yaw, direction_confidence = _heading_reference(ground_x, direction_curves, previous)
            heading_support = float(np.mean(direction_confidence))
            error = np.sin(np.arctan(slopes)-target_yaw)**2
            scores += direction_weight*np.sum(error*direction_confidence, axis=1)*(ground_x[1]-ground_x[0])
        trend_cost = np.zeros_like(scores)
        curvature_cost = np.zeros_like(scores)
        if confidence is not None:
            trend_cost = trend_weight*_trend_score(ground_x, offsets, slopes, target_y, target_heading, confidence)
            if curvature_confidence is not None:
                curvature_cost = line_curvature_weight*_curvature_reference_score(
                    ground_x, curvature, curvature_reference, curvature_confidence)
            scores += trend_cost+curvature_cost
        result.metrics["candidates_scored"] += len(scores)
        near = ground_x <= ground_x[0] + 2.6
        branch_cost = np.zeros(len(offsets))
        if course_y is not None:
            lead = ground_x <= ground_x[0]+3.6
            lateral_error = offsets[:, lead]-course_y[lead]
            heading_error = np.arctan(slopes[:, lead])-np.arctan(course_slope[lead])
            branch_cost = np.mean(2.4*lateral_error**2 + heading_error**2, axis=1)
            scores += branch_cost
        if terminal_target is not None:
            scores += 3.*(offsets[:, -1]-goal_y)**2
        heading_cost = np.zeros(len(offsets))
        if heading_reference_rad is not None and heading_weight:
            heading_cost = heading_weight*heading_preference_cost(ground_x, offsets, slopes, heading_reference_rad)
            scores += heading_cost
        lane_heading = np.zeros(len(offsets))
        if lane_heading_curves and lane_heading_weight:
            lane_heading = lane_heading_weight*lane_heading_cost(ground_x, offsets, slopes, lane_heading_curves)
            scores += lane_heading
        turn_effort = np.zeros(len(offsets))
        if lya_preferred_curvature is not None:
            excess = np.maximum(0., np.abs(curvature)-lya_preferred_curvature)**2
            segment_lengths = np.hypot(np.diff(ground_x), np.diff(offsets, axis=1))
            turn_effort = LYA_EXCESS_CURVATURE_WEIGHT*np.sum(
                .5*(excess[:, :-1]+excess[:, 1:])*segment_lengths, axis=1)
            scores += turn_effort
        prior_checked = None
        shift = np.zeros(len(offsets))
        changed = np.zeros(len(offsets), dtype=bool)
        heading_delta = np.zeros(len(offsets))
        if prior is not None and np.isfinite(scores[-1]):
            result.metrics["candidates_checked"] += 1
            prior_checked = _checked_strip(camera, permitted, ground_x, prior, slopes[-1], config)
        if prefix is not None:
            stations_near, old_near = prefix
            overlap = ground_x <= stations_near[-1]
            if np.count_nonzero(overlap) >= 3:
                aligned = np.interp(ground_x[overlap], stations_near, old_near)
                shift = np.sqrt(np.mean((offsets[:, overlap]-aligned)**2, axis=1))
                changed = shift >= .08
                # A verified common prefix supplies a heading reference in the current ego frame.
                old_slope = np.gradient(aligned, ground_x[overlap], edge_order=2)
                yaw_error = np.arctan(slopes[:, overlap])-np.arctan(old_slope)
                heading_delta = np.sqrt(np.mean(yaw_error**2, axis=1))
                scores += switch_cost*(changed + shift + 1.8*heading_delta)
        if seed is None:
            if not short and branch_cost[0] > .075:
                result.metrics["branch_triggered_search"] = True
                return False
            if steady and (prefix is None or max_curvature[0] > .15 or np.max(np.abs(slopes[0, near])) > .20):
                return False
            # A newly visible turn can justify a new search before the old
            # straight prefix actually touches a marking or the road boundary.
            if not short and not hold and confidence is not None and trend_weight >= 1.:
                look = ground_x <= ground_x[0]+3.4
                w = confidence[look]
                yaw_error = np.abs(np.arctan(slopes[0, look])-target_heading[look])
                if (np.mean(w) >= .24 and np.average(yaw_error, weights=w) >= .095 and
                        np.max(np.abs(target_heading[look])) >= .09):
                    result.metrics["line_trend_triggered_search"] = True
                    return False
            if prior_checked is None or (not short and np.min(spare[0, near]) < .09):
                return False
            if not short and solid_distance is not None and np.any((prior_checked[2] != 0) & solid):
                return False

        best, best_score = None, np.inf
        horizon_start = result.metrics["candidates_checked"]
        for k in np.argsort(scores, kind="stable"):
            if scores[k] >= best_score:
                break
            is_prior = prior is not None and k == len(offsets)-1
            if is_prior:
                checked = prior_checked
            else:
                checked_count = result.metrics["candidates_checked"]
                if max_strip_checks and (checked_count >= max_strip_checks or checked_count-horizon_start >= 36):
                    result.metrics["search_budget_hit"] = True
                    continue
                result.metrics["candidates_checked"] += 1
                checked = _checked_strip(camera, permitted, ground_x, offsets[k], slopes[k], config)
            if checked is None:
                continue
            contact_m, contact_px = _solid_contact(camera, checked[2], solid) if solid_distance is not None else (0., 0)
            score = scores[k]+solid_weight*contact_m
            if score < best_score:
                best, best_score = (k, checked, contact_m, contact_px), score
        if best is None:
            return False
        k, checked, contact_m, contact_px = best
        if course_y is not None:
            result.metrics["branch_course_cost"] = float(branch_cost[k])
        result.path, result.center_uv, result.band = checked
        result.reason = "full_band" if n == len(x)-1 else "limited_band"
        turn = np.flatnonzero(np.abs(result.path[:, 2]) >= .07)
        is_prior = prior is not None and k == len(offsets)-1
        update = "reuse" if is_prior else "refresh"
        selected_splice = splice_start <= k < splice_end
        if selected_splice:
            update = "splice"
        elif previous is not None and not is_prior:
            update = "replace" if prefix is None or changed[k] else "adjust"
        if short:
            update = "safe_prefix"
        if curvature_confidence is not None:
            supported = curvature_confidence >= .20
            if np.any(supported):
                observed = curvature_reference[supported]
                weights = curvature_confidence[supported]
                error = curvature[k, supported]-observed
                result.metrics.update(
                    white_curvature_reference_inv_m=float(np.average(np.abs(observed), weights=weights)),
                    white_curvature_error_rms_inv_m=float(np.sqrt(np.average(error**2, weights=weights))),
                    white_curvature_gain_peak=float(np.max(curvature_gain(observed))),
                    white_curvature_support_m=float(np.count_nonzero(supported)*(ground_x[1]-ground_x[0])))
        result.metrics.update(length_m=float(length[k]), verified_end_m=float(x[n]),
                              near_heading_rad=float(np.interp(ground_x[0]+.6, ground_x, result.path[:, 2])),
                              turn_onset_m=float(ground_x[turn[0]]) if len(turn) else None,
                              near_clearance_m=float(max(0., spare[k, near].min())),
                              clearance_cost=float(clearance_cost[k]), line_clearance_cost=float(line_cost[k]),
                              min_line_gap_m=float(minimum_line_gap[k]) if np.isfinite(minimum_line_gap[k]) else None,
                              curvature_energy_inv_m=float(energy[k]), max_curvature_inv_m=float(max_curvature[k]),
                              curvature_variation_inv_m=float(variation[k]),
                              curvature_rate_energy_inv_m3=float(rate_energy[k]),
                              path_update=update,
                              retained_prefix_m=float(retained if selected_splice else
                                                      ground_x[-1]-ground_x[0] if short else 0.),
                              overlap_rms_m=float(shift[k]) if prefix is not None else None,
                              overlap_heading_rms_rad=float(heading_delta[k]) if prefix is not None else None,
                              avoidance_side_cost=float(side_cost[k]),
                              obstacle_motion_cost=float(motion_cost[k]),
                              heading_reference_support=heading_support,
                              line_trend_cost=float(trend_cost[k]),
                              white_curvature_cost=float(curvature_cost[k]),
                              white_curvature_seed=bool(curvature_start <= k < curvature_end),
                              line_trend_seed=bool(trend_start <= k < trend_end),
                              line_trend_near_yaw_rad=(float(np.interp(ground_x[0]+1.55, ground_x, target_heading))
                                                       if confidence is not None else None),
                              line_trend_near_support=(float(np.mean(confidence[near]))
                                                       if confidence is not None else 0.),
                              solid_overlap_px=contact_px, solid_contact_m=contact_m,
                              solid_cost=float(solid_weight*contact_m),
                              score=float(best_score), heading_preference_cost=float(heading_cost[k]),
                              lane_heading_cost=float(lane_heading[k]), turn_effort_cost=float(turn_effort[k]),
                              band_pixels=int(np.count_nonzero(result.band)))
        return True

    first = max(1, int(np.searchsorted(x, config.min_lookahead_m)))
    center = len(lateral)//2

    def reuse(n, steady=False, hold=False):
        return ((reuse_before_search or (steady and previous is not None)) and n >= first and
                free[0, center] >= _half_width(config, 0.) and select(n, steady=steady, hold=hold))

    def search_grid(n):
        result.metrics["searched"] = True
        return _reachable_bands(free[:2*n+1], lateral, config, solid_distance, solid_weight,
                                road_free, line_distance, line_gap_m)

    def try_terminal(parents, states, n):
        paths = np.array([_trace_windows(parents, n, h, col) for h, col in _terminal_states(states)])
        if not len(paths):
            return False
        if (free[:2*n+1, center] >= _half_width(config, 0.)).all():
            paths = np.vstack((paths, np.full((1, n+1), center)))
        return select(n, lateral[paths])

    if target < full:
        if reuse(target, steady=True):
            result.reason = "full_band"
            result.metrics["straight_reuse_past_refresh"] = not reuse_before_search
            return result
        parents, history = search_grid(target)
        if len(history) > target and try_terminal(parents, history[target], target):
            result.reason = "full_band"
            return result
        result.metrics.update(target_end_m=float(x[full]), horizon_mode="full_fallback")

    if target == full and hold_straight and not obstacle_ahead and detour is None and straight_lookahead_m > 0.:
        # A transient white-line disagreement can defer a fresh search for one
        # frame, provided the old straight strip still passes today's checks.
        limit = int(np.searchsorted(x, straight_lookahead_m+1e-8, side="right")-1)
        imminent = False
        if preview is not None:
            strong = ((trend_x <= x[0]+2.2) & (preview.curvature_confidence >= .30) &
                      (np.abs(preview.observed_curvature) > .055))
            imminent = np.count_nonzero(strong)*(trend_x[1]-trend_x[0]) >= .35
        if first <= limit < full and not imminent and reuse(limit, steady=True, hold=True):
            result.reason = "full_band"
            result.metrics.update(target_end_m=float(x[limit]), horizon_mode="straight_hold")
            return result

    if reuse(full):
        return result
    parents, history = search_grid(full)
    if not history:
        result.reason = "start_footprint_blocked"
        return result
    if len(history) <= first:
        result.reason = "insufficient_visible_band"
    n = len(history)-1
    while n >= first:
        checked = result.metrics["candidates_checked"]
        if max_strip_checks and checked >= max_strip_checks:
            result.metrics["search_budget_hit"] = True
            break
        if try_terminal(parents, history[n], n):
            return result
        # Once nearby horizons have used over half the budget, reserve the
        # remaining checks for meaningfully shorter bands before the safe prefix.
        if max_strip_checks and result.metrics["candidates_checked"] >= .55*max_strip_checks and n > first:
            n = max(first, n-round(1.4/STATION_STEP))
            result.metrics["coarse_horizon_search"] = True
        else:
            n -= 1
    if max_strip_checks and prefix is not None:
        n = np.searchsorted(x, prefix[0][-1], side="right")-1
        if n > 0 and x[n]-x[0] >= 1.2:
            select(n, short=True)
    return result
