"""Stage 1: infer semantic masks from camera pixels and project the corridor."""
import cv2
import numpy as np

from optimization_oa.geometry import GroundCamera
from .common import LANE_KEYS, encode_mask
from .rule_masks import CameraRules
from .red_signal import DEFAULT_RED_LENS_HEIGHT_M, detect_green_signals, detect_red_signals
from .markings import (double_white_mask, extend_visible_white_tracks, green_boundary_tracks,
                       marking_masks, marking_tracks, narrow_white_evidence, same_visible_stripe,
                       spans, visible_paint_pixels)
from .surface_markings import surface_markings

RULE_SET = "asphalt-green-crosswalk-v33"


def tolerant_center(xs, ys):
    fit = np.polyfit(xs, ys, min(2, len(xs)-1))
    residual = np.abs(np.polyval(fit, xs)-ys)
    keep = residual <= max(.24, 2.5*np.median(residual))
    if keep.sum() >= 5:
        fit = np.polyfit(xs[keep], ys[keep], min(2, keep.sum()-1))
    return np.clip(np.polyval(fit, xs), ys-.32, ys+.32)


def enclosed_asphalt_holes(frame, road, protected, camera=None):
    """Only recover speckles enclosed by pavement with matching local color."""
    h, w = road.shape
    holes = np.zeros_like(road, dtype=bool)
    _, labels, stats, _ = cv2.connectedComponentsWithStats((~road).astype(np.uint8))
    for index, (x, y, width, height, area) in enumerate(stats[1:], 1):
        if area > 24 or x == 0 or y == 0 or x+width >= w or y+height >= h:
            continue
        cols = slice(x-1, x+width+1)
        rows = slice(y-1, y+height+1)
        local = labels[rows, cols] == index
        blocked = protected[rows, cols]
        if np.any(local & blocked):
            continue
        if area > 12:
            # A few extra pixels are acceptable only when the calibrated
            # ground footprint is still a texture-sized speckle.
            if camera is None:
                continue
            corners = np.array([[x-.5, y-.5], [x+width-.5, y+height-.5],
                                [x+width-.5, y-.5], [x-.5, y+height-.5]])
            try:
                ground = camera.image_to_ground(corners)
            except ValueError:
                continue
            extent = np.ptp(ground, axis=0)
            if not np.isfinite(extent).all() or np.linalg.norm(extent) > .055:
                continue
        ring = (cv2.dilate(local.astype(np.uint8), np.ones((3, 3), np.uint8)) != 0) & ~local
        adjacent = road[rows, cols] & ~blocked
        if not ring.any() or not np.all(adjacent[ring]):
            continue
        colors = frame[rows, cols].astype(float)
        reference = np.median(colors[ring], axis=0)
        delta = colors[local]-reference
        worst = np.max(np.abs(delta), axis=1)
        if area <= 12:
            matches = np.max(worst) <= 20
        else:
            # Allow local texture variation in mostly matching dark pavement.
            matches = (np.percentile(worst, 85) <= 20 and np.max(worst) <= 40 and
                       np.max(colors[local]) <= 135)
        if matches:
            holes[rows, cols] |= local
    return holes


def green_surface(frame, hsv, roi_top_ratio):
    """Veto green paint and turf, including dark green in the camera shadows."""
    blue, green, red = np.moveaxis(frame.astype(np.int16), -1, 0)
    hue, sat, _ = np.moveaxis(hsv, -1, 0)
    hue_matches = (hue >= 33) & (hue <= 105)
    strong = hue_matches & (sat >= 21) & (green-blue >= 5) & (green-red >= 6)
    fringe = hue_matches & (sat >= 16) & (green-blue >= 2) & (green-red >= 4)
    top = int(np.ceil(frame.shape[0]*roi_top_ratio))
    strong[:top] = False
    fringe[:top] = False
    _, labels, stats, _ = cv2.connectedComponentsWithStats(strong.astype(np.uint8))
    region = stats[:, cv2.CC_STAT_AREA] >= 12
    region[0] = False
    coherent = region[labels]
    # Preserve edges of green regions while rejecting single asphalt texture pixels.
    nearby = cv2.dilate(coherent.astype(np.uint8), np.ones((3, 3), np.uint8)) != 0
    return coherent | (fringe & nearby)


def recover_clipped_paint(hsv, asphalt, road_support, protected, camera):
    """Recover the visible pavement edge of a white stroke cut by the camera."""
    height, width = asphalt.shape
    rows = np.arange(max(int(np.ceil(height*camera.roi_top_ratio)), height-72), height)
    recovered = np.zeros_like(asphalt)
    if len(rows) < 3:
        return recovered
    try:
        forward, scale, _ = camera.image_row_calibration(rows)
    except ValueError:
        return recovered
    near = (forward >= forward[-1]) & (forward-forward[-1] <= .28)
    rows, forward, scale = rows[near], forward[near], scale[near]
    if len(rows) < 3:
        return recovered

    sat, value = hsv[rows, :, 1], hsv[rows, :, 2]
    blocked = protected[rows]
    white = (sat <= 90) & (value >= 135) & ~blocked
    _, labels, stats, _ = cv2.connectedComponentsWithStats(white.astype(np.uint8))
    pavement = asphalt[rows] & ~blocked
    road_evidence = road_support[rows] & ~blocked
    columns = np.arange(width)
    index = np.arange(len(rows))[:, None]
    pale = value.astype(np.int16)
    accepted = np.zeros_like(white)
    for label in np.unique(labels[-1]):
        if (label == 0 or np.count_nonzero(labels[-1] == label)*scale[-1] < .10):
            continue
        stroke = labels == label
        area = stats[label, cv2.CC_STAT_AREA]

        # A cropped or joined stroke may have only one visible asphalt flank.
        # Bound recovery to a short distance from that flank, through visible paint.
        barrier = ~(stroke | pavement)
        left = np.maximum.accumulate(np.where(pavement, columns, -1), axis=1)
        left_barrier = np.maximum.accumulate(np.where(barrier, columns, -1), axis=1)
        right = np.minimum.accumulate(np.where(pavement, columns, width)[:, ::-1], axis=1)[:, ::-1]
        right_barrier = np.minimum.accumulate(np.where(barrier, columns, width)[:, ::-1], axis=1)[:, ::-1]
        left_tone = np.take_along_axis(pale, np.maximum(left, 0), axis=1)
        right_tone = np.take_along_axis(pale, np.minimum(right, width-1), axis=1)
        from_left = ((left > left_barrier) & ((columns-left)*scale[:, None] <= .18)
                     & (pale-left_tone >= 18))
        from_right = ((right < right_barrier) & ((right-columns)*scale[:, None] <= .18)
                      & (pale-right_tone >= 18))

        # A transverse stroke can have its near flank completely out of view.
        ahead = np.maximum.accumulate(np.where(pavement, index, -1), axis=0)
        ahead_barrier = np.maximum.accumulate(np.where(barrier, index, -1), axis=0)
        seed_row = np.maximum(ahead, 0)
        from_ahead = ((ahead > ahead_barrier) & (forward[seed_row]-forward[:, None] <= .12)
                      & (pale-pale[seed_row, columns] >= 18))
        supported = stroke & (from_left | from_right | from_ahead)
        if np.count_nonzero(stroke & road_evidence) < .20*area:
            # A white junction stroke clipped at the bottom can be absent
            # from the road mask even though asphalt bounds it in the image.
            # Use the local flanks only when they support nearly the whole
            # neutral stroke, including evidence from two independent axes.
            if (np.count_nonzero(supported) < .90*area or
                    np.count_nonzero(stroke & from_ahead) < .30*area or
                    np.count_nonzero(stroke & from_ahead & (from_left | from_right)) < .12*area or
                    np.median(sat[stroke]) > 30):
                continue
        accepted |= supported
    recovered[rows] = accepted
    return recovered


def recover_connected_asphalt(frame, road, protected, camera):
    # Close to the car the same contiguous surface can receive very different
    # road scores across a dash or seam. Calibrate its appearance from this image.
    recovered = np.zeros_like(road)
    uv, depth = camera.ground_to_image([[7., -4.], [7., 4.]])
    if np.any(depth <= .05) or not np.isfinite(uv).all():
        return recovered
    top = int(np.ceil(max(camera.height*camera.roi_top_ratio, uv[:, 1].max())))
    if top >= camera.height - 2:
        return recovered

    local = cv2.medianBlur(frame[top:], 5)
    hsv = cv2.cvtColor(local, cv2.COLOR_BGR2HSV)
    dark = (hsv[:, :, 1] <= 85) & (hsv[:, :, 2] <= 165) & ~protected[top:]
    evidence = road[top:] & dark
    if np.count_nonzero(evidence) < 400:
        return recovered
    color = np.median(local[evidence], axis=0)
    compatible = dark & (np.max(np.abs(local-color), axis=2) <= 18.)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(compatible.astype(np.uint8))
    count = np.bincount(labels[evidence & compatible], minlength=len(stats))
    supported = count >= np.maximum(60, .025*stats[:, cv2.CC_STAT_AREA])
    supported[0] = False
    recovered[top:] = supported[labels] & ~road[top:]
    return recovered


def recover_near_seam_asphalt(frame, hsv, road, protected, camera):
    """Join color-matched pavement across a narrow dark texture seam near the car."""
    recovered = np.zeros_like(road)
    uv, depth = camera.ground_to_image([[1.75, 0.]])
    if depth[0] <= .05 or not np.isfinite(uv).all():
        return recovered
    top = int(np.clip(np.ceil(uv[0, 1]), camera.height*camera.roi_top_ratio, camera.height))
    if camera.height-top < 9:
        return recovered

    near = np.s_[top:, :]
    local = cv2.medianBlur(frame[near], 5)
    tone = cv2.cvtColor(local, cv2.COLOR_BGR2HSV)
    visible = (tone[:, :, 1] <= 85) & (tone[:, :, 2] <= 165) & ~protected[near]
    evidence = road[near] & visible
    if np.count_nonzero(evidence) < 400:
        return recovered
    color = np.median(local[evidence], axis=0)
    compatible = visible & (np.max(np.abs(local-color), axis=2) <= 18)
    closed = cv2.morphologyEx(compatible.astype(np.uint8), cv2.MORPH_CLOSE,
                              cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)),
                              borderType=cv2.BORDER_REPLICATE) != 0
    sat, value = hsv[near][:, :, 1], hsv[near][:, :, 2]
    seam = closed & ~compatible & ~protected[near] & (sat <= 100) & (value <= color.max()-12)
    if not seam.any():
        return recovered

    _, labels, stats, _ = cv2.connectedComponentsWithStats((compatible | seam).astype(np.uint8))
    supports = np.bincount(labels[evidence & compatible], minlength=len(stats))
    seam_regions = np.bincount(labels[seam], minlength=len(stats)) > 0
    observed = seam_regions & (supports >= np.maximum(200, .15*stats[:, cv2.CC_STAT_AREA]))
    observed[0] = False
    recovered[near] = observed[labels] & ~road[near]
    return recovered


def recover_near_asphalt(frame, asphalt, protected, brightness, camera):
    """Recover bottom-edge asphalt supported by the same image at close range."""
    near_range_m = .32
    h, w = asphalt.shape
    rows = np.arange(max(int(np.ceil(h*camera.roi_top_ratio)), h-72), h)
    recovered = np.zeros_like(asphalt)
    if len(rows) < 2:
        return recovered
    try:
        forward, _, _ = camera.image_row_calibration(rows)
    except ValueError:
        return recovered
    close = (forward >= forward[-1]) & (forward-forward[-1] <= near_range_m)
    rows, forward = rows[close], forward[close]
    if len(rows) < 2:
        return recovered

    # Original road in a small neighbourhood is required to seed each column.
    floor = asphalt[rows]
    supported = cv2.boxFilter(floor.astype(np.uint8), cv2.CV_32S, (9, 1),
                              normalize=False, borderType=cv2.BORDER_CONSTANT) >= 8
    # Use local material colour. Individual asphalt grains can be much
    # brighter or more saturated than the surface surrounding them.
    smoothed = cv2.medianBlur(frame[rows], 5)
    hsv = cv2.cvtColor(smoothed, cv2.COLOR_BGR2HSV)
    dark = (hsv[:, :, 1] <= 100) & (hsv[:, :, 2] <= brightness) & ~protected[rows]
    indices = np.arange(len(rows))[:, None]
    seed = np.maximum.accumulate(np.where(floor & supported & dark, indices, -1), axis=0)
    barrier = np.maximum.accumulate(np.where(~dark, indices, -1), axis=0)
    anchor = np.maximum(seed, 0)
    local = smoothed.astype(np.int16)
    reference = local[anchor, np.arange(w)]
    matching = np.max(np.abs(local-reference), axis=2) <= 20
    recovered[rows] = ~floor & (seed > barrier) & dark & matching
    return recovered


def recover_compact_dark_gaps(asphalt, hsv, protected, camera):
    # Thin cracks may have a local branch, so a single horizontal scan sees
    # one unbounded side. Confirm compact gaps from the surrounding asphalt.
    h, w = asphalt.shape
    top = int(np.ceil(camera.height*camera.roi_top_ratio))
    close = cv2.morphologyEx(asphalt.astype(np.uint8), cv2.MORPH_CLOSE,
                             np.ones((7, 7), np.uint8), borderType=cv2.BORDER_REPLICATE)
    possible = (close != 0) & ~asphalt & ~protected & (hsv[:, :, 1] <= 90) & (hsv[:, :, 2] <= 145)
    possible[:top] = False
    result = np.zeros_like(asphalt)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(possible.astype(np.uint8))
    for i, (u, v, width, height, area) in enumerate(stats[1:], 1):
        if area > 120:
            continue
        corners = [[u-.5, v-.5], [u+width-.5, v+height-.5],
                   [u-.5, v+height-.5], [u+width-.5, v-.5]]
        try:
            extent = np.ptp(camera.image_to_ground(corners), axis=0)
        except ValueError:
            continue
        if np.linalg.norm(extent) > .085:
            continue
        sl = np.s_[max(top, v-1):min(h, v+height+1), max(0, u-1):min(w, u+width+1)]
        hole = labels[sl] == i
        rim = (cv2.dilate(hole.astype(np.uint8), np.ones((3, 3), np.uint8)) != 0) & ~hole
        flanks = asphalt[sl] & rim
        if not rim.any() or np.count_nonzero(flanks) < .78*rim.sum():
            continue
        if np.median(hsv[sl][hole, 2]) <= np.median(hsv[sl][flanks, 2]) + 16:
            result[sl] |= hole
    return result


def recover_surface_seams(asphalt, hsv, protected, camera, white_paint=None):
    """Repair only locally supported material gaps in the near pavement."""
    uv, depth = camera.ground_to_image([[3.5, 0.]])
    result = np.zeros_like(asphalt)
    if depth[0] <= .05 or not np.isfinite(uv).all():
        return result
    top = int(np.clip(np.ceil(uv[0, 1]), camera.height*camera.roi_top_ratio, camera.height))
    pavement = asphalt[top:].astype(np.uint8)
    if pavement.shape[0] < 5:
        return result
    forbidden = cv2.dilate(protected[top:].astype(np.uint8), np.ones((3, 3), np.uint8)) != 0
    closed = cv2.morphologyEx(pavement, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8),
                              borderType=cv2.BORDER_REPLICATE)
    count = cv2.boxFilter(pavement, cv2.CV_32S, (7, 7), normalize=False)
    sat, value = hsv[top:, :, 1], hsv[top:, :, 2]
    supported_gap = (closed != 0) & ~asphalt[top:] & (count >= 29) & ~forbidden & (sat <= 90)
    result[top:] = supported_gap & (value <= 150)
    if white_paint is not None:
        w = camera.width
        # Preserve the road at the anti-aliased edge of a stroke surrounded
        # by verified pavement. Never extend a stroke into a forbidden layer.
        paint_edge = cv2.dilate(white_paint[top:].astype(np.uint8), np.ones((5, 5), np.uint8)) != 0
        neutral_white = (sat <= 45) & (value > 150) & ~forbidden
        result[top:] |= supported_gap & paint_edge & neutral_white
        gaps = (~asphalt[top:]) & neutral_white
        _, labels, stats, _ = cv2.connectedComponentsWithStats(gaps.astype(np.uint8))
        for label, (u, v, width, height, area) in enumerate(stats[1:], 1):
            if (area > 160 or not 0 < u < w-width or
                    not 0 < v < len(pavement)-height):
                continue
            roi = np.s_[v-1:v+height+1, u-1:u+width+1]
            gap = labels[roi] == label
            rim = (cv2.dilate(gap.astype(np.uint8), np.ones((3, 3), np.uint8)) != 0) & ~gap
            if not pavement[roi][rim].all() or not np.any(paint_edge[roi] & rim):
                continue
            corners = [[u-.5, top+v-.5], [u+width-.5, top+v+height-.5]]
            if np.linalg.norm(np.ptp(camera.image_to_ground(corners), axis=0)) <= .25:
                result[top:][roi] |= gap
    return result


def recover_clipped_crosswalk(hsv, asphalt, protected, camera):
    # A group of coarse stripes can be clipped before the ground fit has
    # enough longitudinal support. Only fill paint bracketed by actual asphalt.
    top = max(int(np.ceil(camera.height*camera.roi_top_ratio)), camera.height-round(.265*camera.height))
    rows = np.arange(top, camera.height)
    if len(rows) < 3:
        return np.zeros_like(asphalt)
    try:
        forward, scale, _ = camera.image_row_calibration(rows)
    except ValueError:
        return np.zeros_like(asphalt)
    white = (hsv[:, :, 1] <= 85) & (hsv[:, :, 2] >= 155) & ~protected
    white[:top] = False
    # Keep the existing near-field group test. Only confirmed stripe
    # components can extend up to the farther cut, and still need both flanks.
    tip_white = white.copy()
    tip_white[rows] &= ((forward-forward[-1]) <= 1.05)[:, None]
    white[rows] &= ((forward-forward[-1]) <= .72)[:, None]
    _, labels = cv2.connectedComponents(white.astype(np.uint8))
    supported = supported_paint_pixels(white, asphalt, protected, camera, max_gap=.49)
    bottom_bars = []
    for label in np.unique(labels[-1, white[-1]]):
        # A stripe may touch the image side at the bottom and have both
        # asphalt flanks only higher up. It can confirm the group without
        # opening any part of its own pixels that lacks two-flank support.
        columns = np.flatnonzero(labels[-1] == label)
        touching_side = columns[0] == 0 or columns[-1] == camera.width-1
        width = len(columns)*scale[-1]
        component = labels == label
        if (.21 <= width <= .49 and (np.any(supported[-1, columns]) or touching_side) and
                np.count_nonzero(supported & component) >= 12):
            bottom_bars.append((columns.mean()*scale[-1], label))
    # Only a wide, widely spaced pair can confirm a crop before longitudinal
    # fitting. A double solid pair has a center separation of at most .55 m.
    group = set()
    bottom_bars.sort()
    for (left, a), (right, b) in zip(bottom_bars, bottom_bars[1:]):
        if .57 <= right-left <= 1.22:
            group.update((a, b))
    confirmed = supported & np.isin(labels, list(group))
    oblique = recover_oblique_crosswalk(tip_white, asphalt, protected, camera)
    if not confirmed.any():
        return oblique
    _, tip_labels = cv2.connectedComponents(tip_white.astype(np.uint8))
    tip_supported = supported_paint_pixels(tip_white, asphalt, protected, camera, max_gap=.49)
    return confirmed | oblique | (tip_supported & np.isin(tip_labels, np.unique(tip_labels[confirmed])))


def recover_oblique_crosswalk(white, asphalt, protected, camera):
    # Image-row thickness grows when a stripe is seen at an angle. Fit the
    # clipped components on the road plane and compare their true widths.
    recovered = np.zeros_like(asphalt)
    if not white[-1].any():
        return recovered
    _, labels, stats, _ = cv2.connectedComponentsWithStats(white.astype(np.uint8))
    bars = []
    for label, (u, v, width, height, area) in enumerate(stats[1:], 1):
        bottom_crop = v+height == camera.height
        side_crop = u == 0 or u+width == camera.width
        if not (bottom_crop or side_crop) or area < 80 or height < 12:
            continue
        patch = (labels[v:v+height, u:u+width] == label).astype(np.uint8)
        contour = cv2.findContours(patch, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        outline = np.concatenate(contour).reshape(-1, 2) + [u, v]
        try:
            ground = camera.image_to_ground(outline).astype(np.float32)
        except ValueError:
            continue
        rect = cv2.minAreaRect(ground)
        box = cv2.boxPoints(rect)
        sides = np.roll(box, -1, axis=0) - box
        lengths = np.linalg.norm(sides, axis=1)
        if lengths.min() < .10 or lengths.min() > .51:
            continue
        # At the side crop the missing asphalt flank may be out of frame.
        # Only the pixels with verified support will be recovered.
        min_support = (.42 if side_crop else .65)*area
        unit_sides = sides[:2] / lengths[:2, None]
        bars.append((label, ground, unit_sides, lengths[:2], min_support, bottom_crop))
    if len(bars) < 2:
        return recovered

    supported = supported_paint_pixels(white, asphalt, protected, camera, max_gap=.56)
    support_counts = np.bincount(labels[supported], minlength=len(stats))
    for label, outline, axes, dimensions, min_support, bottom_crop in bars:
        if support_counts[label] < min_support:
            continue
        for along, across in ((0, 1), (1, 0)):
            if dimensions[along] < .26 or not .29 <= dimensions[across] <= .51:
                continue
            direction = axes[along] if axes[along, 0] >= 0 else -axes[along]
            perpendicular = np.array([-direction[1], direction[0]])
            cross = outline @ perpendicular
            cross_at = .5*(cross.min()+cross.max())
            tip = np.max(outline @ direction)
            for other, other_outline, other_axes, _, other_support, other_at_bottom in bars:
                if other == label or not (bottom_crop or other_at_bottom) or support_counts[other] < other_support:
                    continue
                # Both bars may be short. The correct axis places them
                # side by side with coincident visible ends.
                other_cross = other_outline @ perpendicular
                other_long = other_outline @ direction
                spacing = abs(.5*(other_cross.min()+other_cross.max())-cross_at)
                width, length = np.ptp(other_cross), np.ptp(other_long)
                parallel = np.max(np.abs(other_axes @ direction)) >= .978
                # A bottom fragment can be triangular, with its longest
                # outline edge set by the crop rather than the stripe.
                clipped_shape = (other_at_bottom and .10 <= length <= .40 and
                                 cv2.contourArea(other_outline) >= .38*width*length)
                if ((parallel or clipped_shape) and .57 <= spacing <= 1.22 and .29 <= width <= .51 and
                        length >= .10 and abs(np.max(other_long)-tip) <= .30):
                    recovered |= supported & ((labels == label) | (labels == other))
    return recovered


def recover_clipped_transverse(hsv, asphalt, protected, camera, *, floor_paint=False):
    top = max(int(np.ceil(camera.height*camera.roi_top_ratio)), camera.height-round(.26*camera.height))
    if floor_paint:
        far, _ = camera.ground_to_image([[4.5, 0.]])
        top = max(int(np.ceil(camera.height*camera.roi_top_ratio)), int(np.ceil(far[0, 1])))
    rows = np.arange(top, camera.height)
    recovered = np.zeros_like(asphalt)
    if len(rows) < 3:
        return recovered
    try:
        forward, scale, _ = camera.image_row_calibration(rows)
    except ValueError:
        return recovered
    blocked = protected[rows]
    floor = asphalt[rows] & ~blocked
    light = hsv[rows, :, 2].astype(np.int16)
    white = (hsv[rows, :, 1] <= 85) & (light >= 155) & ~blocked
    index = np.arange(len(rows))[:, None]
    columns = np.arange(camera.width)
    barrier = ~(floor | white)
    ahead = np.maximum.accumulate(np.where(floor, index, -1), axis=0)
    behind = np.minimum.accumulate(np.where(floor, index, len(rows))[::-1], axis=0)[::-1]
    first = ahead.clip(0, len(rows)-1)
    last = behind.clip(0, len(rows)-1)
    ahead_stop = np.maximum.accumulate(np.where(barrier, index, -1), axis=0)
    behind_stop = np.minimum.accumulate(np.where(barrier, index, len(rows))[::-1], axis=0)[::-1]
    thickness = forward[first]-forward[last]
    flank = np.maximum(light[first, columns], light[last, columns])
    bounded = (ahead > ahead_stop) & (behind < behind_stop) & (thickness <= .26)
    supported = white & bounded & (light >= flank+18)

    if floor_paint:
        # A short stripe can be part of a hatched island symbol or joined
        # ground mark. Restore confirmed floor pixels without treating the
        # symbol as a longitudinal reference.
        recovered[rows] = supported & (thickness <= .22) & (hsv[rows, :, 1] <= 45)
        return recovered
    _, labels, stats, _ = cv2.connectedComponentsWithStats(supported.astype(np.uint8))
    for label, (_, y, width, height, area) in enumerate(stats[1:], 1):
        span = width*scale[y+height//2]
        depth = forward[y]-forward[y+height-1]
        if area >= 25 and span >= max(.58, 2.*depth):
            recovered[rows] |= labels == label

    # At the bottom crop the rear flank is outside the camera. Require an
    # unusually broad, straight visible paint edge against asphalt instead.
    clipped = (white & white[-1] & (ahead > ahead_stop) &
               (behind_stop == len(rows)) & (forward[first]-forward[-1] <= .17) &
               (light >= light[first, columns]+18))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(clipped.astype(np.uint8))
    for label, (u, y, width, height, area) in enumerate(stats[1:], 1):
        if y+height != len(rows) or width*scale[-1] < 1.05 or area < 80:
            continue
        patch = labels[:, u:u+width] == label
        visible = patch.any(axis=0)
        edge_u = u + np.flatnonzero(visible)
        edge_v = rows[np.argmax(patch[:, visible], axis=0)]
        try:
            x, lateral = camera.image_to_ground(np.column_stack((edge_u, edge_v))).T[:2]
        except ValueError:
            continue
        fit = np.polynomial.polynomial.polyfit(lateral, x, 1)
        residual = np.abs(x-np.polynomial.polynomial.polyval(lateral, fit))
        if abs(fit[1]) <= .45 and np.quantile(residual, .9) <= .035:
            recovered[rows] |= labels == label
    return recovered


def asphalt_and_paint(frame, hsv, road_support, marking, masks, blocked, camera):
    """Confirm dark asphalt and white pavement markings from the current RGB frame."""
    sat, value = hsv[:, :, 1], hsv[:, :, 2]
    h, w = value.shape
    seed = np.s_[round(.68*h):, round(.22*w):round(.78*w)]
    patch = value[seed][road_support[seed] & ~blocked[seed] & (sat[seed] <= 105) &
                        (value[seed] <= 170)]
    # Adapt within a fixed dark-to-medium-gray range for auto exposure and shade.
    brightness = float(np.clip(np.percentile(patch, 85)+28, 96, 170)) if len(patch) else 118.
    local_value = cv2.medianBlur(value, 11).astype(np.int16)
    relative_light = value.astype(np.int16)-local_value
    longitudinal = masks["solid"] | masks["dashed"] | masks["unknown"]
    painted_hint = (marking != 0) | (longitudinal != 0)
    # Mild bright-gray texture on asphalt is not itself white paint.
    strong_white = (sat <= 95) & (value >= 187)
    white = strong_white | ((sat <= 95) & (value >= max(135, brightness+3)) &
                            ((relative_light >= 18) | painted_hint))
    dark = ((cv2.medianBlur(value, 3) <= brightness) &
            (cv2.medianBlur(sat, 3) <= 105) & ~strong_white)
    asphalt = road_support & dark & ~blocked
    tone_veto = ~road_support | blocked | strong_white | (masks["double_white"] != 0)
    asphalt |= enclosed_asphalt_holes(frame, asphalt, tone_veto, camera)
    # Surface seams can split the segmentation even when matching dark
    # pavement is visible on both sides. Measure the gap on the ground.
    protected = blocked | strong_white | (masks["double_white"] != 0)
    asphalt |= supported_paint_pixels(dark & ~asphalt, asphalt, protected,
                                     camera, color=cv2.medianBlur(frame, 5), max_gap=.30)
    asphalt |= recover_compact_dark_gaps(asphalt, hsv, protected, camera)

    # A bright patch can be paint if marking evidence and pavement on both
    # sides support a thin strip at ground scale. A vehicle box has priority.
    confirmed = cv2.dilate(longitudinal, np.ones((5, 13), np.uint8)) != 0
    segmentation = cv2.dilate(marking.astype(np.uint8), np.ones((5, 9), np.uint8)) != 0
    evidence = confirmed | segmentation
    paint = supported_paint_pixels(white & evidence, asphalt, blocked, camera)
    # Near a dash, the marking segmenter can omit the entire visible strip.
    # Two close asphalt flanks and a thin, bright gap also confirm ground paint.
    near, depth = camera.ground_to_image([[4.2, -4.], [4.2, 4.]])
    if np.all(depth > .05) and np.isfinite(near).all():
        near_white = (sat <= 65) & (value >= max(140., brightness + 12.))
        near_white[:int(np.clip(np.ceil(near[:, 1].max()), 0, h))] = False
        protected = blocked | (masks["double_white"] != 0)
        paint |= supported_paint_pixels(near_white, asphalt, protected, camera, max_gap=.28)
    return asphalt, paint, brightness


def supported_paint_pixels(candidate, asphalt, protected, camera, color=None, max_gap=.40):
    """Limit a paint stroke or dark asphalt gap to two nearby pavement flanks."""
    h, w = candidate.shape
    far_uv, depth = camera.ground_to_image(np.array([[18., -4.], [18., 4.]]))
    top = int(np.ceil(camera.height*camera.roi_top_ratio))
    if np.all(depth > .05) and np.isfinite(far_uv).all():
        top = max(top, int(np.ceil(far_uv[:, 1].max())))
    rows = np.arange(max(0, top), h)
    paint = np.zeros_like(asphalt)
    if not len(rows):
        return paint
    try:
        _, scale, _ = camera.image_row_calibration(rows)
    except ValueError:
        return paint
    columns = np.arange(w)
    paving = asphalt[rows] & ~protected[rows]
    left = np.maximum.accumulate(np.where(paving, columns, -1), axis=1)
    right = np.minimum.accumulate(np.where(paving, columns, w)[:, ::-1], axis=1)[:, ::-1]
    barriers = protected[rows]
    left_barrier = np.maximum.accumulate(np.where(barriers, columns, -1), axis=1)
    right_barrier = np.minimum.accumulate(np.where(barriers, columns, w)[:, ::-1], axis=1)[:, ::-1]
    bounded = (left > left_barrier) & (right < right_barrier) & ((right-left-1)*scale[:, None] <= max_gap)
    bounded &= candidate[rows] & ~barriers
    if color is not None:
        yy, xx = np.nonzero(bounded)
        row = rows[yy]
        pixels = color[row, xx].astype(np.int16)
        a = color[row, left[yy, xx]].astype(np.int16)
        b = color[row, right[yy, xx]].astype(np.int16)
        similar = (np.max(np.abs(pixels-a), axis=1) <= 20) & (np.max(np.abs(pixels-b), axis=1) <= 20)
        gap = (right[yy, xx]-left[yy, xx]-1)*scale[yy]
        # A dark seam may be black while the asphalt on either side is grey.
        matching_flanks = np.max(np.abs(a-b), axis=1) <= 16
        darker = np.max(pixels-np.minimum(a, b), axis=1) <= 4
        bounded[yy, xx] = similar | ((gap <= .08) & matching_flanks & darker)
    paint[rows] = bounded
    return paint


class CorridorExtractor:
    def __init__(self, near=2.0, far=13., lane_width=3.35):
        self.stations = np.arange(near, far+.01, .25)
        if len(self.stations) < 7 or lane_width <= 0:
            raise ValueError("invalid semantic grid or nominal lane width")
        self.lateral = np.arange(-8., 8.01, .055)
        forward, sideways = np.meshgrid(self.stations, self.lateral, indexing="ij")
        self.grid = np.stack((forward, sideways), axis=-1)
        self.lane_width = lane_width
        self.projection_key, self.uv = None, None

    def sample(self, camera):
        key = (camera.width, camera.height, camera.projection.tobytes(), camera.roi_top_ratio,
               camera.origin.tobytes(), camera.rotation.tobytes())
        if self.projection_key != key:
            pixels, depth = camera.ground_to_image(self.grid)
            valid = np.isfinite(pixels).all(axis=-1) & (depth > .05)
            u = np.rint(np.where(valid, pixels[..., 0], -1)).astype(int)
            v = np.rint(np.where(valid, pixels[..., 1], -1)).astype(int)
            valid &= (u >= 0) & (u < camera.width) & (v >= camera.height*camera.roi_top_ratio) & (v < camera.height)
            self.uv = u, v, valid
            self.projection_key = key
        return self.uv

    def extract(self, frame, hsv, road, marking, blocked_floor, camera, edge_support, green):
        road = (road != 0) & ~blocked_floor
        connected_asphalt = recover_connected_asphalt(frame, road, blocked_floor, camera)
        connected_asphalt |= recover_near_seam_asphalt(frame, hsv, road | connected_asphalt, blocked_floor, camera)
        road |= connected_asphalt
        ground_masks, ground_marks = surface_markings(frame, road, blocked_floor, camera)
        pavement = road & (hsv[:, :, 1] <= 105) & (hsv[:, :, 2] < 155)
        clipped_crosswalk = recover_clipped_crosswalk(hsv, pavement, blocked_floor, camera)
        clipped_transverse = recover_clipped_transverse(hsv, pavement, blocked_floor, camera)
        ground_masks["crosswalk"] |= clipped_crosswalk
        ground_masks["transverse"] |= clipped_transverse & (ground_masks["crosswalk"] == 0)
        surface_paint = (ground_masks["transverse"] | ground_masks["crosswalk"]) != 0
        ground_longitudinal = (ground_masks.pop("longitudinal") != 0) & ~surface_paint
        u, v, valid = self.sample(camera)
        drive, paint, blocked = [np.zeros(valid.shape, bool) for _ in range(3)]
        drive[valid], paint[valid], blocked[valid] = (
            image[v[valid], u[valid]] != 0 for image in (road, marking, blocked_floor | surface_paint))
        paint &= ~blocked
        pixels = np.zeros((*valid.shape, 3), np.uint8)
        pixels[valid] = frame[v[valid], u[valid]]
        supported_paint = paint.copy()
        supported_paint[valid] |= ground_longitudinal[v[valid], u[valid]]
        tracks = marking_tracks(supported_paint, drive, blocked, valid, pixels, self.stations, self.lateral)
        extend_visible_white_tracks(tracks, valid, drive, blocked, pixels, self.stations, self.lateral)
        masks = marking_masks(tracks, self.stations, camera)
        for mask in masks.values():
            mask[surface_paint] = 0
        masks.update(ground_masks)
        masks["double_white"], double_white_pairs = double_white_mask(
            paint, drive, blocked, valid, pixels, self.stations, self.lateral, camera,
            dashed_tracks=[track for track in tracks if track.kind == "dashed"])
        protected = (masks["double_white"] != 0) | blocked_floor
        base_road = road
        edge_candidate = (edge_support != 0) & ~base_road & ~protected
        interior = enclosed_asphalt_holes(frame, base_road, protected, camera)
        asphalt, white_paint, brightness = asphalt_and_paint(
            frame, hsv, base_road | edge_candidate | interior, marking, masks, blocked_floor, camera)
        white_paint |= (surface_paint | ground_longitudinal) & ~protected
        near_asphalt = recover_near_asphalt(frame, asphalt, protected, brightness, camera)
        pavement = asphalt | near_asphalt
        near_paint = recover_clipped_paint(hsv, pavement, base_road, protected, camera)
        confirmed_floor_paint = recover_clipped_transverse(hsv, pavement, protected, camera, floor_paint=True)
        white_paint |= near_paint | confirmed_floor_paint
        road_surface = asphalt | near_asphalt | white_paint
        seam = recover_surface_seams(road_surface, hsv, protected, camera, white_paint)
        road_surface |= seam
        edge_repaired = ((edge_candidate | connected_asphalt) & asphalt) | near_asphalt | near_paint | seam
        # Restore visible paint thickness near a classified track. A paint
        # pixel assigned to a hard restriction cannot be reclassified here.
        paint = white_paint & ~protected & ~surface_paint
        for kind in ("dashed", "solid", "unknown"):
            unassigned = (masks["dashed"] | masks["solid"] | masks["unknown"]) == 0
            around = cv2.dilate(masks[kind], np.ones((5, 13), np.uint8)) != 0
            masks[kind] |= (paint & around & unassigned).astype(np.uint8)
        visible_floor = ~protected & ~surface_paint
        masks["dashed"] = visible_paint_pixels(frame, masks["dashed"], camera) & visible_floor
        masks["solid"] = visible_paint_pixels(frame, masks["solid"], camera) & visible_floor & (masks["dashed"] == 0)
        classified = (masks["dashed"] | masks["solid"]) != 0
        verified_paint = supported_paint_pixels(classified, asphalt | near_asphalt, protected, camera)
        white_paint |= verified_paint
        road_surface |= verified_paint
        masks["unknown"][~visible_floor | ((masks["dashed"] | masks["solid"]) != 0)] = 0
        unassigned = (masks["dashed"] | masks["solid"] | masks["unknown"]) == 0
        masks["unknown"] |= ((ground_longitudinal | near_paint) & visible_floor & unassigned).astype(np.uint8)
        # A single white edge is a boundary only where the ground samples
        # also confirm green outside and asphalt inside. Interior paint remains
        # visible to the normal direction and curvature reference.
        neutral_paint = white_paint & (hsv[:, :, 1] <= 65) & (hsv[:, :, 2] >= 135)
        edge_white = (hsv[:, :, 1] <= 65) & (hsv[:, :, 2] >= max(135, brightness+18)) & visible_floor
        edge_samples, asphalt_samples, green_samples = (np.zeros_like(valid) for _ in range(3))
        rows, cols = v[valid], u[valid]
        edge_samples[valid] = edge_white[rows, cols]
        asphalt_samples[valid] = pavement[rows, cols]
        green_samples[valid] = green[rows, cols]
        boundary_tracks = green_boundary_tracks(edge_samples, asphalt_samples, green_samples,
                                               self.stations, self.lateral)
        boundary_trace = marking_masks(boundary_tracks, self.stations, camera)["solid"]
        boundary_paint = (visible_paint_pixels(frame, boundary_trace, camera) != 0) & edge_white
        masks["unknown"] |= masks["solid"] & ~boundary_paint
        masks["solid"] = boundary_paint
        masks["dashed"][boundary_paint] = 0
        masks["unknown"][boundary_paint] = 0
        white_paint |= boundary_paint
        road_surface |= boundary_paint

        marking_details = [dict(track.detail(self.stations), green_boundary=True) for track in boundary_tracks]
        excluded = protected | surface_paint
        for track in tracks:
            if any(same_visible_stripe(track, boundary) for boundary in boundary_tracks):
                continue
            detail = dict(track.detail(self.stations), green_boundary=False)
            narrow = narrow_white_evidence(track, self.stations, camera, neutral_paint, pavement, excluded)
            if narrow is not None:
                detail.update(narrow)
            marking_details.append(detail)
        drive[valid] = road_surface[v[valid], u[valid]]

        guidance = [[] for _ in self.stations]
        for track in tracks:
            for i, y in zip(track.rows[track.present], track.lateral[track.present]):
                guidance[i].append(float(y))

        road_for_rows = cv2.morphologyEx(drive.astype(np.uint8), cv2.MORPH_CLOSE,
                                         np.ones((1, 7), np.uint8)).astype(bool)
        rows = []
        anchor = 0.
        for i, (x, surface) in enumerate(zip(self.stations, road_for_rows)):
            ranges = [(float(self.lateral[a]), float(self.lateral[b-1])) for a, b in spans(surface)
                      if b-a >= 10 and np.any(valid[i, a:b])]
            nearby = [item for item in ranges if item[0]-.40 <= anchor <= item[1]+.40]
            if nearby:
                right, left = min(nearby, key=lambda item: abs(np.clip(anchor, *item)-anchor))
                if left-right >= .65 and right-.40 <= anchor <= left+.40:
                    active = float(np.clip(anchor, right+.15, left-.15))
                    left_marks = [p for p in guidance[i] if active+.35 < p <= min(left+.08, active+self.lane_width)]
                    right_marks = [p for p in guidance[i] if max(right-.08, active-self.lane_width) <= p < active-.35]
                    ref_left = min(left_marks, default=min(left, active+self.lane_width/2))
                    ref_right = max(right_marks, default=max(right, active-self.lane_width/2))
                    middle = float(np.clip((ref_left+ref_right)/2, right+.20, left-.20))
                    rows.append((x, middle, left, right, ref_left, ref_right))
                    anchor = .7*active + .3*middle
                    continue
            if rows and x-rows[-1][0] > .5:
                break

        if len(rows) < 7:
            empty = {key: [] for key in LANE_KEYS}
            return empty, empty, tracks, masks, road_surface, edge_repaired, white_paint, brightness, double_white_pairs, marking_details + ground_marks
        xs, center, left, right, ref_left, ref_right = np.asarray(rows, dtype=float).T
        # Filter boundary wiggles by moving them inward only. Preserve the
        # measured bounds where smoothing would otherwise widen the corridor.
        refined_left = np.minimum(left, tolerant_center(xs, left))
        refined_right = np.maximum(right, tolerant_center(xs, right))
        tight = (refined_left-refined_right) < .55
        left, right = np.where(tight, left, refined_left), np.where(tight, right, refined_right)
        center = np.clip(tolerant_center(xs, center), right+.20, left-.20)
        corridor = dict(zip(LANE_KEYS, (np.column_stack((xs, values)).round(4).tolist()
                                      for values in (center, left, right))))
        landmarks = dict(zip(LANE_KEYS, (np.column_stack((xs, values)).round(4).tolist()
                                       for values in (center, ref_left, ref_right))))
        return corridor, landmarks, tracks, masks, road_surface, edge_repaired, white_paint, brightness, double_white_pairs, marking_details + ground_marks


def orange_cones(bgr, road, roi):
    """Propose narrow high-saturation orange upright obstacles on the test track."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    warm = cv2.inRange(hsv, (0, 118, 103), (24, 255, 255))
    warm |= cv2.inRange(hsv, (174, 118, 103), (179, 255, 255))
    top = int(roi*bgr.shape[0])
    warm[:top, :] = 0
    # Join vertically stacked orange sections across a cone's white reflective bands.
    gap = 2*round(bgr.shape[0]*.022) + 1
    joined = cv2.morphologyEx(warm, cv2.MORPH_CLOSE, np.ones((gap, 3), np.uint8))
    joined[:top, :] = 0
    count, labels, stats, _ = cv2.connectedComponentsWithStats(joined)
    occupied = cv2.dilate(road.astype(np.uint8), np.ones((9, 13), np.uint8))
    out = []
    for k in range(1, count):
        x, y, w, h, area = map(int, stats[k])
        if h < 6 or w < 3 or area < 14 or not .78 <= h/w <= 5.5 or h > .40*bgr.shape[0]:
            continue
        local = (labels[y:y+h, x:x+w] == k) & (warm[y:y+h, x:x+w] != 0)
        if not .22 <= np.count_nonzero(local)/(w*h) <= .95:
            continue
        third = max(1, h//3)
        if np.count_nonzero(local[:third]) > 1.15*np.count_nonzero(local[-third:]):
            continue
        pad = max(1, round(.08*w))
        left, right = max(0, x-pad), min(bgr.shape[1]-1, x+w-1+pad)
        bottom = min(bgr.shape[0]-1, y+h+pad)
        if not np.any(occupied[bottom:min(bgr.shape[0], bottom+5), left:right+1]):
            continue
        out.append(dict(xyxy=[int(left), int(y), int(right), int(bottom)],
                        score=None, label="orange_cone_candidate"))
    return out



class SemanticStage:
    def __init__(self, rules=None, near=2., far=13., lane_width=3.35, cone_candidates=False,
                 red_signal_height_m=DEFAULT_RED_LENS_HEIGHT_M):
        self.cone_candidates = bool(cone_candidates)
        self.rules = CameraRules() if rules is None else rules
        self.red_signal_height_m = float(red_signal_height_m)
        if not np.isfinite(self.red_signal_height_m) or self.red_signal_height_m < 0.:
            raise ValueError("invalid red signal lens height")
        self.extractor = CorridorExtractor(near, far, lane_width)

    def step(self, bgr, stamp_ns, image_frame, body_frame, calibration):
        camera = GroundCamera(**calibration)
        if bgr.shape[:2] != (camera.height, camera.width):
            raise ValueError("camera calibration and image dimensions disagree")
        road, marking, boxes, edge_support = self.rules.infer(bgr, camera)
        if self.cone_candidates:
            boxes.extend(orange_cones(bgr, road, camera.roi_top_ratio))
        obstacles = np.zeros_like(road)
        for box in boxes:
            u0, v0, u1, v1 = np.rint(box["xyxy"]).astype(int)
            cv2.rectangle(obstacles, (u0, v0), (u1, v1), 1, -1)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        green = green_surface(bgr, hsv, camera.roi_top_ratio)
        blocked = (obstacles != 0) | green
        (corridor, landmarks, tracks, masks, surface, edge_repaired, white_paint, brightness,
         double_white_pairs, markings) = self.extractor.extract(bgr, hsv, road, marking, blocked, camera,
                                                                 edge_support, green)
        policy = surface & ~(blocked | (masks["double_white"] != 0))
        return dict(
            stamp_ns=int(stamp_ns), image_frame=image_frame, body_frame=body_frame,
            rule_set=RULE_SET, calibration=calibration, corridor=corridor,
            landmark_curves=landmarks, boxes=boxes,
            red_signals=detect_red_signals(hsv, camera, self.red_signal_height_m),
            green_signals=detect_green_signals(hsv, camera, self.red_signal_height_m),
            markings=markings,
            marking_support=sum(int(track.present.sum()) for track in tracks),
            edge_repaired_px=int(edge_repaired.sum()),
            edge_repaired_png=encode_mask(edge_repaired) if edge_repaired.any() else None,
            road_png=encode_mask(surface), drivable_png=encode_mask(policy),
            white_paint_px=int(white_paint.sum()), asphalt_value_limit=round(brightness, 1),
            solid_png=encode_mask(masks["solid"]), dashed_png=encode_mask(masks["dashed"]),
            transverse_png=encode_mask(masks["transverse"]), crosswalk_png=encode_mask(masks["crosswalk"]),
            double_white_pairs=double_white_pairs, double_white_png=encode_mask(masks["double_white"]),
            unknown_png=encode_mask(masks["unknown"]), obstacle_png=encode_mask(obstacles),
            green_png=encode_mask(green),
            status="ok" if corridor["center"] else "corridor_missing")
