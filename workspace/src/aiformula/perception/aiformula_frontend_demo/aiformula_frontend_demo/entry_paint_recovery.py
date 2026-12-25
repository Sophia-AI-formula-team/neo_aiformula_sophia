"""Recover narrow, enclosed paint fragments for a blocked crossing entry."""

import cv2
import numpy as np

from .surface_markings import split_transverse_paint


def _verified_elbow(camera, dark_asphalt, pixels):
    """Check the ground bend and the local thickness of every white pixel."""
    ground = camera.image_to_ground(pixels)
    ordered = ground[np.argsort(ground[:, 1])]
    flank_centers = np.array([np.median(third, axis=0) for third in np.array_split(ordered, 3)])
    first, middle, last = flank_centers
    straight_x = np.interp(middle[1], [first[1], last[1]], [first[0], last[0]])
    if abs(middle[0]-straight_x) < .035:
        return False

    distances = np.arange(1, 61) * .005
    shifts = np.column_stack((np.r_[-distances, distances], np.zeros(2 * len(distances))))
    for start in range(0, len(ground), 512):
        probes = ground[start:start+512, None, :] + shifts
        uv, depth = camera.ground_to_image(probes)
        valid = (depth > .05) & np.isfinite(uv).all(axis=-1)
        u, v = np.moveaxis(np.rint(np.where(valid[..., None], uv, -1)).astype(int), -1, 0)
        valid &= ((u >= 0) & (u < camera.width) &
                  (v >= camera.height*camera.roi_top_ratio) & (v < camera.height))
        found = np.zeros_like(valid)
        found[valid] = dark_asphalt[v[valid], u[valid]]
        aft, fore = np.split(found, 2, axis=1)
        nearest_aft = np.min(np.where(aft, distances, np.inf), axis=1)
        nearest_fore = np.min(np.where(fore, distances, np.inf), axis=1)
        if np.any(nearest_fore+nearest_aft > .30):
            return False
    return True


def entry_paint_recovery(image, allowed, protected, camera, *, allow_elbow=False):
    """Return only current-frame paint pixels with verified asphalt on both flanks."""
    saturation, value = np.moveaxis(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), -1, 0)[1:]
    pavement = allowed & ~protected
    dark_asphalt = pavement & (saturation <= 105) & (value < 176)
    neutral_paint = (saturation <= 45) & (value >= 150)
    _, labels, stats, _ = cv2.connectedComponentsWithStats((~allowed).astype(np.uint8))
    enclosed = np.zeros(len(stats), dtype=bool)
    elbow = np.zeros(len(stats), dtype=bool)
    height, width = allowed.shape
    rim_kernel = np.ones((3, 3), dtype=np.uint8)

    for label, (u, v, span_u, span_v, area) in enumerate(stats[1:], 1):
        if area < 12 or u == 0 or v == 0 or u+span_u >= width or v+span_v >= height:
            continue
        region = np.s_[v-1:v+span_v+1, u-1:u+span_u+1]
        part = labels[region] == label
        neutral_count = np.count_nonzero(part & neutral_paint[region])
        if np.any(part & protected[region]) or neutral_count < .90*area:
            continue
        rim = (cv2.dilate(part.astype(np.uint8), rim_kernel) != 0) & ~part
        if not pavement[region][rim].all():
            continue

        corners = [[u-.5, v-.5], [u+span_u-.5, v-.5],
                   [u-.5, v+span_v-.5], [u+span_u-.5, v+span_v-.5]]
        try:
            ground = camera.image_to_ground(corners)
        except ValueError:
            continue
        if not np.isfinite(ground).all() or not .5 <= ground[:, 0].min() <= ground[:, 0].max() <= 2.6:
            continue
        forward, lateral = np.ptp(ground, axis=0)
        if forward <= .32 and max(.18, 2*forward) <= lateral <= .75:
            enclosed[label] = True
        elif allow_elbow and neutral_count == area and forward <= .75 and .18 <= lateral <= 1.28:
            # A bent stroke can span more ground than its local paint width.
            vv, uu = np.nonzero(part)
            pixels = np.column_stack((u-1+uu, v-1+vv))
            elbow[label] = _verified_elbow(camera, dark_asphalt, pixels)

    supported = split_transverse_paint(enclosed[labels], dark_asphalt, camera)
    supported_count = np.bincount(labels[supported], minlength=len(stats))
    verified = enclosed & (supported_count >= .95*stats[:, cv2.CC_STAT_AREA])
    return (supported & verified[labels]) | elbow[labels]
