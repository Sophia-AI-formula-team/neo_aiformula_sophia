"""Calibrated camera observations of the course signal head."""
import cv2
import numpy as np


# Centre heights and spacing of RedLens / GreenLens in the course prefab.
DEFAULT_RED_LENS_HEIGHT_M = 2.58
GREEN_LENS_OFFSET_M = .62


def detect_red_signals(hsv, camera, lens_height_m=DEFAULT_RED_LENS_HEIGHT_M):
    """Locate bright red lenses in dark signal heads and project to body x/y.

    Range assumes a calibrated lens mounting height over the local road plane.
    Positions describe the ground projection of the visible lens.
    """
    return _detect_lenses(hsv, camera, lens_height_m, "red")


def detect_green_signals(hsv, camera, red_lens_height_m=DEFAULT_RED_LENS_HEIGHT_M):
    """Locate lit green bottom lenses with two dark sockets above the lens."""
    return _detect_lenses(hsv, camera, red_lens_height_m-GREEN_LENS_OFFSET_M, "green")


def _detect_lenses(hsv, camera, lens_height_m, color):
    if lens_height_m <= camera.origin[2]:
        return []
    h, w = hsv.shape[:2]
    hue, saturation, value = np.moveaxis(hsv, -1, 0)
    hues = ((hue <= 9) | (hue >= 170)) if color == "red" else ((hue >= 38) & (hue <= 85))
    bright = hues & (saturation >= 120) & (value >= 130)
    if not np.any(bright):
        return []
    count, _, stats, centroids = cv2.connectedComponentsWithStats(bright.astype(np.uint8))
    inverse = np.linalg.inv(camera.projection[:, :3])
    dark = value < 100

    def darkness(u, v, scale, left, right, top, bottom):
        x0, x1 = max(0, int(round(u+left*scale))), min(w, int(round(u+right*scale))+1)
        y0, y1 = max(0, int(round(v+top*scale))), min(h, int(round(v+bottom*scale))+1)
        region = dark[y0:y1, x0:x1]
        return float(region.mean()) if region.size else 0.

    result = []
    for index in range(1, count):
        x, y, width, height, area = stats[index]
        if (width < 2 or height < 2 or area < 5 or area < .5*width*height or
                not .62 <= width/height <= 1.62 or x == 0 or y == 0 or x+width == w):
            continue
        u, v = centroids[index]
        ray = camera.rotation @ (inverse @ np.array([u, v, 1.]))
        if ray[2] <= .01:
            continue
        depth = (lens_height_m-camera.origin[2])/ray[2]
        forward, lateral = (camera.origin+ray*depth)[:2]
        vertical_size = height*depth/abs(camera.projection[1, 1])
        if not .65 <= forward <= 25. or not .112 <= vertical_size <= .335:
            continue

        # At the top lens the sockets extend downward. At the bottom lens
        # the same spatial evidence extends upward.
        size = max(width, height)
        near_top, near_bottom = (-.20, 1.20) if color == "red" else (-1.20, .20)
        socket_top, socket_bottom = (.75, 2.30) if color == "red" else (-2.30, -.75)
        far_top, far_bottom = (2., 4.) if color == "red" else (-4., -2.)
        around = max(darkness(u, v, size, -1.0, -.60, near_top, near_bottom),
                     darkness(u, v, size, .60, 1.0, near_top, near_bottom))
        sockets = darkness(u, v, size, -.50, .50, socket_top, socket_bottom)
        housing = darkness(u, v, size, -.45, .45, far_top, far_bottom)
        if around < .36 or sockets < .55 or housing < .35:
            continue

        result.append(dict(label=f"{color}_signal", forward_m=float(forward), lateral_m=float(lateral),
                           range_m=float(np.hypot(forward, lateral)), uv=[float(u), float(v)],
                           score=(around+sockets+housing)/3.))
    return sorted(result, key=lambda detection: detection["range_m"])
