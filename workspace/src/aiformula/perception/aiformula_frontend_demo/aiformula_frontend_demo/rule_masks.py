"""Propose pavement and paint from the calibrated color camera without inference."""
import cv2
import numpy as np


def _close_cone_boxes(hsv, pavement, camera, pavement_value):
    """Find close reflective cones whose bands separate at native resolution."""
    hue, sat, value = np.moveaxis(hsv, -1, 0)
    height, width = value.shape
    warm = ((hue <= 24) | (hue >= 174)) & (sat >= 118) & (value >= 103)
    gap = 2*round(.072*height)+1
    joined = cv2.morphologyEx(warm.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((gap, 3), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(joined)
    nearby = cv2.dilate(pavement.astype(np.uint8), np.ones((7, 9), np.uint8)) != 0
    boxes = []
    for index, component in enumerate(stats[1:], 1):
        u, v, w, h, area = map(int, component)
        if w < .05*width or h < .16*height or not .92 <= h/w <= 2.8 or area < .28*w*h:
            continue
        rows, cols = slice(v, v+h), slice(u, u+w)
        cone = labels[rows, cols] == index
        red_rows = np.count_nonzero(cone & warm[rows, cols], axis=1)
        top_rows = red_rows[:max(1, h//3)]
        bottom_rows = red_rows[-max(1, h//3):]
        if bottom_rows.max() < max(.54*w, 1.17*top_rows.max()):
            continue
        present = red_rows >= .16*w
        if np.count_nonzero(present) < .33*h:
            continue
        stripe = cone & (sat[rows, cols] <= 81) & (value[rows, cols] >= max(127., pavement_value+15.))
        between = np.maximum.accumulate(present) & np.maximum.accumulate(present[::-1])[::-1] & ~present
        if np.count_nonzero(between & (np.count_nonzero(stripe, axis=1) >= .16*w)) < max(5, .048*h):
            continue

        # The cone's rubber foot extends past the colored sleeve. Measure
        # that low-reflectance region if it is visible, then check calibrated
        # ground projection and adjacent asphalt at the bottom of the box.
        a = max(0, u-round(.31*w))
        b = min(width, u+w+round(.31*w))
        start = max(v, v+h-round(.29*h))
        stop = min(height, v+h+max(3, round(.22*h)))
        base = value[start:stop, a:b] <= min(47., pavement_value-29.)
        _, _, base_stats, _ = cv2.connectedComponentsWithStats(base.astype(np.uint8))
        left = max(0, u-round(.12*w))
        right = min(width-1, u+w-1+round(.12*w))
        bottom = min(height-1, v+h-1+round(.10*h))
        for bx, by, bw, bh, ba in base_stats[1:]:
            overlap = min(a+bx+bw, u+w)-max(a+bx, u)
            if ba >= .018*w*h and overlap >= .50*w and start+by+bh >= v+h-1:
                left, right = min(left, a+bx), max(right, a+bx+bw-1)
                bottom = max(bottom, start+by+bh-1)
        try:
            footprint = camera.image_to_ground([[left, bottom], [right, bottom], [(left+right)/2, bottom]])
        except ValueError:
            continue
        width_m = np.linalg.norm(footprint[0]-footprint[1])
        if not .12 <= width_m <= 1.0 or not .40 <= footprint[2, 0] <= 4.4:
            continue
        radius = max(5, round(.20*w))
        adjacent = nearby[max(v, bottom-max(2, round(.04*h))):min(height, bottom+radius),
                          max(0, left-radius):min(width, right+radius+1)]
        if not np.any(adjacent):
            continue
        boxes.append(dict(xyxy=[int(left), int(v), int(right), int(bottom)],
                          score=None, label="orange_cone_candidate"))
    return boxes


class CameraRules:
    provider = "opencv-rules"

    def __init__(self):
        self._camera_key = None
        self._ground = None
        self._seed = None

    def _image_regions(self, camera):
        key = (camera.width, camera.height, camera.roi_top_ratio, camera.origin.tobytes(),
               camera.projection.tobytes(), camera.rotation.tobytes())
        if key == self._camera_key:
            return self._ground, self._seed

        # Under the same ground-plane assumption used by the band planner,
        # reject pixels whose ray ends outside the observable ground region.
        plane = np.column_stack((np.eye(3)[:, :2], -camera.origin))
        inverse = np.linalg.inv(camera.projection[:, :3] @ camera.rotation.T @ plane)
        rows, cols = np.ogrid[:camera.height, :camera.width]
        a, b, q = [m[0]*cols+m[1]*rows+m[2] for m in inverse]
        with np.errstate(divide="ignore", invalid="ignore"):
            x, y = a/q, b/q
        ground = ((rows >= camera.height*camera.roi_top_ratio) &
                  (q > 0) & (x >= .25) & (x <= 18.) & (np.abs(y) <= 10.))
        seed = ground & (x <= 3.2) & (np.abs(y) <= .75)
        self._camera_key, self._ground, self._seed = key, ground, seed
        return ground, seed

    def infer(self, bgr, camera):
        """Return road and paint evidence for the shared ground-marking rules."""
        if bgr.shape[:2] != (camera.height, camera.width):
            raise ValueError("rule masks need a matching camera calibration")
        ground, seed = self._image_regions(camera)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        hue, sat, value = np.moveaxis(hsv, -1, 0)
        blue, green, red = np.moveaxis(bgr.astype(np.int16), -1, 0)
        chroma = value.astype(np.int16)-np.min(bgr, axis=2)
        green_shade = ((hue >= 32) & (hue <= 105) & (green-blue >= 2) & (green-red >= 4))
        neutral = ground & ~green_shade & (sat <= 90) & (chroma <= 34)
        palette = value[seed & neutral & (value >= 28) & (value <= 161)]
        edge_support = np.zeros(value.shape, np.uint8)
        if palette.size < 32:
            return edge_support.copy(), edge_support.copy(), [], edge_support

        low, high = np.percentile(palette, (15, 85))
        asphalt = neutral & (value >= np.clip(low-42, 14, 95)) & (value <= np.clip(high+27, 92, 168))
        paint = ground & ~green_shade & (sat <= 80) & (chroma <= 36) & (value >= max(135., high+21.))

        # Paint can split a single patch of asphalt in the image. It may
        # connect the road evidence, while the shared geometric classifier
        # decides which bright pixels are valid ground paint.
        _, labels = cv2.connectedComponents((asphalt | paint).astype(np.uint8))
        anchors = np.bincount(labels[asphalt & seed], minlength=int(labels.max())+1)
        supported = anchors >= 12
        supported[0] = False
        connected = supported[labels]
        pavement = asphalt & connected
        near_pavement = cv2.dilate(pavement.astype(np.uint8), np.ones((7, 9), np.uint8)) != 0
        marking = paint & connected & near_pavement
        boxes = _close_cone_boxes(hsv, pavement, camera, high)
        return (pavement | marking).astype(np.uint8), marking.astype(np.uint8), boxes, edge_support
