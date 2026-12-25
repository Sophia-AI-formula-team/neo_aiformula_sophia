"""Short-lived directional evidence for a verified red-detour outlet."""
from collections import deque

import cv2
import numpy as np

from .red_detour import wrap


def visible_free(camera, allowed, ground):
    uv, depth = camera.ground_to_image(ground)
    nominal = np.isfinite(uv).all(axis=-1) & (depth > .05)
    u, v = np.moveaxis(np.rint(np.where(nominal[..., None], uv, -1)).astype(int), -1, 0)
    visible = (nominal & (u >= 0) & (u < camera.width) &
               (v >= camera.height*camera.roi_top_ratio) & (v < camera.height))
    free = np.zeros(visible.shape, dtype=bool)
    free[visible] = allowed[v[visible], u[visible]]
    return visible, free

def same_exit_pavement(camera, permitted, path, mouth, axis, half_width):
    """Match the current band to the outlet using only visible, connected pavement."""
    direction = np.array([np.cos(axis), np.sin(axis)])
    basis = np.column_stack((direction, [-direction[1], direction[0]]))
    forward, lateral = (np.asarray(path)[:, :2] @ basis).T
    if np.any(np.diff(forward) <= 0.):
        return False
    mouth_side = float(np.asarray(mouth) @ basis[:, 1])
    if abs(mouth_side) > 8.:
        return False

    resolution = .12
    ahead = np.arange(1.2, min(7.4, forward[-1]+.6), resolution)
    if len(ahead) < 16:
        return False
    trace = np.interp(ahead, forward, lateral)
    side = np.arange(min(mouth_side, trace.min())-.84, max(mouth_side, trace.max())+.90, resolution)
    grid = np.stack(np.meshgrid(ahead, side, indexing="ij"), axis=-1)
    # Every metric cell is supported by its center and corners of the ground projection.
    offsets = resolution*np.array([[0., 0.], [-.48, -.48], [-.48, .48], [.48, -.48], [.48, .48]])
    _, free = visible_free(camera, permitted, (grid[:, :, None, :]+offsets) @ basis.T)
    floor = np.pad(free.all(axis=-1), 1)
    distance = cv2.distanceTransform(floor.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    room = distance[1:-1, 1:-1]*resolution >= half_width+.04
    count, labels = cv2.connectedComponents(room.astype(np.uint8), connectivity=4)

    # Test two forward traces across several stations, not a single mouth pixel.
    rows = np.flatnonzero((ahead >= 2.1) & (ahead <= forward[-1]-.20))
    if not len(rows):
        return False
    column = int(round((mouth_side-side[0])/resolution))
    traced_columns = np.rint((trace[rows]-side[0])/resolution).astype(int)
    outlet_labels = np.bincount(labels[rows, column], minlength=count)
    band_labels = np.bincount(labels[rows, traced_columns], minlength=count)
    return bool(np.any((outlet_labels[1:] >= 5) & (band_labels[1:] >= 5)))


class OdomExitTrack:
    """Align independent camera heading observations in the odometry frame."""

    def __init__(self):
        self.samples = deque()

    def observe(self, pose, stamp_ns, relative_axis):
        while self.samples:
            stamp, position, _ = self.samples[0]
            delta = stamp_ns-stamp
            if 0 <= delta <= 1_700_000_000 and np.linalg.norm(pose[:2]-position) <= 2.5:
                break
            self.samples.popleft()

        if relative_axis is not None and np.isfinite(relative_axis):
            world = float(wrap(relative_axis+pose[2]))
            if self.samples and abs(wrap(world-self.samples[-1][2])) > .22:
                self.samples.clear()
            if not self.samples or (stamp_ns > self.samples[-1][0] and
                                    np.linalg.norm(pose[:2]-self.samples[-1][1]) >= .10):
                self.samples.append((stamp_ns, pose[:2].copy(), world))

        if not self.samples:
            return None
        newest = self.samples[-1][2]
        offsets = [wrap(sample[2]-newest) for sample in self.samples]
        return float(wrap(newest+np.median(offsets)-pose[2])), len(self.samples)
