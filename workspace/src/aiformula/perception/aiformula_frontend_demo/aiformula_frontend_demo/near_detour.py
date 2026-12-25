"""Curvature-bounded near detours with recent observed ground support."""
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from optimization_oa.planner import PlanResult
from .band_search import _checked_strip, _half_width, _visible_stations
from .common import to_body, to_world


def profile(x, travel, offset):
    t = np.clip(x / travel, 0., 1.)
    center = offset * t**3 * (10 - 15*t + 6*t**2)
    slope = offset / travel * (30*t**2 - 60*t**3 + 30*t**4)
    second = offset / travel**2 * (60*t - 180*t**2 + 120*t**3)
    return center, slope, second / (1 + slope**2)**1.5


def _prefix_pixels(camera, x, center, slope, config):
    half = _half_width(config, slope)
    left = np.column_stack((x, center + half))
    right = np.column_stack((x, center - half))
    raster = np.zeros((camera.height, camera.width), np.uint8)
    for index in range(len(x) - 1):
        polygon = np.array([left[index], left[index + 1], right[index + 1], right[index]])
        depth = (np.column_stack((polygon, np.zeros(4))) - camera.origin) @ camera.rotation[:, 2]
        clipped = []
        for j, point in enumerate(polygon):
            a, b = depth[j-1], depth[j]
            if (a >= .05) != (b >= .05):
                clipped.append(polygon[j-1] + (point-polygon[j-1]) * ((.05-a)/(b-a)))
            if b >= .05:
                clipped.append(point)
        if len(clipped) >= 3:
            uv, _ = camera.ground_to_image(np.asarray(clipped))
            if np.isfinite(uv).all():
                cv2.fillPoly(raster, [np.rint(uv).astype(np.int32)], 255)
    raster[:int(np.ceil(camera.height*camera.roi_top_ratio))] = 0
    return raster


@dataclass
class Candidate:
    travel: float
    offset: float
    score: float
    length: float
    energy: float
    max_curvature: float
    edge_index: np.ndarray


class NearDetour:
    def __init__(self, history_s=2., max_checks=96):
        if not np.isfinite(history_s) or not 0. < history_s <= 2. or max_checks < 1:
            raise ValueError("invalid near-detour history or search budget")
        self.history_ns = int(history_s * 1e9)
        self.max_checks = int(max_checks)
        self.history = deque(maxlen=64)
        self.key = None
        self.candidates = []
        self.preview = None

    def reset(self):
        self.history.clear()
        self.preview = None

    def observe(self, stamp, frame, camera, allowed, pose):
        self.preview = None
        if self.history and (stamp <= self.history[-1][0] or
                             (frame is not None and frame != self.history[-1][1])):
            self.reset()
        while self.history and stamp - self.history[0][0] > self.history_ns:
            self.history.popleft()
        if pose is not None and frame and np.isfinite(pose).all():
            self.history.append((stamp, frame, camera, allowed.copy(), np.asarray(pose).copy()))

    def prepare(self, camera, config):
        key = (camera.width, camera.height, camera.roi_top_ratio, camera.origin.tobytes(),
               camera.projection.tobytes(), camera.rotation.tobytes(), config)
        if key == self.key:
            return
        self.key = key
        self.candidates = []
        stations = _visible_stations(camera, config)[::2]
        if len(stations) < 2 or stations[-1] < config.min_lookahead_m:
            return
        self.start, end = stations[0], stations[-1]
        self.x = np.linspace(0., end, int(np.ceil(end/.02))+1)
        self.visible_x = np.linspace(self.start, end, int(np.ceil((end-self.start)/.025))+1)
        self.prefix_x = np.linspace(0., self.start, int(np.ceil(self.start/.02))+1)
        for travel in np.arange(.65, 3.01, .05):
            for offset in np.arange(.45, 1.61, .05):
                for direction in (-1., 1.):
                    dy = float(direction*offset)
                    y, slope, curvature = profile(self.x, travel, dy)
                    maximum = float(np.max(np.abs(curvature)))
                    if maximum > config.max_curvature_inv_m or np.max(np.abs(slope)) > 1.:
                        continue
                    vy, vs, _ = profile(self.visible_x, travel, dy)
                    half = _half_width(config, vs)
                    edges = np.stack((np.column_stack((self.visible_x, vy+half)),
                                      np.column_stack((self.visible_x, vy-half))))
                    uv, depth = camera.ground_to_image(edges)
                    if np.any(depth <= .05) or not np.isfinite(uv).all():
                        continue
                    u, v = np.rint(uv).astype(int).transpose(2, 0, 1)
                    if (np.any(u < 0) or np.any(u >= camera.width) or
                            np.any(v < camera.height*camera.roi_top_ratio) or np.any(v >= camera.height)):
                        continue
                    ds = np.hypot(np.diff(self.x), np.diff(y))
                    energy = float(np.sum((curvature[:-1]**2 + curvature[1:]**2)*ds/2))
                    variation = np.diff(curvature)
                    rate = float(np.sum(variation**2/ds))
                    length = float(ds.sum())
                    score = length + .25*energy + .20*(np.abs(variation).sum()+.15*rate)
                    self.candidates.append(Candidate(float(travel), dy, float(score), length, energy,
                                                     maximum, (v*camera.width+u).ravel()))
        self.candidates.sort(key=lambda candidate: candidate.score)
        if self.candidates:
            self.edge_indices = np.stack([candidate.edge_index for candidate in self.candidates])

    def _prefix_evidence(self, candidate, config, pose):
        # Every transverse sample is measured at the full band width.
        x = self.prefix_x
        y, slope, _ = profile(x, candidate.travel, candidate.offset)
        half = _half_width(config, slope)
        sides = np.linspace(-1., 1., int(np.ceil(2*half.max()/.02))+1)
        forward, across = np.meshgrid(x, sides, indexing="ij")
        sample = np.stack((forward, y[:, None]+across*half[:, None]), axis=-1)
        latest = np.full(sample.shape[:2], -1, np.int8)
        if pose is not None:
            world = to_world(sample, pose)
            for _, _, camera, allowed, old_pose in reversed(self.history):
                uv, depth = camera.ground_to_image(to_body(world, old_pose))
                valid = (depth > .05) & np.isfinite(uv).all(axis=-1)
                u = np.rint(np.where(valid, uv[..., 0], -1)).astype(int)
                v = np.rint(np.where(valid, uv[..., 1], -1)).astype(int)
                valid &= ((u >= 0) & (u < camera.width) & (v >= camera.height*camera.roi_top_ratio)
                          & (v < camera.height) & (latest < 0))
                latest[valid] = allowed[v[valid], u[valid]]
                if np.all(latest >= 0):
                    break
        return dict(early_prefix_clear=int(np.count_nonzero(latest == 1)),
                    early_prefix_blocked=int(np.count_nonzero(latest == 0)),
                    early_prefix_unknown=int(np.count_nonzero(latest < 0)),
                    early_prefix_samples=int(latest.size))

    def plan(self, camera, allowed, config, pose):
        self.prepare(camera, config)
        if not self.candidates:
            return None
        # The endpoint and both edges must be feasible before rasterizing the entire band.
        candidates = np.flatnonzero(allowed.ravel()[self.edge_indices].all(axis=1))
        checked_count = 0
        history_motion = (pose is not None and len(self.history) > 1 and
                          any(np.linalg.norm(pose[:2]-item[-1][:2]) > .025 for item in self.history))
        for index in candidates:
            if checked_count >= self.max_checks:
                break
            checked_count += 1
            candidate = self.candidates[index]
            y, slope, _ = profile(self.visible_x, candidate.travel, candidate.offset)
            visible = _checked_strip(camera, allowed, self.visible_x, y, slope, config)
            if visible is None:
                continue
            py, ps, _ = profile(self.prefix_x, candidate.travel, candidate.offset)
            prefix = _prefix_pixels(camera, self.prefix_x, py, ps, config)
            band = visible[2] | prefix
            if np.any((band != 0) & ~allowed):
                continue
            center, slope, _ = profile(self.x, candidate.travel, candidate.offset)
            path = np.column_stack((self.x, center, np.arctan(slope)))
            evidence = self._prefix_evidence(candidate, config, pose)
            metrics = dict(evidence, early_detour=True, early_checks=checked_count,
                           early_shift_offset_m=candidate.offset, early_shift_distance_m=candidate.travel,
                           early_visible_start_m=float(self.start), length_m=candidate.length,
                           max_curvature_inv_m=candidate.max_curvature,
                           curvature_energy_inv_m=candidate.energy, score=candidate.score,
                           verified_end_m=float(self.x[-1]), searched=True, path_update="early_detour")
            if evidence["early_prefix_blocked"]:
                continue
            if evidence["early_prefix_unknown"]:
                if self.preview is None:
                    self.preview = (path, band, metrics)
                if not history_motion:
                    break
                continue
            self.preview = None
            return PlanResult("early_detour_band", path=path, allowed=allowed,
                              obstacles=~allowed, band=band, metrics=metrics)
        return None
