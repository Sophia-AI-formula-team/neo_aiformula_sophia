"""Independent direction evidence for completing a camera-guided red bypass."""

from collections import deque

import numpy as np

from .red_detour import from_world, wrap


MAX_INTENT_ERROR_RAD = np.deg2rad(48.)
MIN_SIGNED_TURN_SINE = .38
MAX_MOTION_ERROR_RAD = .35
OBSERVATION_WINDOW_NS = 1_700_000_000
MOTION_FRESH_NS = 480_000_000
WINDOW_SHIFT_M = 2.5
OBSERVATION_STEP_M = .10


def _observe_position(samples, pose, stamp):
    position = np.asarray(pose, dtype=float)
    if position.shape != (3,) or not np.isfinite(position).all() or stamp is None:
        return False
    if samples and stamp <= samples[-1][0]:
        return False
    while samples:
        first_stamp, first_position = samples[0]
        if (stamp-first_stamp <= OBSERVATION_WINDOW_NS and
                np.linalg.norm(position[:2]-first_position) <= WINDOW_SHIFT_M):
            break
        samples.popleft()
    if samples and np.linalg.norm(position[:2]-samples[-1][1]) < OBSERVATION_STEP_M:
        return False
    samples.append((stamp, position[:2].copy()))
    return True


def _recent_displacements(samples):
    if len(samples) < 3:
        return None
    return np.diff([item[1] for item in list(samples)[-3:]], axis=0)


def _axes(displacements):
    return np.arctan2(displacements[:, 1], displacements[:, 0])


class ExitDirection:
    """Keep route direction independent of whichever local path was selected."""

    def __init__(self):
        self.clear()

    def clear(self):
        self._latched_pose = None
        self._entry_sign = None
        self._through_axis = None
        self._entry = deque(maxlen=3)
        self._through = deque(maxlen=3)
        self._motion = deque(maxlen=3)

    @property
    def entry_sign(self):
        return self._entry_sign

    @property
    def through_axis(self):
        return self._through_axis

    def observe_entry(self, pose, latched_pose, stamp):
        """Lock the infield side after independently measured lateral travel."""
        if self._entry_sign is not None:
            return True
        if self._latched_pose is None:
            origin = np.asarray(latched_pose, dtype=float)
            if origin.shape != (3,) or not np.isfinite(origin).all():
                return False
            self._latched_pose = origin.copy()
        if not _observe_position(self._entry, pose, stamp) or len(self._entry) < 3:
            return False
        path = from_world([item[1] for item in self._entry], self._latched_pose)
        displacement = path[-1, 1]
        side = np.sign(displacement)
        if abs(displacement) >= .60 and np.all(side*np.diff(path[:, 1]) >= .035):
            self._entry_sign = int(side)
        return self._entry_sign is not None

    def observe_through(self, pose, stamp):
        """Lock the through-corridor azimuth from two coherent motion steps."""
        if self._through_axis is not None:
            return True
        if self._entry_sign is None or not _observe_position(self._through, pose, stamp):
            return False
        displacements = _recent_displacements(self._through)
        if displacements is None:
            return False
        axes = _axes(displacements)
        if (np.max(np.abs(wrap(axes-self._latched_pose[2]))) <= .85 and
                abs(wrap(axes[1]-axes[0])) <= MAX_MOTION_ERROR_RAD):
            self._through_axis = float(_axes(displacements.sum(axis=0, keepdims=True))[0])
        return self._through_axis is not None

    def expected_axis(self, saved_yaw=None, entry_sign=None):
        """Return the expected signed quarter-turn axis in the odometry frame."""
        if saved_yaw is None and self._latched_pose is not None:
            saved_yaw = self._latched_pose[2]
        side = self._entry_sign if entry_sign is None else np.sign(entry_sign)
        if saved_yaw is None or not np.isfinite(saved_yaw) or side not in (-1, 1):
            return None
        return float(wrap(saved_yaw+side*np.pi/2))

    def _intent(self, world_axis):
        expected = self.expected_axis()
        if world_axis is None or not np.isfinite(world_axis):
            return None, "missing_axis", None, None
        if expected is None:
            return None, "entry_unconfirmed", None, None
        expected_error = float(abs(wrap(world_axis-expected)))
        turn = (None if self._through_axis is None else
                float(wrap(world_axis-self._through_axis)))
        if expected_error > MAX_INTENT_ERROR_RAD:
            return False, "expected_axis_mismatch", expected_error, turn
        if turn is None:
            return None, "through_unconfirmed", expected_error, None
        if self._entry_sign*np.sin(turn) < MIN_SIGNED_TURN_SINE:
            return False, "through_turn_mismatch", expected_error, turn
        return True, "direction_compatible", expected_error, turn

    def compatible(self, world_axis):
        """Compare a proposed current observed axis with locked route intent."""
        return self._intent(world_axis)[0]

    def reset_motion(self):
        """Discard recent motion after an interruption in pose observations."""
        self._motion.clear()

    def observe_motion(self, pose, stamp):
        """Record motion even when the camera has no usable exit axis."""
        return _observe_position(self._motion, pose, stamp)

    def verdict(self, world_axis, pose, stamp):
        """Report intent compatibility and separately corroborate actual motion."""
        self.observe_motion(pose, stamp)
        compatible, reason, expected_error, turn = self._intent(world_axis)
        motion_error = motion_axis = None
        confirmed = False
        displacements = _recent_displacements(self._motion)
        fresh = bool(self._motion and stamp is not None and
                     0 <= stamp-self._motion[-1][0] <= MOTION_FRESH_NS)
        if displacements is not None:
            motion_axis = float(_axes(displacements.sum(axis=0, keepdims=True))[0])
            if world_axis is not None and np.isfinite(world_axis):
                motion_error = float(np.max(np.abs(wrap(_axes(displacements)-world_axis))))
        if compatible:
            if not fresh or displacements is None:
                reason = "motion_unconfirmed"
            elif motion_error > MAX_MOTION_ERROR_RAD:
                reason = "motion_axis_mismatch"
            else:
                reason = "confirmed"
                confirmed = True
        return dict(compatible=compatible, confirmed=confirmed, reason=reason,
                    expected_axis_rad=self.expected_axis(), entry_sign=self._entry_sign,
                    through_axis_rad=self._through_axis, expected_axis_error_rad=expected_error,
                    through_turn_rad=turn, motion_axis_rad=motion_axis,
                    motion_axis_error_rad=motion_error, motion_samples=max(0, len(self._motion)-1))
