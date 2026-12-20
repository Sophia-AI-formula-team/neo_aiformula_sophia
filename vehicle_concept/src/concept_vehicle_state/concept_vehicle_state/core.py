"""Causal signed wheel/gyro samples for the archived Honda interface."""
from collections import deque
import math

from numbers import Integral
from uuid import uuid4


# Wheel feedback needs to include the outside wheel in a turn. Use the full
# supported planner range, independently of today's pace and authority.
WHEEL_RADIUS_M = .127
HALF_TREAD_M = .30
MAX_BODY_MPS = 6.
MAX_YAW_RADPS = 1.55
MAX_WHEEL_RPM = math.ceil((MAX_BODY_MPS + HALF_TREAD_M * MAX_YAW_RADPS)
                          * 60. / (math.tau * WHEEL_RADIUS_M))
MIN_WHEEL_RPM = -MAX_WHEEL_RPM


def decode_honda_rpm(frame_id, data, dlc=8, is_rtr=False, is_extended=False, is_error=False):
    """Decode signed 0x711 RPM words, within the supported field range."""
    if type(frame_id) is bool or not isinstance(frame_id, Integral) or frame_id != 0x711:
        raise ValueError('unsupported_can_id')
    if any(type(flag) is not bool or flag for flag in (is_rtr, is_extended, is_error)):
        raise ValueError('unsupported_can_flags')
    if type(dlc) is bool or not isinstance(dlc, Integral) or dlc != 8:
        raise ValueError('unsupported_can_dlc')
    try:
        values = tuple(data)
    except TypeError as exc:
        raise ValueError('invalid_can_data') from exc
    if len(values) != 8 or any(type(v) is bool or not isinstance(v, Integral) or not 0 <= v <= 255 for v in values):
        raise ValueError('invalid_can_data')
    right = int.from_bytes(bytes(values[:4]), 'little', signed=True)
    left = int.from_bytes(bytes(values[4:]), 'little', signed=True)
    if not (MIN_WHEEL_RPM <= left <= MAX_WHEEL_RPM and MIN_WHEEL_RPM <= right <= MAX_WHEEL_RPM):
        raise ValueError('unsupported_can_rpm_range')
    return left, right


MAX_WHEEL_AGE = .2
MAX_GYRO_AGE = .15
NS = 1_000_000_000


def ns_at(value, exact):
    if exact is not None:
        return exact if type(exact) is int and exact > 0 else 0
    return round(value*NS) if math.isfinite(value) and value>0 else 0


def fresh_source(source, now, maximum):
    return 0 < source <= now <= source + round(maximum*NS)


class CaptureMeasurements:
    """Raw measurements for dated photos. Live motor authorization uses VehicleState only."""

    def __init__(self):
        self.session = uuid4().hex
        self.wheels = deque(maxlen=256)
        self.gyros = deque(maxlen=256)

    @staticmethod
    def in_window(source, now):
        # Oldest allowable picture is 500 ms old. Its sensors may precede it by 150 ms.
        return math.isfinite(source) and 0. < source <= now and now-source <= .65

    def wheel(self, source, now, data, flags):
        if flags['frame_id'] != 0x711 or not self.in_window(source, now):
            return
        try:
            left, right = decode_honda_rpm(data=data, **flags)
        except ValueError:
            return
        self.wheels.append((source, left, right))

    def gyro(self, source, now, value):
        if self.in_window(source, now) and math.isfinite(value):
            self.gyros.append((source, value))

    def drain(self):
        batch = dict(session=self.session, wheels=list(self.wheels), gyros=list(self.gyros))
        self.wheels.clear()
        self.gyros.clear()
        return batch


class VehicleState:
    def __init__(self):
        self.gyros = deque(maxlen=256)
        self.wheel = None
        self.reason = 'awaiting_wheels'
        self.last_wheel = -math.inf

    def gyro(self, value, source, stamp, receipt, *, source_ns=None, stamp_ns=None):
        ns = ns_at(source,source_ns)
        if not math.isfinite(value) or not fresh_source(ns,ns_at(stamp,stamp_ns),MAX_GYRO_AGE):
            self.gyros.clear()
            return
        if not self.gyros or ns > self.gyros[-1][3]:
            self.gyros.append((source, receipt, value, ns))

    def wheels(self, data, source, stamp, receipt, *, source_ns=None, stamp_ns=None, **flags):
        if flags.get('frame_id') != 0x711:
            return
        self.wheel = None
        ns = ns_at(source,source_ns)
        if not fresh_source(ns,ns_at(stamp,stamp_ns),MAX_WHEEL_AGE) or ns <= self.last_wheel:
            self.reason = 'invalid_wheel_time'
            return
        self.last_wheel = ns
        try:
            left, right = decode_honda_rpm(data=data, **flags)
        except ValueError as error:
            self.reason = str(error)
            return
        self.wheel = source, receipt, left, right, ns

    def sample(self, stamp, now, *, stamp_ns=None, independent=False):
        record = dict(t=None, leftRpm=None, rightRpm=None, gyro=None, wheelRadius=WHEEL_RADIUS_M,
                      valid=False, reason=self.reason, source='can_0x711_signed_le_vectornav_ros_z',
                      rpm_encoding='signed_le_int32', gyro_convention='ROS angular_velocity.z')
        if self.wheel is None:
            return record
        t, receipt, left, right, wheel_ns = self.wheel
        live_ns=ns_at(stamp,stamp_ns)
        latest = self.gyros[-1] if self.gyros else None
        # Field 跟踪器只读当前车速与当前横摆，不对旧轮速时刻插值。
        # 每一路用自己真实的采集与接收时间判断，另检查二者的时间差。
        gyro = latest if independent else next((g for g in reversed(self.gyros) if g[3] <= wheel_ns), None)
        if independent:
            record['sample_mode']='independent_live'
        if not (fresh_source(wheel_ns,live_ns,MAX_WHEEL_AGE) and receipt <= now <= receipt+MAX_WHEEL_AGE):
            reason = 'wheel_timeout'
        elif (gyro is None or not fresh_source(gyro[3],live_ns,MAX_GYRO_AGE)
              or not gyro[1] <= now <= gyro[1]+MAX_GYRO_AGE):
            if latest is None:
                reason = 'no_usable_gyro'
            elif not (fresh_source(latest[3],live_ns,MAX_GYRO_AGE) and latest[1] <= now <= latest[1]+MAX_GYRO_AGE):
                reason = 'gyro_timeout'
            elif gyro is None:
                reason = 'no_gyro_at_or_before_wheel'
            elif wheel_ns-gyro[3] > round(MAX_GYRO_AGE*NS):
                reason = 'wheel_gyro_stamp_skew'
            else:
                reason = 'wheel_gyro_pair_expired'
        elif independent and abs(wheel_ns-gyro[3])>120_000_000:
            reason='wheel_gyro_stamp_skew'
        else:
            return dict(record, t=t, leftRpm=left, rightRpm=right, gyro=gyro[2], gyro_t=gyro[0],
                        wheel_source_ns=wheel_ns, gyro_source_ns=gyro[3], valid=True, reason='ok')
        # These ages explain the existing rejection. A newer gyro may be
        # healthy but cannot be paired with a wheel observation in its past.
        return dict(record, reason=reason, timing_ms=dict(
            wheel_stamp_age=(stamp-t)*1000, wheel_receipt_age=(now-receipt)*1000,
            latest_gyro_stamp_age=(stamp-latest[0])*1000 if latest is not None else None,
            latest_gyro_receipt_age=(now-latest[1])*1000 if latest is not None else None,
            paired_gyro_receipt_age=(now-gyro[1])*1000 if gyro is not None else None,
            wheel_minus_paired_gyro=(t-gyro[0])*1000 if gyro is not None else None))
