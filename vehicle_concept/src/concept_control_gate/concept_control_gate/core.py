"""Pure gate state machine. All event handlers run on one ROS executor thread."""
import math

ZERO = (0.0, 0.0)
ZERO_FRAME = bytes(8)
COMMAND_TIMEOUT = .25
# 只允许短缺帧后重新接收指令，不延长旧指令的有效期。
RECOVERY_TIMEOUT = 2 * COMMAND_TIMEOUT
AUTO_CAPTURE_HOLD_TIMEOUT = .30
ACCEPT_IMAGE_TIMEOUT = .26
CAN_TIMEOUT = .1


class Gate:
    def __init__(self):
        self.recover_gap = False
        self.enabled = False
        self.estop = False
        self.manual_held = False
        self.paused = True
        self.joy_at = -math.inf
        self.joy_stamp = -1
        self.auto_at = -math.inf
        self.auto_stamp = -1
        self.plan_speed = 0.
        self.last_wheel_ns = -1
        self.tracking_deadline = math.inf
        self.resume_stamp = math.inf
        self.manual = self.auto = ZERO
        self.reason = 'startup'
        self.zero_issued = False
        self.fence = math.inf
        self.last_can = -1
        self.ready = False
        self.last_receipt = -math.inf
        self.sent = ZERO

    def barrier(self, stamp, reason):
        self.ready = False
        self.fence = stamp
        self.zero_issued = False
        self.last_can = stamp
        self.last_receipt = -math.inf
        self.sent = ZERO
        self.reason = reason

    def pause(self, stamp, reason):
        self.paused = True
        self.plan_speed = 0.
        self.tracking_deadline = math.inf
        self.auto_at = -math.inf
        self.resume_stamp = math.inf
        self.barrier(stamp, reason)

    def enable(self, enabled, stamp):
        if enabled and (self.estop or self.manual_held):
            return False
        self.enabled = enabled
        self.pause(stamp, 'output_enabled' if enabled else 'output_disabled')
        return True

    def emergency(self, active, stamp):
        if self.estop != active:
            self.estop = active
            self.enabled = False
            self.pause(stamp, 'estop' if active else 'estop_released')

    def joy(self, held, command, source, stamp, now):
        if not 0 <= stamp-source <= COMMAND_TIMEOUT or source <= self.joy_stamp:
            return
        self.joy_at, self.joy_stamp = now, source
        if self.manual_held != held:
            self.pause(stamp, 'manual_takeover' if held else 'manual_released')
        self.manual_held = held
        self.manual = command if held else ZERO

    def resume(self, stamp, now):
        if not self.enabled or self.estop or self.manual_held or now-self.joy_at > COMMAND_TIMEOUT:
            return False
        self.pause(stamp, 'waiting_new_auto')
        self.paused = False
        self.resume_stamp = stamp
        return True

    def auto_is_fresh(self, stamp, now):
        return (self.reason != "waiting_fresh_auto" and 0 <= now-self.auto_at <= COMMAND_TIMEOUT
                and 0 <= stamp-self.auto_stamp <= AUTO_CAPTURE_HOLD_TIMEOUT)

    def wait_for_image(self, stamp):
        # 不更新最后有效命令的双时钟。清空跟踪修正，恢复前仍须确认零帧。
        self.auto = ZERO
        self.plan_speed = 0.
        self.tracking_deadline = math.inf
        if self.sent != ZERO:
            self.barrier(stamp, 'waiting_fresh_auto')
        self.reason = 'waiting_fresh_auto'

    def check_auto_time(self, stamp, now):
        if self.auto_at == -math.inf:
            return
        capture_age = stamp - self.auto_stamp
        receipt_age = now - self.auto_at
        deadline = RECOVERY_TIMEOUT if self.recover_gap else COMMAND_TIMEOUT
        if not 0 <= receipt_age <= deadline or not capture_age >= 0:
            self.pause(stamp, 'auto_timeout')
        elif capture_age > AUTO_CAPTURE_HOLD_TIMEOUT or receipt_age > COMMAND_TIMEOUT:
            if self.recover_gap:
                self.wait_for_image(stamp)
            else:
                self.pause(stamp, 'image_timeout')

    def command(self, value, source, stamp, now):
        if self.paused or self.estop or not self.enabled or self.manual_held:
            return 'inactive'
        # Enforce deadlines even if a new callback runs before the watchdog tick.
        self.check_auto_time(stamp, now)
        if self.paused:
            return 'timed_out'
        if source <= max(self.resume_stamp, self.auto_stamp):
            return 'before_resume_or_duplicate'
        if self.recover_gap and math.isfinite(source) and stamp-source > ACCEPT_IMAGE_TIMEOUT:
            self.wait_for_image(stamp)
            return 'expired_image'
        if not 0 <= stamp-source <= ACCEPT_IMAGE_TIMEOUT:
            return 'expired_or_future'
        if not all(map(math.isfinite, value)):
            return 'nonfinite'
        self.auto, self.auto_stamp, self.auto_at = value, source, now
        self.plan_speed = value[0]
        self.tracking_deadline = math.inf
        self.reason = 'auto_command_received'
        return 'accepted'

    def correction(self, value, plan_stamp, wheel_ns, gyro_ns, stamp, now):
        """A fresh wheel/IMU correction never renews the camera watchdog."""
        if (self.paused or self.estop or not self.enabled or self.manual_held or not self.ready
                or self.reason != 'auto_command_received' or now-self.joy_at > COMMAND_TIMEOUT):
            return 'inactive'
        if plan_stamp != self.auto_stamp or not self.auto_is_fresh(stamp, now):
            return 'superseded_or_expired_plan'
        wheel, gyro = wheel_ns / 1e9, gyro_ns / 1e9
        if (not self.auto_stamp < wheel <= stamp or not 0 < gyro <= wheel
                or stamp-gyro > .15 or wheel_ns <= self.last_wheel_ns or stamp >= self.tracking_deadline):
            return 'stale_or_reused_feedback'
        if not all(map(math.isfinite,value)) or not 0 < value[0] <= self.plan_speed:
            return 'outside_forward_plan'
        self.auto = value
        self.last_wheel_ns = wheel_ns
        # The correction's rollout covers this hold and a subsequent stop.
        self.tracking_deadline = min(self.auto_stamp+COMMAND_TIMEOUT, wheel+.20)
        return 'accepted'

    def demand(self, stamp, now):
        if not self.enabled or self.estop:
            return ZERO
        if now-self.joy_at > COMMAND_TIMEOUT:
            if self.reason != 'joy_timeout':
                self.manual = ZERO
                self.pause(stamp, 'joy_timeout')
            return ZERO
        if self.manual_held:
            return self.manual
        if self.paused or self.auto_at == -math.inf:
            return ZERO
        self.check_auto_time(stamp, now)
        if self.paused or self.reason == 'waiting_fresh_auto':
            return ZERO
        if stamp >= self.tracking_deadline:
            self.auto = ZERO
            self.plan_speed = 0.
            return ZERO
        return self.auto

    def tick(self, stamp, now):
        demand = self.demand(stamp, now)
        if self.ready and now-self.last_receipt > CAN_TIMEOUT:
            self.enabled = False
            self.pause(stamp, 'motor_timeout')
            demand = ZERO
        # A new zero must reach the legacy converter and be acknowledged before
        # issuing nonzero commands after an authority transition.
        if demand == ZERO and self.sent != ZERO:
            self.barrier(stamp, 'zero_requested')
        if not self.ready and not self.zero_issued:
            self.fence = stamp
            self.zero_issued = True
        self.sent = demand if self.ready else ZERO
        return self.sent

    def motor(self, payload, source, stamp, now):
        demand = self.demand(stamp, now)
        if not self.enabled or self.estop or source <= self.last_can or not 0 <= stamp-source <= CAN_TIMEOUT:
            return ZERO_FRAME
        self.last_can = source
        if not self.ready:
            if self.zero_issued and payload == ZERO_FRAME and source > self.fence:
                self.ready = True
            self.last_receipt = now
            return ZERO_FRAME
        if now-self.last_receipt > CAN_TIMEOUT:
            self.enabled = False
            self.pause(stamp, 'motor_timeout')
            return ZERO_FRAME
        self.last_receipt = now
        return payload if demand != ZERO and self.sent != ZERO else ZERO_FRAME
