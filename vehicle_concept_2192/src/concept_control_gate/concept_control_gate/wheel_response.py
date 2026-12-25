"""按实际发送的右、左轮请求检查持续单侧无响应。不会发控制指令。"""
from struct import unpack

NS = 1_000_000_000
MIN_REQUEST = 90      # 只查强正请求。转弯内侧低请求、原车微调区不作失效判定。
QUIET = 4             # rpm，约 0.053 m/s
PEER_MOVING = 10      # 对侧须已在正转
MIN_NS = NS // 2
MAX_GAP = NS // 5
NAMES = ('right_wheel_unresponsive', 'left_wheel_unresponsive')


class WheelResponse:
    """每次只统计新的 0x711 采样。重发 0x210、IMU 回调不增加证据。"""
    def __init__(self):
        self.last_cmd = None
        self.last_sensor = None
        self.drive_start = None
        self.slow_start = None
        self.slow_samples = 0
        self.strong = [None, None]
        self.first = [None, None]
        self.samples = [0, 0]

    def clear(self, i):
        self.first[i] = None
        self.samples[i] = 0

    def sent(self, t_ns, payload):
        # 同一单线程回调中的实际输出，停机、手动和零帧均切断此前的累计。
        gap = self.last_cmd is None or not 0 <= t_ns - self.last_cmd <= MAX_GAP
        self.last_cmd = t_ns
        commands = unpack('<ii', bytes(payload))
        # 看实际软件输出，不使用电机反函数去估计车速。内轮低请求时仍需两侧总和足够高。
        strong_drive = min(commands) > 0 and sum(commands) >= 210
        if gap or not strong_drive:
            self.drive_start = self.slow_start = None
            self.slow_samples = 0
        if strong_drive and self.drive_start is None:
            self.drive_start = t_ns
        for i, rpm in enumerate(commands):
            if gap or rpm < MIN_REQUEST:
                self.strong[i] = None
                self.clear(i)
            if rpm >= MIN_REQUEST and self.strong[i] is None:
                self.strong[i] = t_ns

    def measured(self, t_ns, right, left):
        if self.last_sensor is not None and t_ns <= self.last_sensor:
            return ''
        gap = self.last_sensor is not None and t_ns - self.last_sensor > MAX_GAP
        self.last_sensor = t_ns
        rpm = (right, left)
        for i in (0, 1):
            if gap:
                self.clear(i)
            # 回传可能比最后一次重发早。只从该侧进入连续强请求后的采样开始。
            if (self.strong[i] is None or t_ns < self.strong[i]
                    or t_ns - self.last_cmd > MAX_GAP or rpm[i] > QUIET
                    or rpm[1-i] < PEER_MOVING):
                self.clear(i)
                continue
            if self.first[i] is None:
                self.first[i] = t_ns
            self.samples[i] += 1
            if self.samples[i] >= 4 and t_ns - self.first[i] >= MIN_NS:
                return NAMES[i]
        # 单边动力丢失时两侧都可能被动转动。保留正常起步窗口，只查持续慢滚。
        # 轮速和 10..44 rpm 约为平均轮速 0.066..0.293 m/s。更低沿用原双轮静止保护。
        if (self.drive_start is None or t_ns < self.drive_start
                or t_ns - self.last_cmd > MAX_GAP or not 10 <= right + left <= 44):
            self.slow_start = None
            self.slow_samples = 0
        else:
            if gap or self.slow_start is None:
                self.slow_start = t_ns
                self.slow_samples = 0
            self.slow_samples += 1
            if t_ns - self.slow_start >= 1_250_000_000 and self.slow_samples >= 8:
                return 'weak_drive_response'
        return ''
