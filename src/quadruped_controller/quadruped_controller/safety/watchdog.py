class VelocitySaturator:
    def __init__(self, max_linear=0.5, max_angular=1.0):
        self.max_linear = max_linear
        self.max_angular = max_angular

    def apply(self, vx, vy, wz):
        speed = (vx * vx + vy * vy) ** 0.5
        if speed > self.max_linear:
            scale = self.max_linear / speed
            vx, vy = vx * scale, vy * scale
        wz = max(-self.max_angular, min(self.max_angular, wz))
        return vx, vy, wz


class CommandWatchdog:
    def __init__(self, timeout=0.5, enabled=True):
        self.timeout = timeout
        self.enabled = enabled
        self.last_command = 0.0
        self._active = False

    def notify(self, t):
        self.last_command = t
        self._active = True

    def expired(self, t):
        return not self._active or t - self.last_command > self.timeout

    def freeze(self, t):
        return self.expired(t)


class Estop:
    def __init__(self, started=True):
        self.started = started
        self.stopped = not started

    def request_stop(self):
        self.stopped = True
        self.started = False
        return self.stopped

    def request_start(self):
        self.stopped = False
        self.started = True
        return self.started

    def is_running(self):
        return self.started and not self.stopped