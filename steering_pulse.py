import time

class SteeringPulse:
    def __init__(self, hold_s=0.5):
        self.hold_s = hold_s
        self.last_pos = None
        self.fix_time = 0.0

    def run(self, steering, x, y):
        now = time.time()
        if x is not None and (x, y) != self.last_pos:
            self.last_pos = (x, y)
            self.fix_time = now
        if steering is None:
            return steering
        if now - self.fix_time > self.hold_s:
            return 0.0
        return steering
