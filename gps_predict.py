import math
import time


class GpsPredict:
    """Fills in the car's position between slow (~1 Hz) GPS fixes.
    From the last fixes it estimates speed, heading and turn rate, then
    predicts where the car is now (constant speed, constant turn rate).
    In: pos/x, pos/y   Out: pos/x, pos/y   (meters)"""

    def __init__(self, max_predict_s=1.5, smooth=0.5):
        self.max_predict_s = max_predict_s  # cap on how far past a fix to predict
        self.smooth = smooth                # 0-1: weight of the newest turn-rate estimate
        self.fix = None         # (x, y, t) of the latest fix
        self.speed = 0.0        # m/s
        self.heading = None     # rad, at the latest fix
        self.turn_rate = 0.0    # rad/s
        self.chord_heading = None

    def run(self, x, y):
        now = time.time()
        if x is None or y is None:
            return x, y

        if self.fix is None or (x, y) != (self.fix[0], self.fix[1]):
            # new GPS fix
            if self.fix is not None:
                dt = now - self.fix[2]
                dx, dy = x - self.fix[0], y - self.fix[1]
                dist = math.hypot(dx, dy)
                if 0.2 < dt < 3.0 and dist > 0.05:
                    chord = math.atan2(dy, dx)          # average heading over the last step
                    if self.chord_heading is not None:
                        dh = math.atan2(math.sin(chord - self.chord_heading),
                                        math.cos(chord - self.chord_heading))
                        a = self.smooth
                        self.turn_rate = a * (dh / dt) + (1.0 - a) * self.turn_rate
                    self.chord_heading = chord
                    self.heading = chord + self.turn_rate * dt / 2.0   # heading at this fix
                    self.speed = dist / dt
                else:   # stopped or data gap: don't predict
                    self.speed = 0.0
                    self.turn_rate = 0.0
                    self.heading = None
                    self.chord_heading = None
            self.fix = (x, y, now)
            return x, y

        # between fixes: predict
        if self.heading is None or self.speed == 0.0:
            return x, y
        tau = min(now - self.fix[2], self.max_predict_s)
        h0, w, v = self.heading, self.turn_rate, self.speed
        if abs(w) < 1e-3:
            px = self.fix[0] + v * tau * math.cos(h0)
            py = self.fix[1] + v * tau * math.sin(h0)
        else:
            r = v / w
            px = self.fix[0] + r * (math.sin(h0 + w * tau) - math.sin(h0))
            py = self.fix[1] - r * (math.cos(h0 + w * tau) - math.cos(h0))
        return px, py
