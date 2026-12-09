"""Pretend Nano + pretend camera, for testing the turret code on a laptop (no ROS, no hardware).

FakeNano   speaks the same serial protocol as turret_nano.ino (HOME/PAN/TILT -> READY/DONE/ERR)
FakeWorld  a board at a fixed direction; the camera "sees" it if it's inside the field of view,
           cut off at the image edges like a real camera would. Time is simulated, so a
           90-second search runs in a blink.
"""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "inspector"))
from inspector import settings as S
from inspector.vision import Box


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def time(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FakeNano:
    """Behaves like the Nano on the other end of the USB cable."""

    def __init__(self, clock, fail_after=None):
        self.clock = clock
        self.out = []
        self.homed = False
        self.pan = 0.0
        self.tilt = 0.0
        self.moves = 0
        self.fail_after = fail_after          # simulate the Nano dying after N moves

    # pyserial-like interface used by Turret
    def write(self, data):
        cmd = data.decode().strip().upper()
        words = cmd.split()
        if cmd == "HOME":
            self.clock.sleep(380 / 360 * 200 / 80 + 1)      # slow homing
            self.homed, self.pan, self.tilt = True, 0.0, 0.0
            self.out.append("READY")
            return
        if cmd == "STATUS":
            self.out.append("POS %.1f %.1f %d" % (self.pan, self.tilt, 1 if self.homed else 0))
            return
        if cmd == "RELEASE":                               # motors off, position kept
            self.released = True
            self.out.append("DONE")
            return
        if self.fail_after is not None and self.moves >= self.fail_after:
            return                                         # silence: unplugged / crashed
        vals = dict(zip(words[0::2], words[1::2]))
        if not vals or any(k not in ("PAN", "TILT") for k in vals):
            self.out.append("ERR unknown command")
            return
        if "PAN" in vals and not self.homed:
            self.out.append("ERR not homed - send HOME first")
            return
        new_pan = max(S.PAN_MIN_DEG, min(S.PAN_MAX_DEG, float(vals.get("PAN", self.pan))))
        new_tilt = max(S.TILT_MIN_DEG, min(S.TILT_MAX_DEG, float(vals.get("TILT", self.tilt))))
        # stepper ~300 steps/s = 540 deg/s plus accel; servo ~3 ms/deg
        self.clock.sleep(max(abs(new_pan - self.pan) / 400 + 0.2, abs(new_tilt - self.tilt) * 0.003 + 0.15))
        self.pan, self.tilt = new_pan, new_tilt
        self.released = False
        self.moves += 1
        self.out.append("DONE")

    def readline(self):
        if self.out:
            return (self.out.pop(0) + "\n").encode()
        self.clock.sleep(0.1)                 # like a 0.1 s serial timeout
        return b""

    def reset_input_buffer(self):
        self.out.clear()

    def close(self):
        pass


class FakeWorld:
    """The camera's view of one board. Board direction (pan, tilt) and angular size in degrees."""

    image_size = (640, 480)

    def __init__(self, nano, board=(40.0, 5.0), size=(20.0, 12.0), colour="red", present=True,
                 misread=0.1, seed=1):
        self.nano = nano
        self.board = board
        self.size = size
        self.colour = colour
        self.present = present
        self.misread = misread
        self.rng = random.Random(seed)
        self.frames = 0

    def grab(self):
        self.frames += 1
        return {"pan": self.nano.pan, "tilt": self.nano.tilt}

    def detect(self, frame):
        if not self.present:
            return None
        w, h = self.image_size
        # board centre relative to where the camera points; + pan = board to the LEFT
        dx = self.board[0] - frame["pan"]
        dy = self.board[1] - frame["tilt"]
        cx = w / 2 - dx * w / S.CAMERA_HFOV_DEG
        cy = h / 2 - dy * h / S.CAMERA_VFOV_DEG
        bw = self.size[0] * w / S.CAMERA_HFOV_DEG
        bh = self.size[1] * h / S.CAMERA_VFOV_DEG
        x1, x2, y1, y2 = cx - bw / 2, cx + bw / 2, cy - bh / 2, cy + bh / 2
        vx1, vx2, vy1, vy2 = max(0, x1), min(w, x2), max(0, y1), min(h, y2)
        if vx2 <= vx1 or vy2 <= vy1:
            return None
        visible = (vx2 - vx1) * (vy2 - vy1) / (bw * bh)
        if visible < 0.35:                    # too little of the board for YOLO to recognise
            return None
        return Box(vx1, vy1, vx2, vy2, 0.6 + 0.35 * visible)

    def read_colour(self, frame, box):
        if self.rng.random() < self.misread:
            return self.rng.choice(["green", "yellow", "blue", "red"])
        return self.colour

    def save_photo(self, frame, box, path):
        pass
