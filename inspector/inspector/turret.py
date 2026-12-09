"""Talks to the Nano over USB serial. The Pi side of the turret.

    turret = Turret()          # connects
    turret.home()              # Nano finds its stop, goes straight ahead + level
    turret.move(95, 20)        # pan 95 deg left, tilt 20 deg up; returns when the Nano says DONE
    turret.pan, turret.tilt    # where we last told it to go

Any problem (no reply, ERR, unplugged) raises TurretError, so the caller can give up cleanly.
"""
import glob
import os
import time

from . import settings as S


class TurretError(Exception):
    pass


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Turret:
    def __init__(self, port=None, baud=None, log=print, serial_factory=None):
        self.log = log
        self.pan = 0.0
        self.tilt = 0.0
        real_port = serial_factory is None          # (tests pass a fake serial and no real port)
        if serial_factory is None:
            try:
                import serial                              # pyserial
            except ImportError:
                raise TurretError("pyserial is not installed (pip install pyserial)")
            serial_factory = serial.Serial
        port = port or S.SERIAL_PORT
        if real_port and not os.path.exists(port):
            # e.g. the board came back as /dev/ttyACM1 after being replugged
            others = sorted(glob.glob("/dev/ttyACM*"))
            if others:
                self.log("%s not found, using %s" % (port, others[0]))
                port = others[0]
        try:
            self.ser = serial_factory(port, baud or S.SERIAL_BAUD, timeout=0.1)
        except Exception as e:
            raise TurretError("could not open %s: %s" % (port, e))
        time.sleep(2.0)            # opening the port resets the board; give it time to boot
        self._sync()

    def _sync(self):
        """Clear out start-up noise (boot messages, anything echoed back while the port opened):
        send STATUS and discard everything until the POS reply."""
        self.ser.reset_input_buffer()
        for attempt in range(3):
            self._send("STATUS")
            deadline = time.time() + 2.0
            while time.time() < deadline:
                try:
                    line = self.ser.readline().decode(errors="ignore").strip()
                except Exception as e:
                    raise TurretError("serial read failed: %s" % e)
                if line.startswith("POS"):
                    self.ser.reset_input_buffer()
                    return
        raise TurretError("turret board not answering STATUS (wrong port, or firmware not loaded?)")

    # ------------------------------------------------------------------ basic I/O
    def _send(self, text):
        try:
            self.ser.write((text + "\n").encode())
        except Exception as e:
            raise TurretError("serial write failed: %s" % e)

    def _wait_for(self, word, timeout):
        """Read lines until one starts with `word` (READY / DONE). ERR or silence = failure."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                raw = self.ser.readline()
            except Exception as e:
                raise TurretError("serial read failed: %s" % e)
            line = raw.decode(errors="ignore").strip()
            if not line or line.startswith("#"):          # nothing yet / human info line
                continue
            if line.startswith(word):
                return line
            if line.startswith("ERR"):
                raise TurretError("Nano said: %s" % line)
        raise TurretError("no %s from the Nano within %.0f s" % (word, timeout))

    # ------------------------------------------------------------------ commands
    def home(self):
        self.log("Turret: homing")
        self._send("HOME")
        self._wait_for("READY", S.HOME_TIMEOUT_S)
        self.pan, self.tilt = 0.0, 0.0
        self.log("Turret: homed, straight ahead + level")

    def move(self, pan, tilt):
        """Go to (pan, tilt) in degrees, clamped to the limits. Returns the angles actually used."""
        pan = round(clamp(pan, S.PAN_MIN_DEG, S.PAN_MAX_DEG), 1)
        tilt = round(clamp(tilt, S.TILT_MIN_DEG, S.TILT_MAX_DEG), 1)
        self._send("PAN %.1f TILT %.1f" % (pan, tilt))
        self._wait_for("DONE", S.MOVE_TIMEOUT_S)
        self.pan, self.tilt = pan, tilt
        return pan, tilt

    def straight_ahead(self):
        """Back to straight ahead + level, then switch the motors off until the next checkpoint
        (saves battery while driving; the board still remembers its position)."""
        result = self.move(0.0, 0.0)
        self.release()
        return result

    def release(self):
        self._send("RELEASE")
        self._wait_for("DONE", S.MOVE_TIMEOUT_S)

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass
