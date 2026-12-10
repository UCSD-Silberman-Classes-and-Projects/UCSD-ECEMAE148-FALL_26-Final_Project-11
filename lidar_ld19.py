"""LDROBOT LD19 lidar (sold as the "D500" kit, CP2102 USB adapter) - reader + "is the path ahead blocked?".

Used by obstacle_stop.py (DonkeyCar part) and tools/lidar_test.py (bench test).

The LD19 streams on its own at 230400 baud, ~10 turns/s, ~4500 points/s, in 47-byte packets:
  0x54 0x2C | speed(2) | start angle(2, 0.01 deg) | 12 x [distance(2, mm) intensity(1)] |
  end angle(2) | timestamp(2) | CRC8(1)
Angles from the lidar go CLOCKWISE seen from above. Here everything is turned into the CAR's frame:
  0 deg = straight ahead (set LIDAR_ANGLE_OFFSET_DEG = the lidar's own angle for "ahead"),
  + = left (same as the turret), x = forward, y = left, metres.
"""
import glob
import math
import threading
import time

PACKET_LEN = 47
HEADER = 0x54
VERLEN = 0x2C


def _crc_table():
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        t.append(c)
    return t


CRC_TABLE = _crc_table()


def crc8(data):
    c = 0
    for b in data:
        c = CRC_TABLE[(c ^ b) & 0xFF]
    return c


def parse_packet(p):
    """47 bytes -> (speed deg/s, [(angle_deg, distance_m, intensity), ...]) or None if bad."""
    if len(p) != PACKET_LEN or p[0] != HEADER or p[1] != VERLEN or crc8(p[:46]) != p[46]:
        return None
    speed = p[2] | (p[3] << 8)
    a0 = (p[4] | (p[5] << 8)) / 100.0
    a1 = (p[42] | (p[43] << 8)) / 100.0
    if a1 < a0:
        a1 += 360.0
    step = (a1 - a0) / 11.0
    pts = []
    for i in range(12):
        o = 6 + 3 * i
        d = (p[o] | (p[o + 1] << 8)) / 1000.0
        pts.append(((a0 + step * i) % 360.0, d, p[o + 2]))
    return speed, pts


def find_port():
    """The lidar's CP2102 USB adapter, by name (port numbers change with plug-in order)."""
    ports = sorted(glob.glob("/dev/serial/by-id/usb-Silicon_Labs_CP2102*"))
    return ports[0] if ports else None


class LD19:
    """Reads the lidar in a background thread and keeps the latest distance per degree."""

    def __init__(self, port=None, baud=230400, angle_offset_deg=0.0, clockwise=True, min_intensity=0):
        import serial
        self.port = port or find_port()
        if not self.port:
            raise RuntimeError("lidar not found (no /dev/serial/by-id/usb-Silicon_Labs_CP2102*) - plugged in?")
        self.ser = serial.Serial(self.port, baud, timeout=0.1)
        self.offset = angle_offset_deg
        self.clockwise = clockwise
        self.min_intensity = min_intensity
        self.bins = [None] * 360            # per car-frame degree (0..359): (distance m, intensity, time, raw angle)
        self.speed = 0                      # deg/s from the lidar
        self.packets = 0
        self.bad = 0
        self.last_t = 0.0
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def car_angle(self, raw):
        """Lidar angle -> car frame (0 = ahead, + = left), -180..180."""
        a = raw - self.offset
        if self.clockwise:
            a = -a
        return (a + 180.0) % 360.0 - 180.0

    def _loop(self):
        buf = bytearray()
        while self.running:
            try:
                buf += self.ser.read(512)
            except Exception:
                time.sleep(0.2)
                continue
            while len(buf) >= PACKET_LEN:
                i = buf.find(bytes([HEADER, VERLEN]))
                if i < 0:
                    del buf[:-1]
                    break
                if i > 0:
                    del buf[:i]
                if len(buf) < PACKET_LEN:
                    break
                res = parse_packet(bytes(buf[:PACKET_LEN]))
                if res is None:
                    self.bad += 1
                    del buf[:1]
                    continue
                del buf[:PACKET_LEN]
                speed, pts = res
                now = time.time()
                with self.lock:
                    self.speed = speed
                    self.packets += 1
                    self.last_t = now
                    for raw, d, inten in pts:
                        if d <= 0 or inten < self.min_intensity:
                            continue
                        b = int(round(self.car_angle(raw))) % 360
                        self.bins[b] = (d, inten, now, raw)

    def points(self, max_age_s=0.4):
        """Fresh points as [(car_angle_deg, distance_m, raw_angle_deg)]."""
        now = time.time()
        out = []
        with self.lock:
            for b, v in enumerate(self.bins):
                if v is not None and now - v[2] <= max_age_s:
                    a = b if b <= 180 else b - 360
                    out.append((a, v[0], v[3]))
        return out

    def age(self):
        return time.time() - self.last_t if self.last_t else float("inf")

    def close(self):
        self.running = False
        try:
            self.ser.close()
        except Exception:
            pass


def path_check(points, stop_m=1.2, half_width_m=0.30, min_range_m=0.15, min_points=3, ignore=()):
    """Is something in the corridor straight ahead? -> (blocked, nearest_ahead_m, n_points).
    Corridor = from min_range_m to stop_m ahead, half_width_m to each side of the car's centreline.
    `ignore` = [(from_deg, to_deg), ...] car-frame sectors to skip (e.g. the turret mast)."""
    near, n = None, 0
    for a, d, _raw in points:
        if d < min_range_m or any(lo <= a <= hi for lo, hi in ignore):
            continue
        x = d * math.cos(math.radians(a))
        y = d * math.sin(math.radians(a))
        if 0.0 < x <= stop_m and abs(y) <= half_width_m:
            n += 1
            if near is None or x < near:
                near = x
    return n >= min_points, near, n
