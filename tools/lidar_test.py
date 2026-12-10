"""Bench test for the LD19 lidar (LDROBOT D500 kit). Run on the Pi (NOT in the container), car on a stand:

  ~/env/bin/python ~/gpscar/tools/lidar_test.py                 uses LIDAR_* / OBSTACLE_* from myconfig.py
  ~/env/bin/python ~/gpscar/tools/lidar_test.py offset=90       try another "straight ahead" angle

Prints once a second:
  - packets/s and spin rate (want ~10 turns/s)
  - NEAREST object anywhere (beyond the min range) with the lidar's RAW angle
      -> to set LIDAR_ANGLE_OFFSET_DEG: put a box ~0.5 m straight in front of the car,
         read its raw angle, put that number in myconfig.py
  - AHEAD: what the obstacle stop sees in its corridor, and BLOCKED / clear
Ctrl-C to stop.
"""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from lidar_ld19 import LD19, path_check   # noqa: E402

try:
    import myconfig as C                    # the car's settings, if run from the repo
except Exception:
    C = None
g = lambda name, default: getattr(C, name, default) if C is not None else default

opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
offset = float(opts.get("offset", g("LIDAR_ANGLE_OFFSET_DEG", 0.0)))
stop_m = float(opts.get("stop", g("OBSTACLE_STOP_M", 1.2)))
half_w = float(opts.get("width", g("OBSTACLE_HALF_WIDTH_M", 0.30)))
min_r = float(opts.get("min", g("OBSTACLE_MIN_RANGE_M", 0.15)))
min_pts = g("OBSTACLE_MIN_POINTS", 3)
ignore = g("LIDAR_IGNORE_SECTORS", [])

lid = LD19(port=opts.get("port", g("LIDAR_PORT", None)), baud=g("LIDAR_BAUD", 230400),
           angle_offset_deg=offset, clockwise=g("LIDAR_CLOCKWISE", True))
print("lidar on %s | ahead = raw %.0f deg | corridor %.2f m ahead, +-%.2f m | ignore < %.2f m"
      % (lid.port, offset, stop_m, half_w, min_r))
last_p = 0
try:
    while True:
        time.sleep(1.0)
        pk, last_p = lid.packets - last_p, lid.packets
        pts = lid.points()
        if lid.age() > 1.0:
            print("no data from the lidar for %.0f s (bad CRC packets: %d) - spinning? right baud?" % (lid.age(), lid.bad))
            continue
        far = [p for p in pts if p[1] >= min_r]
        near = min(far, key=lambda p: p[1]) if far else None
        blocked, ahead, n = path_check(pts, stop_m, half_w, min_r, min_pts, ignore)
        print("%3d pkt/s  %4.1f turns/s  %3d pts | nearest %s | AHEAD: %s"
              % (pk, lid.speed / 360.0, len(pts),
                 "%.2f m at raw %5.1f (car %+5.0f)" % (near[1], near[2], near[0]) if near else "-",
                 ("BLOCKED %.2f m (%d pts)" % (ahead, n)) if blocked else
                 ("clear" + (" (%d pt%s, need %d)" % (n, "" if n == 1 else "s", min_pts) if n else ""))))
except KeyboardInterrupt:
    pass
finally:
    lid.close()
