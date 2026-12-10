"""DonkeyCar part: stop if the lidar sees something in the path ahead, wait until it is gone, carry on.

Runs after CheckpointStop (autopilot only). Turned on with OBSTACLE_STOP = True in myconfig.py.
- Only acts while the car is DRIVING between checkpoints (not at a checkpoint stop or after FINISHED).
- Blocked -> throttle 0 until the corridor has been clear for OBSTACLE_CLEAR_S, however long that takes.
- Blocked longer than OBSTACLE_EMAIL_AFTER_S -> tells mission control (UDP 5602) "OBSTACLE BLOCKED ...",
  which emails + logs it; when the path clears again -> "OBSTACLE CLEARED <seconds>".
- Lidar missing or silent -> does nothing (car drives as before) and prints a warning.

In:  pilot/throttle, pos/x, pos/y, cp/s, cp/state      Out: pilot/throttle
"""
import socket
import time

from lidar_ld19 import LD19, path_check


class ObstacleStop:
    def __init__(self, cfg, telemetry_port=5602):
        g = lambda name, default: getattr(cfg, name, default)
        self.stop_m = g("OBSTACLE_STOP_M", 1.2)
        self.half_width_m = g("OBSTACLE_HALF_WIDTH_M", 0.30)
        self.min_range_m = g("OBSTACLE_MIN_RANGE_M", 0.15)
        self.min_points = g("OBSTACLE_MIN_POINTS", 3)
        self.clear_s = g("OBSTACLE_CLEAR_S", 2.0)
        self.email_after_s = g("OBSTACLE_EMAIL_AFTER_S", 3.0)
        self.ignore = g("LIDAR_IGNORE_SECTORS", [])
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tel_addr = ("127.0.0.1", telemetry_port)
        self.state = "CLEAR"
        self.t_block = self.t_clear = None
        self.reported = False
        self.warn_t = 0.0
        try:
            self.lidar = LD19(port=g("LIDAR_PORT", None), baud=g("LIDAR_BAUD", 230400),
                              angle_offset_deg=g("LIDAR_ANGLE_OFFSET_DEG", 0.0),
                              clockwise=g("LIDAR_CLOCKWISE", True))
            print("ObstacleStop: lidar on %s - stop if anything within %.1f m ahead, +-%.2f m wide"
                  % (self.lidar.port, self.stop_m, self.half_width_m))
        except Exception as e:
            self.lidar = None
            print("ObstacleStop: LIDAR NOT AVAILABLE (%s) - obstacle stop is OFF for this run" % e)

    def _tel(self, msg):
        try:
            self.tx.sendto(msg.encode(), self.tel_addr)
        except OSError:
            pass

    def run(self, throttle, x=None, y=None, s=None, cp_state=None):
        if self.lidar is None:
            return throttle
        now = time.time()
        if self.lidar.age() > 1.0:                       # lidar silent: don't stop the car, just warn
            if now - self.warn_t > 5.0:
                self.warn_t = now
                print("ObstacleStop: WARNING no lidar data for %.0f s - not checking for obstacles" % self.lidar.age())
            if self.state == "BLOCKED":
                self._clear(now)
            return throttle

        blocked, near, n = path_check(self.lidar.points(), self.stop_m, self.half_width_m,
                                      self.min_range_m, self.min_points, self.ignore)

        if self.state == "CLEAR":
            if blocked and cp_state in (None, "DRIVING"):
                self.state, self.t_block, self.t_clear, self.reported = "BLOCKED", now, None, False
                self.near = near
                print("ObstacleStop: PATH BLOCKED - object %.2f m ahead (%d points) - stopping" % (near, n))
                return 0.0
            return throttle

        # BLOCKED
        if blocked:
            self.t_clear = None
            self.near = near
        elif self.t_clear is None:
            self.t_clear = now
        elif now - self.t_clear >= self.clear_s:
            self._clear(now)
            return throttle
        if not self.reported and now - self.t_block >= self.email_after_s:
            self.reported = True
            f = lambda v: "nan" if v is None else "%.2f" % v
            self._tel("OBSTACLE BLOCKED %s %s %s %s" % (f(self.near), f(x), f(y), f(s)))
        return 0.0

    def _clear(self, now):
        secs = now - self.t_block
        print("ObstacleStop: path clear after %.0f s - driving on" % secs)
        if self.reported:
            self._tel("OBSTACLE CLEARED %.0f" % secs)
        self.state, self.t_block, self.t_clear = "CLEAR", None, None

    def shutdown(self):
        if self.lidar is not None:
            self.lidar.close()
        self.tx.close()
