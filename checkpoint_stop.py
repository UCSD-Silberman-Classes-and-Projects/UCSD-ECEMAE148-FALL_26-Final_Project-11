import csv
import math
import socket
import time

try:                                   # GPS aiming settings (optional file next to this one)
    import aim_settings as AIM
except ImportError:
    AIM = None


class CheckpointStop:
    """Stops the car at checkpoints along the recorded path.

    Each loop it works out how far along the path the car is (meters),
    using a forward-only search so the start/end overlap can't confuse it.
    When it passes the next checkpoint it sets throttle to 0, waits until the car has
    actually come to rest, works out where the turret should point (GPS aiming, if
    aim_settings.py has that board), sends "ARRIVED n lap [pan= tilt= dist=]" over UDP,
    and waits for "DONE n" or the time limit, then resumes.

    Also reports to mission control (UDP 5602): POS x y s lap state (5 Hz),
    ARRIVED n lap, RESUMED n lap done|timeout, LAP n.

    In:  pos/x, pos/y, pilot/throttle
    Out: pilot/throttle, cp/s (distance along path), cp/state
    """

    def __init__(self, path_file, checkpoints_s, wait_s=5.0,
                 send_port=5600, listen_port=5601, window=8,
                 log_file='checkpoint_log.csv', telemetry_port=5602, telemetry_hz=5.0,
                 laps=None, end_margin_m=0.5):
        self.pts = []
        with open(path_file) as f:
            for row in csv.reader(f):
                if row:
                    self.pts.append((float(row[0]), float(row[1])))
        self.s = [0.0]
        for i in range(1, len(self.pts)):
            (x0, y0), (x1, y1) = self.pts[i - 1], self.pts[i]
            self.s.append(self.s[-1] + math.hypot(x1 - x0, y1 - y0))

        self.cps = sorted(checkpoints_s)
        self.wait_s = wait_s
        self.window = window          # how many segments ahead to search
        self.seg = 0                  # current path segment (only moves forward)
        self.next_cp = 0              # index into self.cps
        self.lap = 1
        self.wrapped = False          # set by _progress when the car passes the end onto the start
        self.state = 'DRIVING'
        self.stop_t = None
        self.trigger = None           # (s, x, y) when the stop was triggered
        self.last_xy = (None, None)
        self.log_file = log_file
        self.laps = laps              # stop for good after this many laps (None = keep looping)
        self.end_margin_m = end_margin_m

        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(('127.0.0.1', listen_port))
        self.rx.setblocking(False)
        self.send_addr = ('127.0.0.1', send_port)
        self.tel_addr = ('127.0.0.1', telemetry_port)   # mission control
        self.tel_period = 1.0 / telemetry_hz
        self.tel_t = 0.0
        self.arrived_msg = None       # the ARRIVED message for the current stop (re-sent every 1 s)
        self.resend_t = 0.0
        self.rest_check = None        # (t, x, y) used to tell when the car has stopped moving
        self.boards = self._board_positions()
        print('CheckpointStop: path %.1f m, %d points, checkpoints at %s m, wait %.1f s'
              % (self.s[-1], len(self.pts), self.cps, wait_s))
        print('CheckpointStop: %s' % ('stops at the end of lap %d' % laps if laps else 'loops forever (LAPS not set)'))
        print('CheckpointStop: GPS aiming for checkpoints %s'
              % (sorted(self.boards) if self.boards else 'none (no board positions yet)'))

    # ------------------------------------------------------------------ GPS aiming
    def _heading(self, seg):
        """Direction of the recorded path along segment `seg`, as a unit vector (dx, dy)."""
        seg = max(0, min(seg, len(self.pts) - 2))
        (x0, y0), (x1, y1) = self.pts[seg], self.pts[seg + 1]
        L = math.hypot(x1 - x0, y1 - y0) or 1.0
        return (x1 - x0) / L, (y1 - y0) / L

    def _nearest_seg(self, x, y):
        best = (None, 0)
        for i in range(len(self.pts) - 1):
            (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
            dx, dy = x1 - x0, y1 - y0
            L2 = dx * dx + dy * dy
            f = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
            d = math.hypot(x - (x0 + f * dx), y - (y0 + f * dy))
            if best[0] is None or d < best[0]:
                best = (d, i)
        return best[1]

    def _point_at(self, dist):
        """(x, y, segment) of the spot `dist` metres along the recorded path."""
        i = 0
        while i < len(self.s) - 2 and self.s[i + 1] < dist:
            i += 1
        (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
        f = (dist - self.s[i]) / ((self.s[i + 1] - self.s[i]) or 1.0)
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), i

    def _board_positions(self):
        """Turn the tape-measured board offsets in aim_settings.py into map positions (x, y, led height)."""
        out = {}
        if AIM is None:
            return out
        for n, b in getattr(AIM, 'BOARDS', {}).items():
            if b.get('forward') is None or b.get('left') is None or n > len(self.cps):
                continue
            if b.get('car_x') is not None and b.get('car_y') is not None:
                bx, by = b['car_x'], b['car_y']                 # where the car stopped (from the log)
                seg = self._nearest_seg(bx, by)
            else:
                bx, by, seg = self._point_at(self.cps[n - 1])   # fallback: the checkpoint's spot on the path
            ux, uy = self._heading(seg)                         # car's forward direction there
            lx, ly = -uy, ux                                    # car's left direction
            out[n] = (bx + b['forward'] * ux + b['left'] * lx,
                      by + b['forward'] * uy + b['left'] * ly,
                      b.get('led_height', 0.05))
        return out

    def _aim(self, n, x, y):
        """Pan/tilt (degrees) and distance (m) from the turret to board n. None if no board position."""
        if n not in self.boards:
            return None
        bx, by, led_h = self.boards[n]
        ux, uy = self._heading(self.seg)                         # car faces along the path
        lx, ly = -uy, ux
        cx = x + AIM.TURRET_FORWARD_M * ux + AIM.TURRET_LEFT_M * lx   # turret position
        cy = y + AIM.TURRET_FORWARD_M * uy + AIM.TURRET_LEFT_M * ly
        dist = math.hypot(bx - cx, by - cy)
        bearing = math.atan2(by - cy, bx - cx)                   # direction to the board on the map
        heading = math.atan2(uy, ux)                             # direction the car faces
        pan = math.degrees(bearing - heading)
        pan = (pan + 180.0) % 360.0 - 180.0                      # wrap to -180..+180, + = left
        tilt = math.degrees(math.atan2(led_h - AIM.CAMERA_HEIGHT_M, max(dist, 0.05)))
        return pan, tilt, dist

    def _progress(self, x, y):
        """Distance along the path, searching only forward from the current segment."""
        best_d, best_seg, best_f = None, self.seg, 0.0
        last = min(self.seg + self.window, len(self.pts) - 1)
        for i in range(self.seg, last):
            (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
            dx, dy = x1 - x0, y1 - y0
            L2 = dx * dx + dy * dy
            f = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
            d = math.hypot(x - (x0 + f * dx), y - (y0 + f * dy))
            if best_d is None or d < best_d:
                best_d, best_seg, best_f = d, i, f
        # Past the end of the path and back near the start? Then a new lap began.
        if best_seg == len(self.pts) - 2 and best_f >= 1.0:
            d0, seg0, f0 = None, 0, 0.0
            for i in range(0, min(self.window, len(self.pts) - 1)):
                (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
                dx, dy = x1 - x0, y1 - y0
                L2 = dx * dx + dy * dy
                f = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
                d = math.hypot(x - (x0 + f * dx), y - (y0 + f * dy))
                if d0 is None or d < d0:
                    d0, seg0, f0 = d, i, f
            if d0 is not None and d0 < 2.0:
                self.wrapped = True
                best_seg, best_f = seg0, f0
        self.seg = best_seg
        return self.s[best_seg] + best_f * (self.s[best_seg + 1] - self.s[best_seg])

    def _send(self, msg):
        try:
            self.tx.sendto(msg.encode(), self.send_addr)
        except OSError:
            pass

    def _tel(self, msg):
        try:
            self.tx.sendto(msg.encode(), self.tel_addr)
        except OSError:
            pass

    def _got_done(self, n):
        while True:
            try:
                data, _ = self.rx.recvfrom(1024)
            except (BlockingIOError, OSError):
                return False
            if data.decode(errors='ignore').strip() == 'DONE %d' % n:
                return True

    def _log(self, n, how, x, y):
        """One row per stop: where the stop triggered and where the car came to rest."""
        try:
            new = False
            try:
                open(self.log_file).close()
            except FileNotFoundError:
                new = True
            with open(self.log_file, 'a') as f:
                if new:
                    f.write('time,cp,cp_s,trigger_s,trigger_x,trigger_y,rest_x,rest_y,resumed_by,lap\n')
                f.write('%.1f,%d,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%s,%d\n' % (
                    time.time(), n, self.cps[n - 1], self.trigger[0],
                    self.trigger[1], self.trigger[2], x, y, how, self.lap))
        except OSError:
            pass

    def run(self, x, y, throttle):
        if x is None or y is None:
            return throttle, None, self.state
        self.last_xy = (x, y)
        s = self._progress(x, y)
        if self.state == 'FINISHED':
            self.wrapped = False                                 # never start another lap once finished
        if self.wrapped:
            self.wrapped = False
            self.lap += 1
            self.next_cp = 0
            print('Lap %d started: checkpoints reset' % self.lap)
            self._tel('LAP %d' % self.lap)

        t = time.time()
        if t - self.tel_t >= self.tel_period:
            self.tel_t = t
            self._tel('POS %.3f %.3f %.2f %d %s' % (x, y, s, self.lap, self.state))

        if self.state == 'FINISHED':                             # lap(s) done: hold still
            return 0.0, s, self.state

        if self.state == 'DRIVING':
            # Last lap, all checkpoints done, reached the end of the recorded path -> stop for good.
            if (self.laps and self.lap >= self.laps and self.next_cp >= len(self.cps)
                    and s >= self.s[-1] - self.end_margin_m):
                self.state = 'FINISHED'
                print('Lap %d finished at s=%.2f m (x=%.2f, y=%.2f): car stopped. '
                      'Press Start until mode is "user" to drive by hand.' % (self.lap, s, x, y))
                self._tel('FINISHED %d' % self.lap)
                return 0.0, s, self.state
            if self.next_cp < len(self.cps) and s >= self.cps[self.next_cp]:
                n = self.next_cp + 1
                self.state = 'STOPPING'
                self.stop_t = time.time()                        # time limit counts from here
                self.trigger = (s, x, y)
                self.rest_check = (self.stop_t, x, y)
                print('Lap %d CP%d: stop triggered at s=%.2f m (x=%.2f, y=%.2f)' % (self.lap, n, s, x, y))
                return 0.0, s, self.state
            return throttle, s, self.state

        n = self.next_cp + 1
        if self.state == 'STOPPING':
            # Wait until the car has come to rest (moved < 3 cm in 0.5 s, or 2 s max),
            # so the aim is worked out from where it really stopped, not where it started braking.
            t0, x0, y0 = self.rest_check
            now = time.time()
            if now - t0 >= 0.5:
                still = math.hypot(x - x0, y - y0) < 0.03
                if still or now - self.stop_t >= 2.0:
                    self.state = 'STOPPED'
                    aim = self._aim(n, x, y)
                    extra = '' if aim is None else ' pan=%.1f tilt=%.1f dist=%.2f' % aim
                    self.arrived_msg = 'ARRIVED %d %d%s' % (n, self.lap, extra)
                    self.resend_t = now
                    self._send(self.arrived_msg)
                    self._tel('ARRIVED %d %d%s' % (n, self.lap, extra))
                    print('Lap %d CP%d: at rest (x=%.2f, y=%.2f), ARRIVED sent%s'
                          % (self.lap, n, x, y, extra if extra else ' (no aim: board position not set)'))
                else:
                    self.rest_check = (now, x, y)
            if time.time() - self.stop_t > self.wait_s:          # never wait past the time limit
                self.state = 'STOPPED'
            else:
                return 0.0, s, self.state

        # Re-send ARRIVED every second while waiting, in case the bridge missed it
        # (e.g. the ROS side was still starting). The bridge ignores repeats.
        if self.arrived_msg and time.time() - self.resend_t >= 1.0:
            self.resend_t = time.time()
            self._send(self.arrived_msg)

        done = self._got_done(n)
        timed_out = time.time() - self.stop_t > self.wait_s
        if done or timed_out:
            how = 'done' if done else 'timeout'
            print('Lap %d CP%d: resuming (%s). Car came to rest at x=%.2f, y=%.2f' % (self.lap, n, how, x, y))
            self._log(n, how, x, y)
            self._tel('RESUMED %d %d %s' % (n, self.lap, how))
            self.next_cp += 1
            self.arrived_msg = None
            self.state = 'DRIVING'
            return throttle, s, self.state
        return 0.0, s, self.state

    def shutdown(self):
        self.tx.close()
        self.rx.close()
