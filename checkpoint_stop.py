import csv
import math
import socket
import time


class CheckpointStop:
    """Stops the car at checkpoints along the recorded path.

    Each loop it works out how far along the path the car is (meters),
    using a forward-only search so the start/end overlap can't confuse it.
    When it passes the next checkpoint it sets throttle to 0, sends
    "ARRIVED n" over UDP, and waits for "DONE n" or a timeout, then resumes.

    In:  pos/x, pos/y, pilot/throttle
    Out: pilot/throttle, cp/s (distance along path), cp/state
    """

    def __init__(self, path_file, checkpoints_s, wait_s=5.0,
                 send_port=5600, listen_port=5601, window=8,
                 log_file='checkpoint_log.csv'):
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
        self.state = 'DRIVING'
        self.stop_t = None
        self.trigger = None           # (s, x, y) when the stop was triggered
        self.last_xy = (None, None)
        self.log_file = log_file

        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(('127.0.0.1', listen_port))
        self.rx.setblocking(False)
        self.send_addr = ('127.0.0.1', send_port)
        print('CheckpointStop: path %.1f m, %d points, checkpoints at %s m, wait %.1f s'
              % (self.s[-1], len(self.pts), self.cps, wait_s))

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
        self.seg = best_seg
        return self.s[best_seg] + best_f * (self.s[best_seg + 1] - self.s[best_seg])

    def _send(self, msg):
        try:
            self.tx.sendto(msg.encode(), self.send_addr)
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
                    f.write('time,cp,cp_s,trigger_s,trigger_x,trigger_y,rest_x,rest_y,resumed_by\n')
                f.write('%.1f,%d,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%s\n' % (
                    time.time(), n, self.cps[n - 1], self.trigger[0],
                    self.trigger[1], self.trigger[2], x, y, how))
        except OSError:
            pass

    def run(self, x, y, throttle):
        if x is None or y is None:
            return throttle, None, self.state
        self.last_xy = (x, y)
        s = self._progress(x, y)

        if self.state == 'DRIVING':
            if self.next_cp < len(self.cps) and s >= self.cps[self.next_cp]:
                n = self.next_cp + 1
                self.state = 'STOPPED'
                self.stop_t = time.time()
                self.trigger = (s, x, y)
                self._send('ARRIVED %d' % n)
                print('CP%d: stop triggered at s=%.2f m (x=%.2f, y=%.2f)' % (n, s, x, y))
                return 0.0, s, self.state
            return throttle, s, self.state

        n = self.next_cp + 1
        done = self._got_done(n)
        timed_out = time.time() - self.stop_t > self.wait_s
        if done or timed_out:
            how = 'done' if done else 'timeout'
            print('CP%d: resuming (%s). Car came to rest at x=%.2f, y=%.2f' % (n, how, x, y))
            self._log(n, how, x, y)
            self.next_cp += 1
            self.state = 'DRIVING'
            return throttle, s, self.state
        return 0.0, s, self.state

    def shutdown(self):
        self.tx.close()
        self.rx.close()
