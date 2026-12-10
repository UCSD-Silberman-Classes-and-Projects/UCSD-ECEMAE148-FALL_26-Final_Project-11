"""What the turret does at ONE checkpoint: aim -> look -> search -> centre -> read.

This file has no ROS in it, so it can be tested on a laptop with a pretend turret and camera.
The ROS node (inspector_node.py) just calls Scanner.scan() when the car arrives.

The steps, in order:
  1. AIM     go to the GPS aim point (or this checkpoint's default), settle 1 s, look
  2. SEARCH  near search around the aim point, then the full sweep (repeated until time is up).
             A box only counts if it has a LIT LED - lights/windows that look like a board are skipped.
  3. CENTRE  board seen: nudge toward it until it's centred and clear of the edges
             (max 3 nudges, then read anyway and flag partial_view)
  4. READ    several frames -> colour of the lit LED -> majority vote
  Whole thing is capped at TIME_BUDGET_S (90 s): no lit board by then = not_found, car drives on.
  (So an all-LEDs-off board is reported as not_found, not "none".) Turret trouble = not_found at once.
"""
import os
import time
from collections import Counter

from . import settings as S
from .turret import TurretError

LIT = ("red", "yellow", "green", "blue")   # a real board shows exactly one of these


class Scanner:
    def __init__(self, turret, vision, log=print, sleep=time.sleep, clock=time.monotonic):
        self.turret = turret
        self.vision = vision
        self.log = log
        self.sleep = sleep            # passed in so tests can fast-forward time
        self.clock = clock

    # ================================================================== the whole checkpoint
    def scan(self, cp, hint=None, abort=lambda: False):
        """hint = (pan, tilt) from GPS aiming, or None. Returns the result to publish."""
        self.deadline = self.clock() + S.TIME_BUDGET_S
        self.abort = abort
        aim = hint if hint is not None else S.DEFAULT_AIM.get(cp, (0.0, 0.0))
        self.log("CP%d: aiming at pan %.0f, tilt %.0f%s" % (cp, aim[0], aim[1], "" if hint else " (default)"))
        best_reject = None                       # (conf, frame, box, pan, tilt, colour) of the best box with no lit LED
        n_reject = 0
        try:
            while True:                           # keep searching (sweep again) until a lit board or time is up
                for pan, tilt in self._search_positions(aim):
                    if self._out_of_time():
                        return self._give_up(cp, n_reject, best_reject)
                    frame, box = self._look(pan, tilt)
                    if box is None:
                        continue
                    # Only a box with a LIT LED counts. Street lights, windows etc. can score as a
                    # "board" at night but have no coloured LED -> skip them and keep looking.
                    # (_look already prefers the box with a lit LED if there are several in the picture.)
                    quick = self.vision.read_colour(frame, box)
                    if quick not in LIT:
                        n_reject += 1
                        if best_reject is None or box.conf > best_reject[0]:
                            best_reject = (box.conf, frame, box, self.turret.pan, self.turret.tilt, quick)
                        self.log("CP%d: box at pan %.0f, tilt %.0f (conf %.2f) has no lit LED (%s) - keep searching"
                                 % (cp, self.turret.pan, self.turret.tilt, box.conf, quick))
                        continue
                    self.log("CP%d: board with %s LED at pan %.0f, tilt %.0f %s"
                             % (cp, quick, self.turret.pan, self.turret.tilt, box))
                    frame, box, partial = self._centre(frame, box)
                    colour = self._read(frame, box)
                    if colour not in LIT:
                        n_reject += 1
                        self.log("CP%d: after centring the LED reads %s - keep searching" % (cp, colour))
                        continue
                    photo = self._save(cp, frame, box)
                    return self._result(cp, found=True, colour=colour, partial=partial, photo=photo)
                self.log("CP%d: full sweep done, no lit board yet - sweeping again" % cp)
        except TurretError as e:
            self.log("CP%d: turret problem: %s" % (cp, e))
            return self._result(cp, found=False, reason="turret error: %s" % e)

    def _first_lit(self, frame, best):
        """(box, colour) of the strongest box in the frame that shows a lit LED; else (best, its colour)."""
        boxes = getattr(self.vision, "detect_all", lambda f: [best])(frame) or [best]
        for b in boxes:
            if b.conf < S.DETECT_CONF:
                break
            c = self.vision.read_colour(frame, b)
            if c in LIT:
                return b, c
        return best, self.vision.read_colour(frame, best)

    def _closest(self, frame, ref):
        """The box in this frame nearest to `ref` (same board in the next frame), or None."""
        boxes = getattr(self.vision, "detect_all", lambda f: [b for b in [self.vision.detect(f)] if b])(frame)
        boxes = [b for b in boxes if b.conf >= S.DETECT_CONF]
        if not boxes:
            return None
        return min(boxes, key=lambda b: (b.cx - ref.cx) ** 2 + (b.cy - ref.cy) ** 2)

    def _give_up(self, cp, n_reject, best_reject):
        """Time is up and no board with a lit LED was found. Car drives on.
        The photo is the best box that was rejected (if any), so you can see what fooled it."""
        reason = "no board with a lit LED in %d s" % S.TIME_BUDGET_S
        photo = None
        if best_reject is not None:
            conf, frame, box, pan, tilt, colour = best_reject
            reason += "; %d box(es) seen without a lit LED (best %.2f at pan %.0f, tilt %.0f)" % (n_reject, conf, pan, tilt)
            photo = self._save(cp, frame, box)
        self.log("CP%d: %s" % (cp, reason))
        return self._result(cp, found=False, reason=reason, photo=photo)

    # ================================================================== where to look, in order
    def _search_positions(self, aim):
        """Aim point first, then the near search around it, then the full sweep (closest pans first)."""
        a_pan, a_tilt = aim
        yield (a_pan, a_tilt)
        for dp, dt in S.NEAR_SEARCH:
            yield (a_pan + dp, a_tilt + dt)
        pans = []
        p = S.PAN_MIN_DEG
        while p <= S.PAN_MAX_DEG + 1e-6:
            pans.append(p)
            p += S.SWEEP_PAN_STEP
        pans.sort(key=lambda x: abs(x - a_pan))          # start the sweep near the aim point
        for tilt in S.SWEEP_TILTS:
            for pan in pans:
                yield (pan, tilt)

    def _out_of_time(self):
        return self.clock() > self.deadline or self.abort()

    # ================================================================== move + look
    def _look(self, pan, tilt):
        self.turret.move(pan, tilt)
        self.sleep(S.SETTLE_S)                           # let the camera stop shaking
        frame = self.vision.grab()
        box = self.vision.detect(frame)
        if box is not None and box.conf < S.DETECT_CONF:
            box = None
        if box is not None:
            box, _ = self._first_lit(frame, box)        # prefer the box with a lit LED
        return frame, box

    # ================================================================== centring
    def _touches_edge(self, box):
        w, h = self.vision.image_size
        m = S.EDGE_MARGIN_PX
        return box.x1 <= m or box.y1 <= m or box.x2 >= w - m or box.y2 >= h - m

    def _fills_view(self, box):
        w, h = self.vision.image_size
        return box.w >= S.FILL_FRACTION * w or box.h >= S.FILL_FRACTION * h

    def _is_centred(self, box):
        if self._fills_view(box):
            return True
        w, h = self.vision.image_size
        off_x = abs(box.cx - w / 2) / w
        off_y = abs(box.cy - h / 2) / h
        return off_x <= S.CENTRE_TOLERANCE and off_y <= S.CENTRE_TOLERANCE and not self._touches_edge(box)

    def _score(self, box):
        """How good a frame is for reading: fully in view first, then closest to the centre."""
        w, h = self.vision.image_size
        off = abs(box.cx - w / 2) / w + abs(box.cy - h / 2) / h
        return (0 if self._touches_edge(box) and not self._fills_view(box) else 1, -off)

    def _centre(self, frame, box):
        """Nudge toward the board until centred (max MAX_CENTRE_NUDGES).
        Ends pointing at the best view seen. Returns (frame, box, partial_view)."""
        w, h = self.vision.image_size
        best = (frame, box, self.turret.pan, self.turret.tilt)
        for _ in range(S.MAX_CENTRE_NUDGES):
            if self._is_centred(box) or self._out_of_time():
                break
            # pixels off-centre -> degrees. Box right of centre = turn right = pan goes DOWN.
            d_pan = -(box.cx - w / 2) * S.CAMERA_HFOV_DEG / w
            d_tilt = -(box.cy - h / 2) * S.CAMERA_VFOV_DEG / h   # box above centre (small y) = tilt up
            if abs(d_pan) < S.MIN_CORRECTION_DEG and abs(d_tilt) < S.MIN_CORRECTION_DEG:
                break                                    # too small to bother; avoids back-and-forth
            self.log("  nudge: pan %+.0f, tilt %+.0f" % (d_pan, d_tilt))
            new_frame, new_box = self._look(self.turret.pan + d_pan, self.turret.tilt + d_tilt)
            if new_box is None:                          # lost it
                self.log("  centring lost the board")
                break
            frame, box = new_frame, new_box
            if self._score(box) > self._score(best[1]):
                best = (frame, box, self.turret.pan, self.turret.tilt)

        frame, box, pan, tilt = best
        if (pan, tilt) != (self.turret.pan, self.turret.tilt):   # best view was an earlier position
            self.log("  going back to the best view (pan %.0f, tilt %.0f)" % (pan, tilt))
            frame, again = self._look(pan, tilt)
            box = again or box
        partial = self._touches_edge(box) and not self._fills_view(box)
        if partial:
            self.log("  board still touching the edge after centring - reading anyway (partial view)")
        return frame, box, partial

    # ================================================================== reading
    def _read(self, frame, box):
        """Colour from several frames, majority vote. Uses fresh frames from the current view."""
        votes = [self.vision.read_colour(frame, box)]
        for _ in range(S.READ_FRAMES - 1):
            self.sleep(S.READ_FRAME_GAP_S)
            f = self.vision.grab()
            b = self._closest(f, box) or box
            votes.append(self.vision.read_colour(f, b))
        colour, n = Counter(votes).most_common(1)[0]
        self.log("  colour votes %s -> %s" % (votes, colour))
        return colour

    def _save(self, cp, frame, box):
        try:
            os.makedirs(S.PHOTO_DIR, exist_ok=True)
            path = os.path.join(S.PHOTO_DIR, "cp%d.jpg" % cp)
            self.vision.save_photo(frame, box, path)
            return path
        except Exception as e:
            self.log("  could not save photo: %s" % e)
            return None

    # ================================================================== result message
    def _result(self, cp, found, colour=None, partial=False, photo=None, reason=None):
        r = {"cp": cp, "found": found}
        if found:
            r["color"] = colour
            if partial:
                r["partial_view"] = True
        else:
            r["reason"] = reason
        if photo:
            r["image_path"] = photo
        return r
