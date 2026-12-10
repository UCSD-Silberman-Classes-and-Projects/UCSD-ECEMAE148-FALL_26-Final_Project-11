"""Mission control for the GPS inspection robot.

Runs on the Pi (outside Docker), next to DonkeyCar:
    ~/env/bin/python ~/mission_control/mission_control.py

Inputs
  UDP  :5602  from DonkeyCar (checkpoint_stop.py):
          POS x y s lap state      a few times per second
          ARRIVED n lap [pan=.. tilt=.. dist=..]   car stopped at checkpoint n
          RESUMED n lap done|timeout
          LAP n                    a new lap started
  HTTP POST /api/scan  from the ROS bridge node, after each scan:
          {"cp": 2, "found": true, "color": "red", "image_b64": "<jpeg, optional>"}

Outputs
  Dashboard     http://<pi-ip>:5000
  Emails        instant fault alert + LLM lap report (or files in ~/mission_data/outbox)
  Logs          ~/mission_data/events.log, history.jsonl, images/, reports/
"""
import base64
import json
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import config
import checker
import llm
import notifier

HERE = os.path.dirname(os.path.abspath(__file__))
LOCK = threading.RLock()
RUN_ID = time.strftime("%Y%m%d_%H%M%S")

STATE = {
    "run_id": RUN_ID,
    "car": {"x": None, "y": None, "s": None, "lap": 1, "state": "waiting", "t": 0},
    "lap": 1,
    "laps": {},        # lap -> {cp -> {...}}
    "finalized": [],   # laps whose report has been started
    "trail": [],       # recent positions for the map
    "events": [],
    "reports": [],     # newest last
}


# ------------------------------------------------------------------ helpers
def now():
    return time.time()


def event(text, level="info"):
    e = {"t": now(), "level": level, "text": text}
    with LOCK:
        STATE["events"].append(e)
        del STATE["events"][:-300]
    print("[%s] %s" % (time.strftime("%H:%M:%S"), text), flush=True)
    try:
        with open(os.path.join(config.DATA_DIR, "events.log"), "a") as f:
            f.write("%s %s %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), level.upper(), text))
    except OSError:
        pass


def lap_entry(lap):
    """Per-lap checkpoint table, created on first use."""
    laps = STATE["laps"]
    if lap not in laps:
        laps[lap] = {cp: {"status": "pending", "result": None, "image": None, "t": None}
                     for cp in config.CHECKPOINTS}
    return laps[lap]


def background(fn, *args):
    threading.Thread(target=fn, args=args, daemon=True).start()


# ------------------------------------------------------------------ lap finish + report
def maybe_finish_lap(lap):
    with LOCK:
        if lap in STATE["finalized"]:
            return
        entry = lap_entry(lap)
        if any(v["status"] in ("pending", "scanning") for v in entry.values()):
            return
        STATE["finalized"].append(lap)
        results = {str(cp): {"status": v["status"], "result": v["result"]} for cp, v in entry.items()}
    record = {"run_id": RUN_ID, "lap": lap, "t": now(),
              "results": {cp: r["result"] for cp, r in results.items() if r["status"] != "missed"},
              "status": {cp: r["status"] for cp, r in results.items()}}
    checker.append_history(config.HISTORY_FILE, record)
    event("Lap %d complete - writing report" % lap)
    background(write_report, lap, results)


def write_report(lap, results):
    history = checker.load_history(config.HISTORY_FILE, config.HISTORY_LAPS_FOR_PATTERNS)
    patterns = checker.fault_patterns(history)
    t0 = now()
    text, source = llm.lap_report(lap, results, patterns, len(history))
    took = now() - t0
    n_fault = sum(1 for r in results.values() if r["status"] == "fault")
    with LOCK:
        STATE["reports"].append({"lap": lap, "t": now(), "text": text, "source": source,
                                 "patterns": patterns, "faults": n_fault})
        del STATE["reports"][:-10]
    os.makedirs(os.path.join(config.DATA_DIR, "reports"), exist_ok=True)
    with open(os.path.join(config.DATA_DIR, "reports", "%s_lap%d.txt" % (RUN_ID, lap)), "w") as f:
        f.write(text + "\n")
    event("Lap %d report ready (%s, %.1f s)" % (lap, "LLM" if source == "llm" else "template", took),
          "info" if source == "llm" else "warn")
    if config.EMAIL_LAP_REPORT:
        subject = "Inspection report - lap %d: %s" % (
            lap, "all clear" if n_fault == 0 else "%d checkpoint(s) with faults" % n_fault)
        res = notifier.send_email(subject, text)
        event("Lap %d report email: %s" % (lap, res))


# ------------------------------------------------------------------ inputs
def handle_udp(line):
    parts = line.split()
    if not parts:
        return
    kind = parts[0]
    try:
        if kind == "POS" and len(parts) >= 6:
            x, y, s = float(parts[1]), float(parts[2]), float(parts[3])
            lap, st = int(parts[4]), parts[5]
            if STATE.get("blocked"):
                st = "BLOCKED"
            with LOCK:
                STATE["car"] = {"x": x, "y": y, "s": s, "lap": lap, "state": st, "t": now()}
                tr = STATE["trail"]
                if not tr or abs(tr[-1][0] - x) + abs(tr[-1][1] - y) > 0.15:
                    tr.append([round(x, 2), round(y, 2)])
                    del tr[:-1500]
        elif kind == "LAP":
            lap = int(parts[1])
            prev = STATE["lap"]
            with LOCK:
                STATE["lap"] = lap
                lap_entry(lap)
                STATE["trail"] = STATE["trail"][-20:]
            event("Lap %d started" % lap)
            # anything never reached on the previous lap counts as missed
            with LOCK:
                for v in lap_entry(prev).values():
                    if v["status"] in ("pending", "scanning"):
                        v["status"] = "missed"
            maybe_finish_lap(prev)
        elif kind == "OBSTACLE" and len(parts) >= 2:
            fl = lambda v: None if v == "nan" else float(v)
            if parts[1] == "BLOCKED":
                near, s = fl(parts[2]), fl(parts[5])
                STATE["blocked"] = True
                where = "%.1f m along the track" % s if s is not None else "position unknown"
                text = ("Path blocked - object %.1f m ahead at %s. The car has stopped and will drive on "
                        "by itself once the path is clear." % (near or 0.0, where))
                event(text, "warn")
                if config.EMAIL_ON_OBSTACLE:
                    body = text + "\n\nTime: %s\nLap: %s" % (time.strftime("%Y-%m-%d %H:%M:%S"), STATE.get("lap"))
                    background(lambda: event("Obstacle email: %s" % notifier.send_email(
                        "[WARNING] Path blocked - car stopped", body)))
            elif parts[1] == "CLEARED":
                secs = fl(parts[2]) or 0.0
                STATE["blocked"] = False
                text = "Path clear after %.0f s - car driving on" % secs
                event(text)
                if config.EMAIL_ON_OBSTACLE:
                    background(lambda: event("Obstacle email: %s" % notifier.send_email(
                        "[INFO] Path clear - car driving again", text + "\n\nTime: %s" % time.strftime("%Y-%m-%d %H:%M:%S"))))
        elif kind == "FINISHED":
            event("Lap %d finished - car stopped at the end of the path" % int(parts[1]))
        elif kind == "ARRIVED":
            cp, lap = int(parts[1]), int(parts[2])
            with LOCK:
                STATE["lap"] = lap
                e = lap_entry(lap)
                if cp in e:
                    e[cp]["status"] = "scanning"
                    e[cp]["t"] = now()
            event("Lap %d: arrived at %s, scanning" % (lap, config.CHECKPOINTS.get(cp, {}).get("name", cp)))
        elif kind == "RESUMED":
            cp, lap, how = int(parts[1]), int(parts[2]), parts[3]
            with LOCK:
                e = lap_entry(lap)
                missed = cp in e and e[cp]["status"] == "scanning"
                if missed:
                    e[cp]["status"] = "missed"
            name = config.CHECKPOINTS.get(cp, {}).get("name", cp)
            if missed:
                event("Lap %d: %s - no scan result before the car moved on (%s)" % (lap, name, how), "warn")
            else:
                event("Lap %d: leaving %s (%s)" % (lap, name, how))
            maybe_finish_lap(lap)
    except (ValueError, IndexError):
        event("Bad telemetry line: %r" % line, "warn")


def udp_loop():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", config.TELEMETRY_UDP_PORT))
    while True:
        data, _ = sock.recvfrom(2048)
        for line in data.decode(errors="ignore").splitlines():
            handle_udp(line.strip())


def handle_scan(msg):
    """A scan result arrived from the bridge: check it, update everything, alert on a fault."""
    cp = int(msg["cp"])
    if cp not in config.CHECKPOINTS:
        raise ValueError("unknown checkpoint %d" % cp)
    with LOCK:
        lap = int(msg.get("lap", STATE["lap"]))
    result = checker.check_scan(config.CHECKPOINTS[cp]["expected"], msg)

    image = None
    if msg.get("image_b64"):
        img_dir = os.path.join(config.DATA_DIR, "images")
        os.makedirs(img_dir, exist_ok=True)
        image = "%s_lap%d_cp%d.jpg" % (RUN_ID, lap, cp)
        with open(os.path.join(img_dir, image), "wb") as f:
            f.write(base64.b64decode(msg["image_b64"]))

    with LOCK:
        e = lap_entry(lap)[cp]
        if e.get("status") in ("ok", "fault"):      # already have this checkpoint's result this lap
            dup = True
        else:
            dup = False
    if dup:
        event("Lap %d: duplicate result for CP%d ignored" % (lap, cp), "warn")
        return {"cp": cp, "lap": lap, "duplicate": True}
    with LOCK:
        e = lap_entry(lap)[cp]
        late = lap in STATE["finalized"]
        e.update({"status": "ok" if result["ok"] else "fault", "result": result, "image": image, "t": now()})
    name = config.CHECKPOINTS[cp]["name"]
    meaning = config.LED_STATES.get(result["actual"], result["actual"])
    if result["ok"]:
        event("Lap %d: %s OK (%s)" % (lap, name, result["actual"]), "ok")
    else:
        event("Lap %d: %s FAULT - %s, %s (expected %s)" % (lap, name, result["actual"], meaning,
                                                          result["expected"]), "fault")
        if config.EMAIL_ON_EACH_FAULT:
            subject, body = notifier.fault_alert_text(cp, lap, result)
            img_path = os.path.join(config.DATA_DIR, "images", image) if image else None
            background(lambda: event("%s alert email: %s" % (name, notifier.send_email(subject, body, img_path))))
    if late:
        event("(lap %d was already reported; this result arrived late)" % lap, "warn")
    else:
        maybe_finish_lap(lap)
    return {"cp": cp, "lap": lap, "ok": result["ok"], "result": result}


# ------------------------------------------------------------------ HTTP
def read_path():
    pts = []
    try:
        with open(config.PATH_FILE) as f:
            for row in f:
                p = row.split(",")
                if len(p) >= 2:
                    pts.append([float(p[0]), float(p[1])])
    except (OSError, ValueError):
        pass
    return pts


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        p = self.path.split("?")[0]
        if p in ("/", "/index.html"):
            with open(os.path.join(HERE, "dashboard.html"), "rb") as f:
                return self._send(200, f.read(), "text/html; charset=utf-8")
        if p == "/api/state":
            with LOCK:
                snap = json.loads(json.dumps(STATE))
            snap["checkpoints"] = {cp: {k: v for k, v in c.items()} for cp, c in config.CHECKPOINTS.items()}
            snap["led_states"] = config.LED_STATES
            snap["server_time"] = now()
            return self._send(200, snap)
        if p == "/api/path":
            return self._send(200, read_path())
        if p.startswith("/img/"):
            name = os.path.basename(p[5:])
            fp = os.path.join(config.DATA_DIR, "images", name)
            if os.path.exists(fp):
                with open(fp, "rb") as f:
                    return self._send(200, f.read(), "image/jpeg")
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        if self.path.split("?")[0] != "/api/scan":
            return self._send(404, {"error": "not found"})
        try:
            n = int(self.headers.get("Content-Length", 0))
            msg = json.loads(self.rfile.read(n).decode())
            return self._send(200, handle_scan(msg))
        except Exception as e:
            event("Bad scan message: %s" % e, "warn")
            return self._send(400, {"error": str(e)})


def main():
    os.makedirs(config.DATA_DIR, exist_ok=True)
    lap_entry(1)
    threading.Thread(target=udp_loop, daemon=True).start()
    event("Mission control started (run %s). Dashboard on port %d, telemetry on UDP %d"
          % (RUN_ID, config.HTTP_PORT, config.TELEMETRY_UDP_PORT))
    if not read_path():
        event("Path file not found: %s (map will be empty)" % config.PATH_FILE, "warn")
    ThreadingHTTPServer(("0.0.0.0", config.HTTP_PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
