"""Drive pretend laps through mission control, no car and no ROS needed.

Plays three roles at once:
  - the car: the real CheckpointStop part, fed positions along the recorded path
             (sends POS / ARRIVED / RESUMED / LAP to mission control exactly like DonkeyCar would)
  - the ROS bridge + vision: on ARRIVED, waits a pretend scan time, POSTs a made-up result
             (with a drawn breadboard photo) to mission control, then sends DONE to the car

Run mission control first, then:
    python3 simulate_lap.py --path ~/gpscar/donkey_path.csv --laps 2
Faults: CP2 shows red every lap, plus random faults (--fault-rate).
"""
import argparse
import base64
import io
import json
import math
import os
import random
import socket
import sys
import threading
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))   # checkpoint_stop.py lives at the repo root
from checkpoint_stop import CheckpointStop  # noqa: E402

COLOURS = {"green": (40, 200, 120), "red": (230, 60, 60), "yellow": (240, 190, 40),
           "blue": (60, 130, 230)}


LED_ORDER = ["green", "yellow", "red", "blue"]   # placeholder layout of the 4 LEDs on a board


def fake_photo(cp, lit):
    """Draw a breadboard with 4 LEDs, only the `lit` colour switched on."""
    try:
        from PIL import Image, ImageDraw, ImageFilter
    except ImportError:
        return None
    img = Image.new("RGB", (480, 360), (52, 58, 54))
    d = ImageDraw.Draw(img)
    d.rectangle([80, 110, 400, 260], fill=(236, 232, 220), outline=(180, 176, 165), width=3)
    for i in range(0, 320, 12):
        for j in range(0, 150, 12):
            d.point((86 + i, 116 + j), fill=(170, 166, 155))
    for k, colour in enumerate(LED_ORDER):
        cx, cy = 140 + k * 67, 185
        c = COLOURS[colour]
        if colour == lit:
            glow = Image.new("RGB", img.size, (0, 0, 0))
            ImageDraw.Draw(glow).ellipse([cx - 34, cy - 34, cx + 34, cy + 34], fill=c)
            img = Image.blend(img, Image.composite(glow, img, glow.convert("L")).filter(ImageFilter.GaussianBlur(14)), 0.5)
            d = ImageDraw.Draw(img)
            d.ellipse([cx - 12, cy - 12, cx + 12, cy + 12], fill=c, outline=(30, 30, 30))
        else:
            dim = tuple(int(v * 0.35 + 60) for v in c)
            d.ellipse([cx - 12, cy - 12, cx + 12, cy + 12], fill=dim, outline=(30, 30, 30))
    d.text((12, 12), "CP%d  (simulated)" % cp, fill=(230, 230, 230))
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=80)
    return base64.b64encode(buf.getvalue()).decode()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--path", default=os.path.expanduser("~/gpscar/donkey_path.csv"))
    ap.add_argument("--checkpoints", default="11.0,28.4,54.7,72.9")
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--speed", type=float, default=3.0, help="m/s (real car ~1)")
    ap.add_argument("--scan", type=float, default=2.0, help="pretend scan seconds")
    ap.add_argument("--wait", type=float, default=8.0, help="car's max wait at a checkpoint")
    ap.add_argument("--fault-rate", type=float, default=0.15)
    ap.add_argument("--skip-cp", type=int, default=0, help="never answer this CP (tests timeouts)")
    ap.add_argument("--mc", default="http://127.0.0.1:5000/api/scan")
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    random.seed(a.seed)

    cps = [float(v) for v in a.checkpoints.split(",")]
    car = CheckpointStop(a.path, cps, wait_s=a.wait, send_port=5600, listen_port=5601,
                         log_file=os.devnull)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)       # pretend bridge hears ARRIVED
    rx.bind(("127.0.0.1", 5600))
    rx.settimeout(0.01)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def scan(cp, lap):
        time.sleep(a.scan)
        if cp == 2:
            colour = "red"                                  # CP2 always faulty, to show patterns
        elif random.random() < a.fault_rate:
            colour = random.choice(["yellow", "red", "blue"])
        else:
            colour = "green"
        msg = {"cp": cp, "lap": lap, "found": True, "color": colour}
        img = fake_photo(cp, colour)
        if img:
            msg["image_b64"] = img
        tx.sendto(("DONE %d" % cp).encode(), ("127.0.0.1", 5601))
        try:
            req = urllib.request.Request(a.mc, data=json.dumps(msg).encode(),
                                         headers={"Content-Type": "application/json"})
            urllib.request.urlopen(req, timeout=5).read()
        except Exception as e:
            print("POST failed:", e)

    P, S = car.pts, car.s
    L = S[-1]

    def at(d):
        i = max(j for j in range(len(S) - 1) if S[j] <= d)
        f = (d - S[i]) / (S[i + 1] - S[i])
        x = P[i][0] + f * (P[i + 1][0] - P[i][0])
        y = P[i][1] + f * (P[i + 1][1] - P[i][1])
        dx, dy = P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1]
        n = math.hypot(dx, dy)
        off = 0.25 * math.sin(d / 3)
        return x - dy / n * off, y + dx / n * off

    dt, d, lap = 0.05, 0.0, 1
    scanned = set()
    print("Simulating %d lap(s) of %.1f m at %.1f m/s" % (a.laps, L, a.speed))
    while True:
        if d >= L - 0.01:
            if lap >= a.laps:
                break
            for xx in (P[-1][0] + 0.2, P[-1][0] + 0.4):     # roll past the end onto the start
                car.run(xx, P[-1][1], 0.12)
                time.sleep(dt)
            d, lap = 2.0, lap + 1
        x, y = at(min(d, L - 0.001))
        th, s, st = car.run(x, y, 0.12)
        if th and th > 0:
            d += a.speed * dt
        try:
            data, _ = rx.recvfrom(256)
            p = data.decode().split()
            key = (int(p[1]), int(p[2])) if p[0] == "ARRIVED" else None
            if key and key[0] != a.skip_cp and key not in scanned:   # the car repeats ARRIVED every 1 s; scan once
                scanned.add(key)
                threading.Thread(target=scan, args=(int(p[1]), int(p[2])), daemon=True).start()
        except socket.timeout:
            pass
        time.sleep(dt)
    print("Done.")


if __name__ == "__main__":
    main()
