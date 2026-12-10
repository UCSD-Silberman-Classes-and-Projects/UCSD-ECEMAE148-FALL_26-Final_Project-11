"""Live camera view in your laptop's browser, with the YOLO boxes drawn on.
Run inside the container (stop the mission first - only one program can use the camera):

  python3 live_view.py                       defaults = outdoor night (33000 us, ISO 1600)
  python3 live_view.py exp=1000 iso=100      try a daylight exposure
  python3 live_view.py conf=0.2              also show weak detections (default 0.3)
  python3 live_view.py usb2                  force USB 2 (USB 3 can drown out the GPS)

Then open  http://ucsdrobocar-148-11.local:8080  on the laptop. Ctrl-C to stop.

Box colours:  green = would count as "board seen" (>= DETECT_CONF, 0.60)
              orange = model sees something, but too weak to count
"""
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import depthai as dai

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "inspector"))   # repo checkout
try:
    from inspector import vision as V                          # installed ROS package
except ImportError:
    import vision as V
try:
    from inspector.settings import DETECT_CONF
except ImportError:
    DETECT_CONF = 0.60

opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
EXP = int(opts.get("exp", V.EXPOSURE_US))
ISO = int(opts.get("iso", V.ISO))
NN_CONF = float(opts.get("conf", 0.3))
PORT = int(opts.get("port", 8080))

latest_jpg = None
lock = threading.Lock()

PAGE = b"""<html><head><title>Team 11 camera</title></head>
<body style="background:#111;color:#ddd;font-family:sans-serif;text-align:center">
<h3>Team 11 live camera</h3><img src="/stream" style="max-width:95vw;max-height:85vh">
</body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(PAGE)
            return
        if self.path != "/stream":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                with lock:
                    jpg = latest_jpg
                if jpg is not None:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                time.sleep(0.07)
        except (BrokenPipeError, ConnectionResetError):
            pass


def build_pipeline():
    _, meta = V._load_model_config(V.MODEL_JSON)
    p = dai.Pipeline()
    cam = p.create(dai.node.ColorCamera)
    cam.setPreviewSize(640, 640)
    cam.setInterleaved(False)
    cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
    cam.setFps(V.FPS)
    if EXP:
        cam.initialControl.setManualExposure(EXP, ISO)
    det = p.create(dai.node.YoloDetectionNetwork)
    det.setBlobPath(V.MODEL_BLOB)
    det.setConfidenceThreshold(NN_CONF)
    det.setNumClasses(meta["classes"])
    det.setCoordinateSize(meta["coordinates"])
    det.setAnchors(meta["anchors"])
    det.setAnchorMasks(meta["anchor_masks"])
    det.setIouThreshold(meta["iou_threshold"])
    det.input.setBlocking(False)
    det.input.setQueueSize(1)
    cam.preview.link(det.input)
    xf = p.create(dai.node.XLinkOut)
    xf.setStreamName("frame")
    det.passthrough.link(xf.input)
    xd = p.create(dai.node.XLinkOut)
    xd.setStreamName("dets")
    det.out.link(xd.input)
    return p


def main():
    global latest_jpg
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print("exposure %d us, ISO %d | showing detections >= %.2f | counts as board >= %.2f"
          % (EXP, ISO, NN_CONF, DETECT_CONF))
    print("open  http://ucsdrobocar-148-11.local:%d  on the laptop   (Ctrl-C to stop)" % PORT)

    reader = V.Vision(start_camera=False)
    usb2 = "usb2" in sys.argv[1:] or (V.USB2 and "usb3" not in sys.argv[1:])
    print("camera USB:", "forced USB 2" if usb2 else "auto (USB 3)")
    with dai.Device(build_pipeline(), usb2Mode=True) if usb2 else dai.Device(build_pipeline()) as dev:
        qf = dev.getOutputQueue("frame", maxSize=1, blocking=False)
        qd = dev.getOutputQueue("dets", maxSize=1, blocking=False)
        n, t0, fps, best = 0, time.time(), 0, 0.0
        while True:
            f = qf.get()
            d = qd.tryGet()
            frame = f.getCvFrame()
            n += 1
            if time.time() - t0 >= 1.0:
                fps, n, t0 = n, 0, time.time()
            dets = d.detections if d is not None else []
            for o in dets:
                box = V.Box(o.xmin * 640, o.ymin * 640, o.xmax * 640, o.ymax * 640, o.confidence)
                good = o.confidence >= DETECT_CONF
                colour = reader.read_colour(frame, box) if good else ""
                c = (0, 220, 0) if good else (0, 140, 255)
                p1 = (int(o.xmin * 640), int(o.ymin * 640))
                p2 = (int(o.xmax * 640), int(o.ymax * 640))
                if good:   # mark each bright spot the colour reader found, with its hue number
                    px, py = box.w * V.CROP_PAD, box.h * V.CROP_PAD
                    ox, oy = int(max(0, box.x1 - px)), int(max(0, box.y1 - py))
                    for led in V.find_leds(reader._crop(frame, box)):
                        lx, ly = ox + led["center"][0], oy + led["center"][1]
                        cv2.circle(frame, (lx, ly), 12, (255, 255, 255), 2)
                        cv2.putText(frame, "%s h%d" % (led["color"], led["hue"]), (lx + 14, ly + 5),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                cv2.rectangle(frame, p1, p2, c, 2)
                cv2.putText(frame, "%.2f %s" % (o.confidence, colour), (p1[0], max(p1[1] - 6, 14)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
            top = max((o.confidence for o in dets), default=0.0)
            best = max(best * 0.98, top)   # slowly decaying "recent best"
            cv2.putText(frame, "%d fps | exp %d iso %d | best %.2f" % (fps, EXP, ISO, best), (8, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                with lock:
                    latest_jpg = jpg.tobytes()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("stopped")
