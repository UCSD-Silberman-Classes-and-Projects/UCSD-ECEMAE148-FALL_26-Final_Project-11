"""Camera + YOLO + colour reading (chunk 9).

The scan logic (scanner.py) only ever uses these five things:

    vision.image_size              -> (width, height) of a frame, in pixels
    vision.grab()                  -> the latest camera frame (BGR numpy array)
    vision.detect(frame)           -> Box around the board, or None if no board
    vision.read_colour(frame, box) -> "green" / "yellow" / "red" / "blue" / "none" / "multiple"
    vision.save_photo(frame, box, path)

How it works:
  - The OAK-D Lite runs the team's YOLOv8n board model (board.blob) on its own chip,
    so the Pi's CPU is not used for detection.
  - Each frame comes from the OAK together with the boxes the model found in it.
  - read_colour() crops the board and uses Senx's led_reader.py (HSV: brightness finds
    the lit LED, hue names its colour).
  - Exposure is fixed (~10,000 us, as Senx tuned it): with auto exposure, unlit LEDs
    get misread as lit.
"""
import json
import os

import cv2

try:                                    # inside the ROS package
    from .led_reader import find_leds, DEFAULT_V_MIN, DEFAULT_S_MIN
except ImportError:                     # run as a plain script / from a test
    from led_reader import find_leds, DEFAULT_V_MIN, DEFAULT_S_MIN

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ settings
MODEL_BLOB = os.environ.get("VISION_BLOB", os.path.join(HERE, "board.blob"))
MODEL_JSON = os.environ.get("VISION_JSON", os.path.join(HERE, "board.json"))
CONF_THRESHOLD = 0.5        # the scanner applies its own DETECT_CONF on top of this
EXPOSURE_US = int(os.environ.get("VISION_EXPOSURE_US", "33000"))   # outdoors at night (the final): 33000. Indoors 10000, daylight 4000. 0 = auto
ISO = int(os.environ.get("VISION_ISO", "1600"))                    # outdoors at night: 1600. Indoors 400, daylight 100
FPS = 15
CROP_PAD = 0.05             # grow the YOLO box by 5% each side before reading LEDs
MULTIPLE_RATIO = 0.5        # 2nd colour at least this big (vs the biggest) -> "multiple"
GRAB_TIMEOUT_S = 2.0
USB2 = os.environ.get("VISION_USB2", "1") == "1"   # USB 2 by default: USB 3 drowned out the GPS (6-8 sats instead of 16+)


class Box:
    """A YOLO detection: corners in pixels (x right, y down) and confidence 0..1."""

    def __init__(self, x1, y1, x2, y2, conf):
        self.x1, self.y1, self.x2, self.y2, self.conf = x1, y1, x2, y2, conf

    @property
    def cx(self):
        return (self.x1 + self.x2) / 2.0

    @property
    def cy(self):
        return (self.y1 + self.y2) / 2.0

    @property
    def w(self):
        return self.x2 - self.x1

    @property
    def h(self):
        return self.y2 - self.y1

    def __repr__(self):
        return "Box(%.0f,%.0f,%.0f,%.0f conf=%.2f)" % (self.x1, self.y1, self.x2, self.y2, self.conf)


def _load_model_config(path):
    with open(path) as f:
        cfg = json.load(f)
    nn = cfg["nn_config"]
    w, h = (int(v) for v in nn["input_size"].split("x"))
    return (w, h), nn["NN_specific_metadata"]


class Vision:
    """OAK-D Lite + the team's board model + OpenCV LED reading."""

    def __init__(self, start_camera=True):
        self.image_size, self._meta = _load_model_config(MODEL_JSON)   # (640, 640)
        self._device = None
        self._q_frames = None
        self._q_dets = None
        self._last_frame = None
        self._last_dets = []
        if start_camera:
            self._start()

    # ------------------------------------------------------------------ camera
    def _start(self):
        import depthai as dai                       # only needed when the real camera runs

        w, h = self.image_size
        p = dai.Pipeline()

        cam = p.create(dai.node.ColorCamera)
        cam.setPreviewSize(w, h)                    # what the model was trained on
        cam.setInterleaved(False)
        cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        cam.setFps(FPS)
        if EXPOSURE_US:
            cam.initialControl.setManualExposure(EXPOSURE_US, ISO)

        det = p.create(dai.node.YoloDetectionNetwork)
        det.setBlobPath(MODEL_BLOB)
        det.setConfidenceThreshold(CONF_THRESHOLD)
        det.setNumClasses(self._meta["classes"])
        det.setCoordinateSize(self._meta["coordinates"])
        det.setAnchors(self._meta["anchors"])
        det.setAnchorMasks(self._meta["anchor_masks"])
        det.setIouThreshold(self._meta["iou_threshold"])
        det.input.setBlocking(False)
        det.input.setQueueSize(1)
        cam.preview.link(det.input)

        xo_img = p.create(dai.node.XLinkOut)
        xo_img.setStreamName("frame")
        det.passthrough.link(xo_img.input)          # the exact frame the model looked at
        xo_det = p.create(dai.node.XLinkOut)
        xo_det.setStreamName("dets")
        det.out.link(xo_det.input)

        self._device = dai.Device(p, usb2Mode=True) if USB2 else dai.Device(p)
        self._q_frames = self._device.getOutputQueue("frame", maxSize=1, blocking=False)
        self._q_dets = self._device.getOutputQueue("dets", maxSize=1, blocking=False)

    def grab(self):
        """Latest frame from the OAK. Also keeps the boxes the model found in it, for detect()."""
        import time
        if self._device is None:
            raise RuntimeError("camera not started")
        end = time.time() + GRAB_TIMEOUT_S
        img_msg = det_msg = None
        while time.time() < end and (img_msg is None or det_msg is None):
            img_msg = self._q_frames.tryGet() or img_msg
            det_msg = self._q_dets.tryGet() or det_msg
            time.sleep(0.005)
        if img_msg is None:
            raise RuntimeError("no frame from the OAK-D within %.1f s" % GRAB_TIMEOUT_S)
        frame = img_msg.getCvFrame()
        self._last_frame = frame
        self._last_dets = list(det_msg.detections) if det_msg is not None else []
        return frame

    # ------------------------------------------------------------------ detect
    def detect(self, frame):
        """Best board box in this frame (pixels), or None. Uses the OAK's detections."""
        if frame is not self._last_frame or not self._last_dets:
            return None
        w, h = self.image_size
        d = max(self._last_dets, key=lambda o: o.confidence)
        return Box(max(0.0, d.xmin) * w, max(0.0, d.ymin) * h,
                   min(1.0, d.xmax) * w, min(1.0, d.ymax) * h, float(d.confidence))

    def detect_all(self, frame):
        """Every board box the model found in this frame (pixels), highest confidence first."""
        if frame is not self._last_frame or not self._last_dets:
            return []
        w, h = self.image_size
        return [Box(max(0.0, d.xmin) * w, max(0.0, d.ymin) * h,
                    min(1.0, d.xmax) * w, min(1.0, d.ymax) * h, float(d.confidence))
                for d in sorted(self._last_dets, key=lambda o: -o.confidence)]

    # ------------------------------------------------------------------ colour
    def _crop(self, frame, box):
        fh, fw = frame.shape[:2]
        px, py = box.w * CROP_PAD, box.h * CROP_PAD
        x1, y1 = int(max(0, box.x1 - px)), int(max(0, box.y1 - py))
        x2, y2 = int(min(fw, box.x2 + px)), int(min(fh, box.y2 + py))
        return frame[y1:y2, x1:x2]

    def read_colour(self, frame, box, v_min=DEFAULT_V_MIN, s_min=DEFAULT_S_MIN):
        """Colour of the one lit LED on the board.
        "none" = nothing lit, "multiple" = two different colours lit (unclear reading)."""
        if frame is None or box is None:
            return "none"
        leds = [d for d in find_leds(self._crop(frame, box), v_min, s_min) if d["color"] != "unknown"]
        if not leds:
            return "none"
        area = {}
        for d in leds:                              # total lit area per colour
            area[d["color"]] = area.get(d["color"], 0.0) + d["area"]
        ranked = sorted(area.items(), key=lambda kv: -kv[1])
        if len(ranked) > 1 and ranked[1][1] >= MULTIPLE_RATIO * ranked[0][1]:
            return "multiple"
        return ranked[0][0]

    # ------------------------------------------------------------------ photo
    def save_photo(self, frame, box, path):
        """Save the frame with the board box and the colour drawn on it."""
        img = frame.copy()
        if box is not None:
            colour = self.read_colour(frame, box)
            p1, p2 = (int(box.x1), int(box.y1)), (int(box.x2), int(box.y2))
            cv2.rectangle(img, p1, p2, (0, 255, 0), 2)
            cv2.putText(img, "board %.2f | %s" % (box.conf, colour), (p1[0], max(15, p1[1] - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        if not cv2.imwrite(path, img):
            raise IOError("could not write %s" % path)
        return path

    def close(self):
        if self._device is not None:
            self._device.close()
            self._device = None


if __name__ == "__main__":
    # Quick live test with the OAK plugged in: python3 vision.py   (press q to quit)
    v = Vision()
    try:
        while True:
            f = v.grab()
            b = v.detect(f)
            show = f.copy()
            if b:
                c = v.read_colour(f, b)
                cv2.rectangle(show, (int(b.x1), int(b.y1)), (int(b.x2), int(b.y2)), (0, 255, 0), 2)
                cv2.putText(show, "board %.2f | %s" % (b.conf, c), (int(b.x1), max(15, int(b.y1) - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.imshow("vision test", show)
            if cv2.waitKey(1) == ord("q"):
                break
    finally:
        v.close()
