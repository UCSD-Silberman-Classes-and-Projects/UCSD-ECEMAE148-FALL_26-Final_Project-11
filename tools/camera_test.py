"""OAK-D test, run inside the container. Narrows down camera crashes.

  python3 camera_test.py cam          camera only, no neural network
  python3 camera_test.py nn           camera + YOLO board model (same as vision.py)
  python3 camera_test.py nn usb2      same, but force USB 2 (less power, often fixes crashes on a Pi)
  python3 camera_test.py nn exp=1000 iso=100    try a different exposure (us) / ISO; saves a photo
                                                to /tmp/cam_exp1000_iso100.jpg (copy out with docker cp)

Prints one line per second for 30 s: frames/s, board detection, LED colour.
  cam crashes          -> power / cable / USB problem
  cam ok, nn crashes   -> power under load (try usb2) or the model file
  nn usb2 ok           -> run the car with USB 2 (VISION_USB2=1)
"""
import os
import sys
import time

import depthai as dai

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "inspector"))   # repo checkout
try:
    from inspector import vision as V                          # installed ROS package
except ImportError:
    import vision as V

mode = sys.argv[1] if len(sys.argv) > 1 else "cam"
usb2 = "usb2" in sys.argv[2:]
opts = dict(a.split("=", 1) for a in sys.argv[2:] if "=" in a)
EXP = int(opts.get("exp", V.EXPOSURE_US))
ISO = int(opts.get("iso", V.ISO))
PHOTO = "/tmp/cam_exp%d_iso%d.jpg" % (EXP, ISO)
print("depthai", dai.__version__, "| mode", mode, "| usb2" if usb2 else "| usb auto", "| exposure %d us, ISO %d" % (EXP, ISO))

p = dai.Pipeline()
cam = p.create(dai.node.ColorCamera)
cam.setPreviewSize(640, 640)
cam.setInterleaved(False)
cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
cam.setFps(V.FPS)
if EXP:
    cam.initialControl.setManualExposure(EXP, ISO)

xo = p.create(dai.node.XLinkOut)
xo.setStreamName("frame")
if mode == "nn":
    _, meta = V._load_model_config(V.MODEL_JSON)
    det = p.create(dai.node.YoloDetectionNetwork)
    det.setBlobPath(V.MODEL_BLOB)
    det.setConfidenceThreshold(V.CONF_THRESHOLD)
    det.setNumClasses(meta["classes"])
    det.setCoordinateSize(meta["coordinates"])
    det.setAnchors(meta["anchors"])
    det.setAnchorMasks(meta["anchor_masks"])
    det.setIouThreshold(meta["iou_threshold"])
    det.input.setBlocking(False)
    det.input.setQueueSize(1)
    cam.preview.link(det.input)
    det.passthrough.link(xo.input)
    xd = p.create(dai.node.XLinkOut)
    xd.setStreamName("dets")
    det.out.link(xd.input)
else:
    cam.preview.link(xo.input)

dev = dai.Device(p, usb2Mode=True) if usb2 else dai.Device(p)
print("connected | USB speed:", dev.getUsbSpeed().name)
qf = dev.getOutputQueue("frame", maxSize=1, blocking=False)
qd = dev.getOutputQueue("dets", maxSize=1, blocking=False) if mode == "nn" else None

end = time.time() + 30
n, t0, last = 0, time.time(), "no board"
best, best_frame, any_frame = 0.0, None, None
try:
    while time.time() < end:
        f = qf.tryGet()
        if f is not None:
            n += 1
            any_frame = f
            if qd is not None:
                d = qd.tryGet()
                if d is not None:
                    if d.detections:
                        b = max(d.detections, key=lambda o: o.confidence)
                        frame = f.getCvFrame()
                        box = V.Box(b.xmin * 640, b.ymin * 640, b.xmax * 640, b.ymax * 640, b.confidence)
                        colour = V.Vision(start_camera=False).read_colour(frame, box)
                        last = "board %.2f %s" % (b.confidence, colour)
                        if b.confidence > best:
                            best, best_frame = b.confidence, V.Vision(start_camera=False)
                            best_frame.save_photo(frame, box, PHOTO)
                    else:
                        last = "no board"
        if time.time() - t0 >= 1.0:
            t = dev.getChipTemperature().average
            print("%2d fps | chip %.0f C | %s" % (n, t, last if mode == "nn" else "camera only"))
            n, t0 = 0, time.time()
        time.sleep(0.005)
    print("PASSED - 30 s with no crash")
    if best_frame is None and any_frame is not None:
        import cv2
        cv2.imwrite(PHOTO, any_frame.getCvFrame())
    if best_frame is not None or any_frame is not None:
        print("photo saved: %s%s" % (PHOTO, "  (best board %.2f)" % best if best else "  (no board seen)"))
finally:
    dev.close()
