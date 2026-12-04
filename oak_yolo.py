import depthai as dai, cv2, json
cfg = json.load(open("board.json"))
nn = cfg["nn_config"]; meta = nn["NN_specific_metadata"]
W, H = map(int, nn["input_size"].split("x"))
labels = cfg["mappings"]["labels"]

p = dai.Pipeline()
cam = p.create(dai.node.ColorCamera)
cam.setPreviewSize(W, H); cam.setInterleaved(False); cam.setFps(15)
det = p.create(dai.node.YoloDetectionNetwork)
det.setBlobPath("board.blob"); det.setConfidenceThreshold(0.5)
det.setNumClasses(meta["classes"]); det.setCoordinateSize(meta["coordinates"])
det.setAnchors(meta["anchors"]); det.setAnchorMasks(meta["anchor_masks"])
det.setIouThreshold(meta["iou_threshold"])
cam.preview.link(det.input)
xo = p.create(dai.node.XLinkOut); xo.setStreamName("rgb"); det.passthrough.link(xo.input)
xd = p.create(dai.node.XLinkOut); xd.setStreamName("det"); det.out.link(xd.input)

with dai.Device(p) as d:
    qr = d.getOutputQueue("rgb", 4, False); qd = d.getOutputQueue("det", 4, False)
    while True:
        f = qr.get().getCvFrame()
        for o in qd.get().detections:
            x1, y1, x2, y2 = int(o.xmin*W), int(o.ymin*H), int(o.xmax*W), int(o.ymax*H)
            cv2.rectangle(f, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(f, f"{labels[o.label]} {o.confidence:.2f}", (x1, y1-5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow("OAK board detection", f)
        if cv2.waitKey(1) == ord("q"): break
