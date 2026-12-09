"""
LED reader shared by live_test.py, eval_pipeline.py and (later) the ROS2 led_reader node.

Given a crop of the board (from YOLO's box), find the lit LED and name its color.
Only one LED is lit at a time on the checkpoint board, so the answer is one of:
    "red", "yellow", "green", "blue", or "off"
"""
import cv2
import numpy as np

# OpenCV hue runs 0-179. eval_pipeline.py prints the real hue of each color
# from your frames - use that to adjust these (yellow often shows up orange).
HUE_RANGES = {
    "red":    [(0, 9), (165, 179)],
    "yellow": [(10, 35)],
    "green":  [(40, 85)],
    "blue":   [(88, 135)],
}
COLORS = list(HUE_RANGES) + ["off"]

DEFAULT_V_MIN = 200   # how bright a pixel must be to count as a lit LED
DEFAULT_S_MIN = 140    # how colorful the glow ring must be to read a hue
MIN_AREA = 6          # ignore bright specks smaller than this (pixels)


def circular_median_hue(hues):
    """Median hue that understands the wrap-around (179 is next to 0).
    Red LEDs give hues on BOTH ends (e.g. 2 and 176). A plain median of those can land
    in the middle (~90) and red gets read as blue. So: find the average direction on the
    hue circle, measure every pixel relative to it (-90..+90), take the median of that."""
    h = np.asarray(hues, dtype=np.float64)
    ang = h * (2 * np.pi / 180.0)
    ref = (np.degrees(np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())) / 2.0) % 180.0
    rel = (h - ref + 90.0) % 180.0 - 90.0
    return int(round(ref + np.median(rel))) % 180


def classify_hue(h):
    for name, ranges in HUE_RANGES.items():
        if any(lo <= h <= hi for lo, hi in ranges):
            return name
    return "unknown"


def find_leds(crop, v_min=DEFAULT_V_MIN, s_min=DEFAULT_S_MIN, min_area=MIN_AREA):
    """Return a list of dicts {color, hue, area, center} for each bright spot in the crop."""
    if crop is None or crop.size == 0:
        return []
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    H, S, V = cv2.split(hsv)

    # Brightness decides ON/OFF (tinted LEDs look colored even when off)
    bright = (V >= v_min).astype(np.uint8) * 255
    contours, _ = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    sat_ok = (S >= s_min).astype(np.uint8) * 255
    k = max(5, (min(crop.shape[:2]) // 15) | 1)       # ring size scales with the crop
    kernel = np.ones((k, k), np.uint8)

    found = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        mask = np.zeros_like(V)
        cv2.drawContours(mask, [c], -1, 255, -1)
        # A lit LED's center is often blown out to white, so read the color
        # from the colored glow around the bright spot (spot + ring).
        glow = cv2.bitwise_and(cv2.dilate(mask, kernel), sat_ok)
        if not np.any(glow):
            continue
        hue = circular_median_hue(H[glow > 0])
        x, y, w, h = cv2.boundingRect(c)
        found.append({"color": classify_hue(hue), "hue": hue, "area": float(area),
                      "center": (x + w // 2, y + h // 2)})
    return found


def board_color(crop, v_min=DEFAULT_V_MIN, s_min=DEFAULT_S_MIN):
    """One answer for the whole board: the biggest lit LED with a known color, else 'off'."""
    leds = [d for d in find_leds(crop, v_min, s_min) if d["color"] != "unknown"]
    if not leds:
        return "off", None
    best = max(leds, key=lambda d: d["area"])
    return best["color"], best
