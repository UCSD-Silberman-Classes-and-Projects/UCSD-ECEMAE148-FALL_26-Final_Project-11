"""GPS aiming settings for the camera turret. Lives next to checkpoint_stop.py in ~/gpscar.

checkpoint_stop.py uses these to work out where the turret should point at each checkpoint
(pan, tilt) and how far away the board is, and sends that with ARRIVED.
If a board's numbers are None, that checkpoint sends a plain ARRIVED and the turret searches.

All distances in METRES. "forward" = along the car's direction, + = ahead.
"left" = sideways, + = left of the car, - = right.
"""

# ---------------------------------------------------------------- the car (measure once)
TURRET_FORWARD_M = 0.26     # turret pan axis relative to the GPS antenna. CONFIRM: ahead (+) or behind (-)?
TURRET_LEFT_M = 0.0         # turret pan axis sideways from the antenna (0 = in line)
CAMERA_HEIGHT_M = 0.229     # camera centreline above the ground (9 in)

# ---------------------------------------------------------------- the boards (placement lap)
# For each checkpoint, with the car stopped there on the placement lap:
#   car_x, car_y : where the car came to rest - copy rest_x, rest_y from checkpoint_log.csv
#                  (leave None to use the checkpoint's spot on the recorded path instead; less exact)
#   forward, left: tape measure from the GPS ANTENNA to the board's LEDs
#   led_height   : LEDs above the ground (2 in now; change if the boards get raised)
# Dec 9 night: boards placed ~2 m to the car's RIGHT at each stop (left = -2.0), level with the antenna.
# Without these the turret starts straight ahead and locks onto street lights / windows first.
BOARDS = {
    1: {"car_x": None, "car_y": None, "forward": 0.0, "left": -2.0, "led_height": 0.051},
    2: {"car_x": None, "car_y": None, "forward": 0.0, "left": -2.0, "led_height": 0.051},
    3: {"car_x": None, "car_y": None, "forward": 0.0, "left": -2.0, "led_height": 0.051},
    4: {"car_x": None, "car_y": None, "forward": 0.0, "left": -2.0, "led_height": 0.051},
}
