"""All the numbers for the turret and the search, in one place. Tune here, not in the code.

Angles: pan 0 = straight ahead along the car, + = left. Tilt 0 = level, + = up.
"TBD" = waiting on the team / to be measured on the real turret.
"""

# ---------------------------------------------------------------- Nano connection
# The VESC is ALSO a /dev/ttyACM* device, so ttyACM0 may be the VESC, not the XIAO.
# start_mission.sh finds the XIAO by its by-id name and passes the real port in TURRET_PORT.
import os
SERIAL_PORT = os.environ.get("TURRET_PORT", "/dev/ttyACM0")
SERIAL_BAUD = 115200
HOME_TIMEOUT_S = 60                 # homing turns slowly up to ~380 deg
MOVE_TIMEOUT_S = 10                 # longest a single move may take before we call it a failure

# ---------------------------------------------------------------- turret limits (same as the Nano's)
PAN_MIN_DEG, PAN_MAX_DEG = -175.0, 175.0
TILT_MIN_DEG, TILT_MAX_DEG = -15.0, 70.0     # measured on the turret (same as the firmware)

# ---------------------------------------------------------------- timing
SETTLE_S = 1.0                      # wait after every move before taking a picture (no blur)
TIME_BUDGET_S = 90.0                # give up on a checkpoint after this; car's limit is 120 s

# ---------------------------------------------------------------- camera (OAK-D Lite colour camera)
CAMERA_HFOV_DEG = 42.0              # field of view of the 640x640 PREVIEW (centre square crop of 1080p), not the full sensor (69)
CAMERA_VFOV_DEG = 42.0              # square preview -> same as horizontal. Only used for centring nudges.

# ---------------------------------------------------------------- where to look first
# Used only when the ARRIVED message has no GPS aiming (pan/tilt). (pan, tilt) per checkpoint.
DEFAULT_AIM = {1: (0.0, 0.0), 2: (0.0, 0.0), 3: (0.0, 0.0), 4: (0.0, 0.0)}   # TBD

# Near search: offsets (pan, tilt) tried around the aim point, in this order.
NEAR_SEARCH = [(15, 0), (-15, 0), (30, 0), (-30, 0), (0, 12), (15, 12), (-15, 12), (0, -12)]

# Full sweep: every SWEEP_PAN_STEP degrees across the whole pan range, at each of these tilts.
SWEEP_PAN_STEP = 30.0
SWEEP_TILTS = [0.0, 20.0, -10.0]     # TBD: depends on board heights

# ---------------------------------------------------------------- detection + centring
DETECT_CONF = 0.60                  # YOLO confidence to count as "board seen". Indoors: real board 0.53-0.70, background lights 0.50-0.56. Recheck outdoors.
CENTRE_TOLERANCE = 0.15             # "centred enough": box centre within 15% of the image centre
EDGE_MARGIN_PX = 4                  # box closer than this to an image edge = board may be cut off
FILL_FRACTION = 0.80                # box this big (of the image) = board fills the view, counts as centred
MAX_CENTRE_NUDGES = 3               # after this many corrections, read anyway (flag partial_view)
MIN_CORRECTION_DEG = 2.0            # smaller corrections aren't worth it (stepper moves in 1.8 deg)

# ---------------------------------------------------------------- reading
READ_FRAMES = 5                     # frames to read the colour from; majority vote decides
READ_FRAME_GAP_S = 0.15

# ---------------------------------------------------------------- photos
PHOTO_DIR = "/tmp/inspector"        # photos saved here; the bridge sends them to mission control
