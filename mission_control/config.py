"""Mission control settings. Edit this file, nothing else, for day-to-day changes."""
import os

HOME = os.path.expanduser("~")

# ---------------------------------------------------------------- track
# The recorded lap (same file DonkeyCar follows). Used to draw the dashboard map.
PATH_FILE = os.environ.get("MC_PATH_FILE", os.path.join(HOME, "gpscar", "donkey_path.csv"))

# Each board has 4 LEDs and at most ONE is lit; its colour is the board's status.
# LED_STATES: every word the vision node may report, and what it means (confirmed by the team).
LED_STATES = {
    "green":     "OK",
    "yellow":    "degraded but still working",
    "red":       "faulty",
    "blue":      "being fixed / maintenance scheduled",
    "none":      "all LEDs off - no power or offline",
    "not_found": "no board - failed to detect, or not there",
    "multiple":  "more than one LED lit - unclear reading",   # safety net, not one of the team's 6
}

# Checkpoints: id -> where it is and the colour that means "OK" there.
# "s" is meters along the path (must match CHECKPOINTS_S in myconfig.py).
# Anything other than "expected" counts as a fault (including none / multiple / not_found).
CHECKPOINTS = {
    1: {"name": "CP1", "s": 11.0, "x": 10.23, "y": -3.47,   "expected": "green"},
    2: {"name": "CP2", "s": 28.4, "x": 10.27, "y": -20.20,  "expected": "green"},
    3: {"name": "CP3", "s": 54.7, "x": -12.29, "y": -21.41, "expected": "green"},
    4: {"name": "CP4", "s": 72.9, "x": -11.36, "y": -5.09,  "expected": "green"},
}

# ---------------------------------------------------------------- network
# Everything runs on the Pi; the Docker container uses host networking.
TELEMETRY_UDP_PORT = 5602   # DonkeyCar (checkpoint_stop.py) -> mission control
HTTP_PORT = 5000            # dashboard + /api/scan (ROS bridge node posts results here)

# ---------------------------------------------------------------- storage
DATA_DIR = os.environ.get("MC_DATA_DIR", os.path.join(HOME, "mission_data"))  # logs, images, reports, outbox
HISTORY_FILE = os.path.join(DATA_DIR, "history.jsonl")

# ---------------------------------------------------------------- email
EMAIL_ENABLED = False       # False = write emails to DATA_DIR/outbox instead of sending
EMAIL_FROM = "your.robot.account@gmail.com"
EMAIL_TO = ["you@ucsd.edu"]
EMAIL_APP_PASSWORD = os.environ.get("MC_EMAIL_APP_PASSWORD", "")  # set in the shell, not here
SMTP_HOST = "smtp.gmail.com"
SMTP_PORT = 587
EMAIL_ON_EACH_FAULT = True  # instant email when a checkpoint has a fault
EMAIL_LAP_REPORT = True     # LLM-written report after each lap

# ---------------------------------------------------------------- LLM (Ollama)
# Ollama runs on a teammate's laptop on the same hotspot. Use its IP address.
OLLAMA_URL = os.environ.get("MC_OLLAMA_URL", "http://192.168.1.50:11434")   # change to the laptop's IP
OLLAMA_MODEL = "llama3.2:3b"
OLLAMA_TIMEOUT_S = 60
HISTORY_LAPS_FOR_PATTERNS = 5   # how many past laps the LLM sees when ranking faults

# What the team should DO for each detected state. Plain code picks the action; the LLM only
# copies it into the report, so it can't give the wrong advice (e.g. "repair" for a blue board).
LED_ACTIONS = {
    "green":     "No action needed",
    "yellow":    "Check soon - still working but degraded",
    "red":       "Repair or replace now",
    "blue":      "No action - maintenance already in progress",
    "none":      "Check the board's power and wiring",
    "not_found": "Check the board is in place and visible to the camera",
    "multiple":  "Re-scan or check by hand - reading unclear",
}
ACTION_INTERMITTENT = "Watch - faulty before, OK now"
