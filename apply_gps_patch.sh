#!/bin/bash
# Team 11: patch DonkeyCar's gps.py so one garbled NMEA line can't crash the GPS part.
# Run on the Pi, inside the DonkeyCar Python environment:
#     bash apply_gps_patch.sh          apply (safe to run twice)
#     bash apply_gps_patch.sh undo     put the original file back
set -e

GPS=$(python -c "import donkeycar.parts.gps as g; print(g.__file__)" 2>/dev/null | tail -1)   # tail: skip the DonkeyCar banner
[ -f "$GPS" ] || { echo "Could not find DonkeyCar gps.py - activate the DonkeyCar env first: source ~/env/bin/activate"; exit 1; }
BACKUP="$GPS.orig"
echo "DonkeyCar gps.py: $GPS"

if [ "$1" = "undo" ]; then
    if [ -f "$BACKUP" ]; then cp "$BACKUP" "$GPS"; echo "Restored the original."; else echo "No backup found, nothing to undo."; fi
    exit 0
fi

if grep -q "TEAM11 GPS PATCH" "$GPS"; then
    echo "Already patched. Nothing to do."
    exit 0
fi

cp "$GPS" "$BACKUP"
cat >> "$GPS" << 'PATCH'

# --- TEAM11 GPS PATCH ---------------------------------------------------------
# One garbled NMEA line (cut short, two lines glued together, bad checksum
# characters) used to raise an error here and crash the GPS part mid-lap.
# This wraps the parser so a bad line is skipped instead, like any other
# line it can't use. Good lines are parsed exactly as before.
_team11_parse_unsafe = parseGpsPosition

def parseGpsPosition(line, debug=False):
    try:
        return _team11_parse_unsafe(line, debug)
    except (IndexError, ValueError, TypeError) as e:
        logger.info("Skipping bad NMEA line %r (%s)" % (line, e))
        return None
# --- END TEAM11 GPS PATCH -----------------------------------------------------
PATCH

# quick check: the patched file still imports, and a broken line no longer crashes
python - << 'CHECK'
from donkeycar.parts.gps import parseGpsPosition
good = "$GPRMC,003918.00,A,3806.92281,N,12235.64362,W,0.090,,060322,,,D*67"
assert parseGpsPosition(good) is not None, "good line no longer parses!"
for bad in ("$G", good[:30], good[:-2] + "ZZ", "$GNRMC*4E"):
    assert parseGpsPosition(bad) is None
print("Check passed: good line parses, broken lines are skipped.")
CHECK
echo "Patched. Backup of the original: $BACKUP"
