#!/bin/bash
# Team 11: finish installing after `git pull`. Run from the repo folder on the Pi:
#
#     bash install_from_repo.sh            ROS packages into the container + build, settings check
#     bash install_from_repo.sh --no-ros   skip the Docker part
#
# If this repo IS ~/gpscar (the usual setup), `git pull` already put the car files and
# mission_control/ where they run, so the only thing to copy is the two ROS packages,
# which have to live inside the Docker container.
# If the repo is cloned somewhere else, the car files and mission_control are copied to
# ~/gpscar too, and anything overwritten is backed up to ~/team11_backup/<date_time>/.

# ---------------------------------------------------------------- settings (same as start_mission.sh)
GPSCAR=${GPSCAR:-$HOME/gpscar}
CONTAINER=${CONTAINER:-robocar_team11}
WS=${WS:-/home/projects/ros2_ws}
WAIT_S=120                                    # checkpoint time limit written into myconfig.py
# ----------------------------------------------------------------

REPO=$(cd "$(dirname "$0")" && pwd)
BACKUP=$HOME/team11_backup/$(date +%Y%m%d_%H%M%S)
[ -f "$REPO/checkpoint_stop.py" ] && [ -d "$REPO/inspector" ] || { echo "Run this from the repo folder."; exit 1; }

# ---------------------------------------------------------------- 1. car + mission control
if [ "$(cd "$GPSCAR" 2>/dev/null && pwd)" = "$REPO" ]; then
    echo "Repo is $GPSCAR: car files and mission_control/ are already in place."
else
    echo "Repo is not $GPSCAR - copying car files and mission_control/ there."
    mkdir -p "$GPSCAR/mission_control"
    for f in checkpoint_stop.py aim_settings.py rtk_bridge.py rtk_bridge_debug.py gps_predict.py \
             apply_gps_patch.sh start_mission.sh mission_control/*.py mission_control/dashboard.html; do
        [ -f "$REPO/$f" ] || continue
        if [ -f "$GPSCAR/$f" ] && ! cmp -s "$REPO/$f" "$GPSCAR/$f"; then
            mkdir -p "$BACKUP/$(dirname $f)"; cp "$GPSCAR/$f" "$BACKUP/$f"
        fi
        cmp -s "$REPO/$f" "$GPSCAR/$f" 2>/dev/null || { cp "$REPO/$f" "$GPSCAR/$f"; echo "  updated $f"; }
    done
fi
chmod +x "$GPSCAR"/*.sh 2>/dev/null

# checkpoint time limit
MYCFG="$GPSCAR/myconfig.py"
if grep -q "^CHECKPOINT_WAIT_S" "$MYCFG" 2>/dev/null; then
    grep -q "^CHECKPOINT_WAIT_S = $WAIT_S\b" "$MYCFG" || {
        sed -i "s/^CHECKPOINT_WAIT_S = .*/CHECKPOINT_WAIT_S = $WAIT_S/" "$MYCFG"
        echo "Set CHECKPOINT_WAIT_S = $WAIT_S in myconfig.py"; }
else
    echo "NOTE: myconfig.py has no CHECKPOINT_WAIT_S - the checkpoint part may not be set up in manage.py/myconfig.py"
fi

# ---------------------------------------------------------------- 2. ROS packages into the container
if [ "$1" = "--no-ros" ]; then
    echo "Skipping ROS (--no-ros)."
elif ! docker inspect $CONTAINER >/dev/null 2>&1; then
    echo "Container $CONTAINER not found - ROS part skipped (is CONTAINER right?)"
else
    echo "ROS packages -> $CONTAINER:$WS/src"
    [ "$(docker inspect -f '{{.State.Running}}' $CONTAINER)" = "true" ] || docker start $CONTAINER >/dev/null
    docker exec $CONTAINER bash -c "mkdir -p $WS/src && rm -rf $WS/src/checkpoint_bridge $WS/src/inspector"
    find "$REPO/inspector" "$REPO/checkpoint_bridge" -name __pycache__ -prune -exec rm -rf {} +
    docker cp "$REPO/checkpoint_bridge" $CONTAINER:$WS/src/ && docker cp "$REPO/inspector" $CONTAINER:$WS/src/
    echo "  building (takes ~30 s)..."
    LOG=$(mktemp)
    if docker exec $CONTAINER bash -c "source /opt/ros/*/setup.bash && cd $WS && colcon build --packages-select checkpoint_bridge inspector" > $LOG 2>&1; then
        echo "  build OK"
    else
        echo "  BUILD FAILED - last lines:"; tail -15 $LOG
    fi
    rm -f $LOG
    for mod in serial depthai cv2; do
        docker exec $CONTAINER python3 -c "import $mod" 2>/dev/null \
            || echo "  NOTE: python module '$mod' missing in the container (the inspector needs it)"
    done
    # vision.py uses the depthai v2 API (v3 renamed YoloDetectionNetwork)
    docker exec $CONTAINER python3 -c "import depthai,sys; sys.exit(depthai.__version__[0] != '2')" 2>/dev/null \
        || echo "  NOTE: container needs depthai v2:  docker exec $CONTAINER python3 -m pip install depthai==2.30.0.0 --break-system-packages"
fi

# ---------------------------------------------------------------- reminders
echo
[ -d "$BACKUP" ] && echo "Old versions saved in $BACKUP"
grep -q "TEAM11 GPS PATCH" "$(~/env/bin/python -c 'import donkeycar.parts.gps as g; print(g.__file__)' 2>/dev/null | tail -1)" 2>/dev/null \
    || echo "Reminder: DonkeyCar gps.py isn't patched yet:  bash $GPSCAR/apply_gps_patch.sh"
[ -n "$MC_EMAIL_APP_PASSWORD" ] || echo "Reminder: email password not set (export MC_EMAIL_APP_PASSWORD=... in ~/.bashrc)"
echo "Start everything with:  bash $GPSCAR/start_mission.sh"
