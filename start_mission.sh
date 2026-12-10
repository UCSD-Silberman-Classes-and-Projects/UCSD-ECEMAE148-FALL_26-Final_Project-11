#!/bin/bash
# Team 11: start everything for a run in one tmux session, one window per program.
#
#   bash start_mission.sh            start with fake vision (no turret, every board "seen")
#   bash start_mission.sh turret     start with the real turret + vision (inspector_node)
#   bash start_mission.sh stop       stop everything
#   tmux attach -t team11            get back in after closing the terminal / ssh dropping
#
# Inside tmux:  Ctrl-b then 0..4 = switch window,  Ctrl-b d = leave it running in the background.
# A program that crashes leaves its window open at a shell: press Up then Enter to restart it.

# ---------------------------------------------------------------- settings
ENV_PY=${ENV_PY:-$HOME/env/bin/python}            # DonkeyCar's Python
ENV_ACTIVATE=${ENV_ACTIVATE:-$HOME/env/bin/activate}
GPSCAR=${GPSCAR:-$HOME/gpscar}                    # DonkeyCar car folder (manage.py, rtk_bridge)
MISSION=${MISSION:-$GPSCAR/mission_control}       # mission_control.py folder (inside the repo)
CONTAINER=${CONTAINER:-robocar_team11}            # ROS docker container
WS=${WS:-/home/projects/ros2_ws}                  # ROS workspace inside the container
RTK_SCRIPT=${RTK_SCRIPT:-rtk_bridge_debug.py}     # debug version prints fix/satellites every 10 s
GPS_PORT=${GPS_PORT:-$HOME/gps_rtk}               # virtual port rtk_bridge creates for DonkeyCar
SESSION=team11
# ----------------------------------------------------------------

MODE=${1:-fake}

if [ "$MODE" = "stop" ]; then
    tmux kill-session -t $SESSION 2>/dev/null && echo "Stopped." || echo "Nothing running."
    # the ROS nodes run inside docker exec; make sure they're gone too
    docker exec $CONTAINER pkill -f "bridge_node|fake_vision|inspector_node" 2>/dev/null
    exit 0
fi
if [ "$MODE" != "fake" ] && [ "$MODE" != "turret" ]; then
    echo "Usage: bash start_mission.sh [fake|turret|stop]"; exit 1
fi

# ---------------------------------------------------------------- checks before starting anything
fail=0
need() { [ -e "$1" ] || { echo "MISSING: $1  ($2)"; fail=1; }; }
command -v tmux >/dev/null || { echo "MISSING: tmux  (sudo apt install tmux)"; fail=1; }
need "$ENV_PY" "DonkeyCar Python env"
need "$GPSCAR/manage.py" "DonkeyCar car folder"
need "$GPSCAR/$RTK_SCRIPT" "RTK bridge"
need "$GPSCAR/checkpoint_stop.py" "checkpoint part"
need "$MISSION/mission_control.py" "mission control"
docker inspect $CONTAINER >/dev/null 2>&1 || { echo "MISSING: docker container $CONTAINER"; fail=1; }
[ $fail = 1 ] && { echo "Fix the above, then run again."; exit 1; }

if tmux has-session -t $SESSION 2>/dev/null; then
    echo "Already running. Attach with:  tmux attach -t $SESSION   (or stop it: bash start_mission.sh stop)"
    exit 1
fi
if [ -z "$MC_EMAIL_APP_PASSWORD" ]; then
    echo "Note: MC_EMAIL_APP_PASSWORD isn't set in this shell, so emails won't send (dashboard still works)."
fi

# start the container if it's stopped
[ "$(docker inspect -f '{{.State.Running}}' $CONTAINER)" = "true" ] || { echo "Starting container $CONTAINER..."; docker start $CONTAINER >/dev/null; }

ROS="source /opt/ros/*/setup.bash && source $WS/install/setup.bash"
in_ros() { echo "docker exec -it $CONTAINER bash -c '$ROS && $1'"; }
win() {   # win <number> <name> <command>: open a window and type the command into its shell
    if [ "$1" = 0 ]; then tmux new-session -d -s $SESSION -n "$2"; else tmux new-window -t $SESSION:$1 -n "$2"; fi
    tmux send-keys -t $SESSION:$1 "$3" Enter
}

# ---------------------------------------------------------------- start, in dependency order
echo "Starting session '$SESSION' (vision: $MODE)..."

# 0: RTK first - DonkeyCar reads GPS from the port it creates
rm -f "$GPS_PORT"
win 0 rtk "cd $GPSCAR && $ENV_PY -u $RTK_SCRIPT"
echo -n "Waiting for the RTK bridge to create $GPS_PORT "
for i in $(seq 1 30); do [ -e "$GPS_PORT" ] && break; echo -n "."; sleep 0.5; done
[ -e "$GPS_PORT" ] && echo " ok" || echo " not there after 15 s - check window 0 (rtk)"

# 1: mission control (dashboard + emails + report), before anything sends it results
win 1 mission "cd $MISSION && $ENV_PY -u mission_control.py"

# 2: bridge (UDP <-> ROS) and 3: vision, inside the container
win 2 bridge "$(in_ros 'ros2 run checkpoint_bridge bridge_node')"
if [ "$MODE" = "turret" ]; then
    # find the XIAO by name: the VESC is also a ttyACM device, so ttyACM0 might be the VESC
    XIAO=$(ls /dev/serial/by-id/*Espressif* 2>/dev/null | head -1)
    TURRET_PORT=$( [ -n "$XIAO" ] && readlink -f "$XIAO" )
    if [ -z "$TURRET_PORT" ]; then echo "WARNING: XIAO (turret) not found in /dev/serial/by-id - is it plugged in?"
    else echo "Turret XIAO is $TURRET_PORT"; fi
    echo "Camera exposure ${VISION_EXPOSURE_US:-33000} us, ISO ${VISION_ISO:-1600}  (outdoor night default. Daylight: export VISION_EXPOSURE_US=4000 VISION_ISO=100. Indoors: 10000 / 400)"
    echo "Camera USB: $([ "${VISION_USB2:-1}" = 1 ] && echo 'USB 2 (less GPS interference)' || echo 'USB 3  (GPS may lose satellites)')"
    win 3 vision "docker exec -it -e TURRET_PORT=$TURRET_PORT -e VISION_EXPOSURE_US=${VISION_EXPOSURE_US:-33000} -e VISION_ISO=${VISION_ISO:-1600} -e VISION_USB2=${VISION_USB2:-1} $CONTAINER bash -c '$ROS && ros2 run inspector inspector_node'"
else
    win 3 vision "$(in_ros 'ros2 run checkpoint_bridge fake_vision')"
fi
sleep 3   # let the bridge bind its UDP port before the car can arrive anywhere

# 4: DonkeyCar last (hides the noisy position spam)
win 4 donkey "source $ENV_ACTIVATE && cd $GPSCAR && python -u manage.py drive 2>&1 | grep -a --line-buffered -v -E 'pos/x|UTM easting|failed decoding'"

# keep a crashed program's last output on screen
tmux set-option -t $SESSION remain-on-exit on >/dev/null

PI_IP=$(hostname -I 2>/dev/null | awk '{print $1}')
cat << EOF

All 5 windows started:  0 rtk   1 mission   2 bridge   3 vision ($MODE)   4 donkey
Dashboard:  http://${PI_IP:-<pi-ip>}:5000
Before driving: window 0 should show fix 4 (RTK fixed) or 5 (float).
Ctrl-b then a number switches window. Ctrl-b d leaves it running. Stop: bash start_mission.sh stop
EOF
sleep 2
tmux select-window -t $SESSION:0
[ -t 0 ] && tmux attach -t $SESSION
