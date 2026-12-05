# Team 11 – GPS inspection rover

The car drives a recorded RTK GPS lap and stops at 4 checkpoints. At each stop a pan/tilt
turret with an OAK-D Lite aims at the board, YOLO finds it, OpenCV reads the one lit LED,
and mission control compares it with the expected colour, emails alerts, shows a live
dashboard, and gets an end-of-lap report written by Ollama.

## What's where

| Path | Runs on | What it is |
|---|---|---|
| `manage.py`, `myconfig.py`, `config.py`, `gps_predict.py`, `steering_pulse.py`, `donkey_path.csv` | Pi (DonkeyCar env) | DonkeyCar car app + the recorded lap |
| `rtk_bridge.py`, `rtk_bridge_debug.py` | Pi | GPS + Polaris RTK corrections → virtual port `~/gps_rtk` (debug version prints fix/satellites every 10 s) |
| `checkpoint_stop.py` | Pi (DonkeyCar part) | Stops at checkpoints, works out turret aim, sends `ARRIVED`, waits for `DONE` or the time limit |
| `aim_settings.py` | Pi | Turret offset, camera height, board positions (fill in after the placement lap) |
| `checkpoint_bridge/` | ROS container | ROS package: UDP ↔ ROS topics, forwards results to mission control. Also `fake_vision` for tests |
| `inspector/` | ROS container | ROS package: turret control + scan logic + Ishani's `vision.py` / `led_reader.py` / YOLO model (`board.blob`) |
| `mission_control/` | Pi | Dashboard (port 5000), alert emails, history, LLM lap report |
| `firmware/turret_nano/` | Arduino Nano | Stepper (pan) + servo (tilt) firmware |
| `tools/` | laptop / Pi | Simulators: `simulate_lap.py`, `mock_ollama.py`, `turret_sim.py` |
| `apply_gps_patch.sh` | Pi, once | Stops DonkeyCar's `gps.py` crashing on a garbled NMEA line |
| `install_from_repo.sh` | Pi, after `git pull` | Copies + builds the ROS packages in the container, sets the checkpoint time limit |
| `start_mission.sh` | Pi | Starts everything in one tmux session |
| `oak_yolo.py`, `train.py`, `calibrate.py`, `test_report.py`, `*.pt` | laptop | Model training / experiments (not used in a run) |

How the pieces talk: DonkeyCar → UDP 5600 `ARRIVED cp lap pan= tilt= dist=` → bridge → `/checkpoint/arrived`
→ inspector → `/checkpoint/scan_result` → bridge → UDP 5601 `DONE cp` (car leaves) + HTTP POST to
mission control. DonkeyCar also sends position/lap telemetry to mission control on UDP 5602.

## Updating the Pi

```
cd ~/gpscar
git pull
bash install_from_repo.sh
```
First time only: `bash apply_gps_patch.sh`, and add `export MC_EMAIL_APP_PASSWORD=<app password>`
to `~/.bashrc` (never put the password in a file in this repo).

## A run

```
bash start_mission.sh            # fake vision: tests stops, dashboard, emails, report
bash start_mission.sh turret     # real turret + camera
bash start_mission.sh stop
```
Windows: 0 rtk · 1 mission · 2 bridge · 3 vision · 4 donkey. `Ctrl-b <number>` switches,
`Ctrl-b d` leaves it running, `tmux attach -t team11` gets back in.
Wait for fix 4 (RTK fixed) or 5 (float) in window 0 before driving.
**Before powering the car: turn the turret by hand to point straight ahead.** `HOME` takes its
current direction as straight ahead (it no longer drives into the hard stop).
Dashboard: `http://<pi-ip>:5000`.

## Checks without the car

```
cd mission_control && python3 test_email.py preview     # what each alert email looks like
cd mission_control && python3 test_email.py             # send one real test email
python3 tools/simulate_lap.py --path tools/sample_path.csv --laps 2   # with mission_control.py running
python3 inspector/inspector/vision.py                   # live camera test (OAK plugged in)
```
