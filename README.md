# Team 11 – GPS Inspection Rover

UCSD Jacobs School of Engineering · MAE/ECE 148 · Fall 2026 · Team 11

<img width="450" height="" alt="t-11 rover" src="https://github.com/user-attachments/assets/248c4057-7c17-43fb-aa49-d949667d2fe2" />

An autonomous car that drives a recorded RTK GPS lap at night, stops at each checkpoint, finds an
LED status board with a pan/tilt camera, reads which LED is lit, and reports faults by email,
on a live dashboard and in an end-of-lap report written by a local LLM.

### LED color meanings

| LED | Meaning | Action in the report |
|---|---|---|
| Red | Faulty | Repair or replace now |
| Off | No power / offline | Check the board's power and wiring |
| Not found | Board not detected | Check the board is in place and visible to the camera |
| Yellow | Degraded, still working | Check soon, still working but degraded |
| Blue | Under maintenance | No action, maintenance in progress |
| Green | OK | No action needed |

**Final run video:** https://youtu.be/gsIc72aBHq0

| Team member | Department |
|---|---|
| Kelvin Kau | Mechanical & Aerospace Engineering |
| Aarush Rai Shankar | Mechanical & Aerospace Engineering |
| Ishani Srinivasan | Electrical & Computer Engineering |
| Jacob Kim | Computer Science & Engineering |

## What We Promised 

- Rotating / tilting camera: 2 DOF: stepper pans 360°, servo tilts, scans at every checkpoint
- Reliable GPS route following: track the route and stop on purpose at each checkpoint
- LED detection using YOLO and OpenCV: Gemini for autolabeling, YOLO boxes the board, OpenCV reads the LEDs, alert
on any anomaly
- Nice to haves: LiDAR obstacle response, Full ROS 2 port, protective shell, broader detection, live dashboard and LLM lap report

## Results (final night run, Dec 9 2026)

- One full RTK lap with stops at all 4 checkpoints (within about 0.5-1 m of each saved point).
- All 4 boards found and read correctly at night: red, yellow, green, blue.
- A fault email with the camera photo for every fault, and an end-of-lap report written by Ollama (llama3.2:3b).
- LiDAR obstacle stop: stopped for an object 0.8 m ahead, waited until clear (17 s), drove on and emailed both events.
- Vision model (YOLOv8n, 1,071 training images, Gemini auto-labels): mAP50 0.995. On the test set it found
  98.5% of boards with 0 false boxes and read 97.7% of LED colours correctly.
- Alerts and reports: email is sent to our test email for any faults or obstacle in the way of the rover. For every fault, a photo is also viewable of what our camera detected
- Mission Control panel that shows all LED detection frames, GPS lap that the rover took on that run, logs, and a lap repport written by Ollama (llama3.2:3b)

## Reports

All presentations from the quarter are in [`docs/reports/`](docs/reports):

1. [Final project proposal](docs/reports/1_Final_Proposal.pdf)
2. [Progress report, Nov 24](docs/reports/2_Progress_Report_2026-11-24.pdf)
3. [Progress report: LED detection, Dec 1](docs/reports/3_Progress_Report_LED_Detection_2026-12-01.pdf)
4. [Final presentation, Dec 10](docs/reports/4_Final_Presentation_2026-12-10.pdf)

## Hardware

| Part | Notes |
|---|---|
| Raspberry Pi 5 | Runs DonkeyCar, the ROS 2 container and mission control |
| OAK-D Lite | On the turret, through a powered USB hub (5 A). YOLO runs on the camera (`board.blob`) |
| RTK GPS (CH340 adapter) | Polaris corrections through `rtk_bridge.py`. 1 Hz |
| LDROBOT D500 (LD19) LiDAR | CP2102 adapter, 230400 baud. Mount offset 285°, returns under 0.40 m ignored |
| Seeed XIAO ESP32-S3 → L298N → NEMA 17 | Turret pan (360°) |
| 5 V servo | Turret tilt |
| VESC | Drive motor |
| 4S LiPo | Anti-spark switch → XT-60 Y-splitter → VESC, plus XT-30 splits to the servo board and three 5 V DC-DC converters (Pi, USB hub, L298N/XIAO) |
| Chassis | Two laser-cut perforated decks and a centre-mast camera turret |

## Settings worth knowing

| Setting | Where | Default | What it does |
|---|---|---|---|
| `MC_EMAIL_APP_PASSWORD` | `~/.bashrc` on the Pi | none | Gmail app password for alerts. Never commit it |
| `MC_OLLAMA_URL` | env / `mission_control/config.py` | `http://192.168.1.50:11434` | Laptop running Ollama for the lap report. Template report if it can't be reached |
| `VISION_EXPOSURE_US`, `VISION_ISO` | `start_mission.sh` | 33000, 1600 | Night camera settings. Daylight works better around 4000 / 100 |
| `VISION_USB2` | `start_mission.sh` | 1 | Runs the camera on USB 2, which stops it drowning out the GPS |
| `LAPS` | `myconfig.py` | 1 | Car stops for good at the end of this lap |
| `OBSTACLE_STOP` and `OBSTACLE_*` | `myconfig.py` | on, 1.2 m ahead, ±0.30 m | LiDAR corridor; must be clear 2 s to drive on, emails after 3 s blocked |

## Known limits and next steps

- 1 Hz GPS makes the path wobble and moves stop points by about 0.5-1 m. Next: 10 Hz GPS fused with the IMU and wheel odometry.
- Lights at night can look like a lit board. A horizon cut-off and a "lit LED only" rule fix it, but they also reject boards placed high or far away. Next: retrain with lights as negative examples, use the OAK-D stereo depth.
- The car stops for obstacles but doesn't steer around them, and isn't cone-specific.
- Blinking LEDs are not detected yet.
- The controller A-button e-stop doesn't work. Add a hardware kill switch.
- Driving still runs in DonkeyCar. The inspection side is ROS 2, joined by a UDP bridge.

## What's where

| Path | Runs on | What it is |
|---|---|---|
| `manage.py`, `myconfig.py`, `config.py`, `gps_predict.py`, `steering_pulse.py`, `donkey_path.csv` | Pi (DonkeyCar env) | DonkeyCar car app + the recorded lap |
| `rtk_bridge.py`, `rtk_bridge_debug.py` | Pi | GPS + Polaris RTK corrections → virtual port `~/gps_rtk` (debug version prints fix/satellites every 10 s) |
| `checkpoint_stop.py`, `obstacle_stop.py`, `lidar_ld19.py` | Pi (DonkeyCar parts) | Stops at checkpoints, works out turret aim, sends `ARRIVED`, waits for `DONE` or the time limit. LiDAR obstacle stop |
| `aim_settings.py` | Pi | Turret offset, camera height, board positions (fill in after the placement lap) |
| `checkpoint_bridge/` | ROS container | ROS package: UDP ↔ ROS topics, forwards results to mission control. Also `fake_vision` for tests |
| `inspector/` | ROS container | ROS package: turret control + scan logic + `vision.py` / `led_reader.py` / YOLO model (`board.blob`) |
| `mission_control/` | Pi | Dashboard (port 5000), alert emails, history, LLM lap report |
| `firmware/turret_nano/` | Seeed XIAO ESP32-S3 (first written for an Arduino Nano) | Stepper (pan) + servo (tilt) firmware |
| `tools/` | laptop / Pi | Simulators and checks: `simulate_lap.py`, `mock_ollama.py`, `turret_sim.py`, `live_view.py`, `camera_test.py`, `lidar_test.py`, `rerun_report.py` |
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

## Acknowledgements

We used Claude to assist with our software and [class documentation](https://ucsd-silberman-classes-and-projects.github.io/Markdown-Instructions/index.html) that helped us set up our Donkeycar, ROS2, and GPS laps. The car software builds on the open-source DonkeyCar project:[DonkeyCar](https://github.com/autorope/donkeycar). Our GPS-lap, checkpoint and obstacle-stop parts plug into it. 

Thank you to Professor Jack Silberman and our TAs Evan and Richard/Will for their guidance and support throughout the quarter.

