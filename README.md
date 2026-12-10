# MentorPi Backend: AI "Car Buddy" (Pearl the Hound)

Onboard software for a **Hiwonder MentorPi** robot car (Raspberry Pi 5, ROS 2 Humble, Python/rclpy)
that **finds and follows a person you describe in plain English**, such as "person in a green shirt",
using AI models that run **on the robot itself**, with no cloud.

**Author:** Peter M. Connolly (ISU-ITSA) · **Status (2026-12-04):** follow-me driving works on the
real robot. It also runs in simulation (stub mode) on any laptop. 118 automated tests pass.

> **Safety rule:** the planner decides what to try. It never decides whether it is safe. The safety
> floor stops the chassis directly, and the planner cannot turn it off. (The one exception is the
> `MENTORPI_NO_SAFETY=1` switch, which you set yourself; see [Modes](#modes-environment-variables).)

---

## Contents

- [What it does](#what-it-does)
- [Architecture (five layers)](#architecture-five-layers)
- [Modes (environment variables)](#modes-environment-variables)
- [Quick start on the robot (follow-me)](#quick-start-on-the-robot-follow-me)
- [Setup on the robot](#setup-on-the-robot)
- [Run it on a laptop (simulation and tests)](#run-it-on-a-laptop-simulation-and-tests)
- [Driving modes](#driving-modes)
- [The planner](#the-planner)
- [The action layer](#the-action-layer)
- [Safety floor](#safety-floor)
- [Models and model servers](#models-and-model-servers)
- [HTTP API](#http-api)
- [Threads and logs](#threads-and-logs)
- [Robot settings in `config.py`](#robot-settings-in-configpy)
- [Hardware facts learned the hard way](#hardware-facts-learned-the-hard-way)
- [Folder layout](#folder-layout)
- [Tests](#tests)
- [History](#history)
- [Known issues and next steps](#known-issues-and-next-steps)

---

## What it does

1. On a laptop dashboard you type a target description and click **SET TARGET**.
2. A small **vision-language model** (LFM2.5-VL-450M) checks camera frames and answers: *is the
   target visible, and where?*
3. A **planner** decides what to do next: search, approach, hold, hide or scan.
4. An **action layer** turns that into short, slow, timed moves. The car stops to look between
   moves, because each look takes the vision model about 5 seconds on the Pi.
5. A **safety floor** (the lidar collision stop) sits under everything. It can be switched off;
   see [Modes](#modes-environment-variables).

No map is needed. The car works in an unfamiliar room. The only human inputs are **set target**,
**follow / hide**, and **recall / stop**.

## Architecture (five layers)

```
                        ┌──────────────────────────────┐
  dashboard (laptop) ──►│ Layer 5  bridge/http_server  │ Flask, CORS, MJPEG (port 8000)
                        └──────────────┬───────────────┘
                                       │ reads SharedState + GoalRegistry
┌──────────────────┐    ┌──────────────▼───────────────┐    ┌───────────────────┐
│ Layer 1 vision   │───►│ Layer 2 planner/loop         │───►│ Layer 3 actions   │
│ VLM + tracker    │    │ rules | ft model | llm model │    │ manager/executors │
└────────┬─────────┘    └──────────────────────────────┘    │ + reactive.py     │
         │                                                  └─────────┬─────────┘
         │                                                            │ motion
         │              ┌─────────────────────────────────────────────▼───────┐
         └─────────────►│ robot/interface.py  ←  ros2_robot.py | stub_robot.py │
                        └──────────────────────────┬──────────────────────────┘
                        ┌──────────────────────────▼──────────────────────────┐
                        │ Layer 4 safety/safety_floor.py  (beneath everything) │
                        └─────────────────────────────────────────────────────┘
```

| Layer | Folder | What it does |
|---|---|---|
| 1. Vision | `mentorpi/vision/` | Sends the newest camera frame to the vision model (llama.cpp, port 8082): "is the target in this picture?" Answer: match, confidence, box. A cheap tracker follows the box between checks. Any error means "no match". |
| 2. Planner | `mentorpi/planner/` | Every ~2 s, looks at a short summary of the robot's state and picks the next action. See [The planner](#the-planner). Any failure means "hold still". |
| 3. Actions | `mentorpi/actions/` | Runs each goal through a lifecycle (pending, executing, succeeded, aborted...). Handles priorities, time limits, resource locks and live feedback. `reactive.py` holds the no-map moves. |
| 4. Safety floor | `mentorpi/safety/` | Lidar obstacle stop and lidar-silence stop (plus a geofence in map mode). Not a goal; cannot be cancelled or outranked. |
| 5. HTTP bridge | `mentorpi/bridge/` | The Flask server the dashboard talks to (port 8000). |
| Robot | `mentorpi/robot/` | `RobotInterface` is the only way any layer touches hardware: `ros2_robot.py` (real) or `stub_robot.py` (simulation). |

## Modes (environment variables)

Everything is chosen when you start `run.py`. `config.py` never needs changing for these.

| Variable | Values | Effect |
|---|---|---|
| `MENTORPI_STUB` | `1` (default) / `0` | `1` = full simulation on a laptop; `0` = the real robot |
| `MENTORPI_NAV_MODE` | `reactive` / `nav2` | `reactive` = no-map driving (default on the robot); `nav2` = map-based, needs a SLAM map and zones (default in stub mode) |
| `MENTORPI_PLANNER` | `rules` (default) / `ft` / `llm` | `rules` = deterministic RulePlanner; `ft` = fine-tuned LFM2.5-230M; `llm` = the original LFM2.5-230M with prompts |
| `MENTORPI_TURN_ONLY` | `0` (default) / `1` | `1` = the car **only turns on the spot** to keep facing you and never drives (safe demo) |
| `MENTORPI_NO_SAFETY` | `0` (default) / `1` | `1` = **no safety stops** and no lidar checks. "Arrived" comes from the camera instead: it stops when your box fills about 25% of the picture's width, about 1.4 m away. |

`MENTORPI_NO_SAFETY=1` is how follow-me currently runs on the robot. **With it on, only RECALL /
STOP, a stop command or the power switch will stop the car.** The motors keep doing their last
command until told otherwise.

**Other settings** (rarely changed):

| Variable | Default | Meaning |
|---|---|---|
| `MENTORPI_STUB_REAL_MODELS` | `0` | `1` = simulated robot, but real vision and planner model servers |
| `MENTORPI_HTTP_PORT` | `8000` | Dashboard port |
| `MENTORPI_VLM_URL` | `http://127.0.0.1:8082/v1/chat/completions` | Vision model server |
| `MENTORPI_PLANNER_URL` | `http://127.0.0.1:8081/v1/chat/completions` | Planner model server (`ft` and `llm`) |
| `MENTORPI_LOG_LEVEL` | `INFO` | Log detail |
| `MENTORPI_DEBUG` | `1` | `0` turns off the debug endpoints (do this on a shared network) |

## Quick start on the robot (follow-me)

Full version with explanations: [`docs/follow_me_quick_start.md`](docs/follow_me_quick_start.md).
First-time setup is in [Setup on the robot](#setup-on-the-robot).

```bash
# Pi terminal (NOT Docker)
hostname -I                                            # put this IP in dashboard/mentorpi_monitor.html (replace <PI_IP>)
cd ~/mentorpi_backend && VLM_MMPROJ=$HOME/models/mmproj-LFM2.5-VL-450m-Q8_0.gguf nohup bash scripts/start_models.sh > /tmp/models.log 2>&1 &
docker exec -it MentorPi bash

# inside Docker
export LIDAR_TYPE=LD19 MACHINE_TYPE=MentorPi_Mecanum need_compile=False DEPTH_CAMERA_TYPE=ascamera FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/shared/mentorpi_backend/scripts/fastdds_udp.xml && source /opt/ros/humble/setup.bash && source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && cd /home/ubuntu/shared/mentorpi_backend
pkill -f odom_publisher; pkill -f ros_robot_controller; sleep 3       # restart the motor programs every time
ros2 launch controller odom_publisher.launch.py > /tmp/odom.log 2>&1 &
MENTORPI_NO_SAFETY=1 MENTORPI_STUB=0 python3 run.py > /tmp/backend.log 2>&1 &
grep -E "backend.ready|safety.DISABLED|Traceback" /tmp/backend.log

# laptop: open dashboard/mentorpi_monitor.html -> LIVE -> SET TARGET, stand about 3 m in front
```

**Stop:** RECALL / STOP on the dashboard. If the wheels keep going:
```bash
pkill -f "ros2 topic pub"
ros2 topic pub -r 10 -t 20 /controller/cmd_vel geometry_msgs/msg/Twist "{}"
```
Otherwise use the power switch.

**Turn-only demo** (the car watches you and never drives): add `MENTORPI_TURN_ONLY=1`. See
[`docs/turn_only_demo_manual.md`](docs/turn_only_demo_manual.md).

**Fine-tuned planner:** put `plannerft-230m-short-Q8_0.gguf` in `~/models`, add
`PLANNER_GGUF=$HOME/models/plannerft-230m-short-Q8_0.gguf` in front of `start_models.sh`, and
`MENTORPI_PLANNER=ft` in front of `run.py`. See
[`docs/changes/2026-12-03_fine_tuned_planner.md`](docs/changes/2026-12-03_fine_tuned_planner.md).

## Setup on the robot

### Where the code lives

ROS 2 runs inside a Docker container called `MentorPi` (it starts by itself at boot, with host
networking). The code must sit in the folder the container shares with the Pi. There is **one
copy**, reachable under three names:

| From | Path |
|---|---|
| Pi terminal / File Manager | `/home/pi/docker/tmp/mentorpi_backend` |
| Pi shortcut (symlink to the same folder) | `~/mentorpi_backend` |
| Inside Docker | `/home/ubuntu/shared/mentorpi_backend` |

The folder must be named `mentorpi_backend` (all commands use that name). A `git clone` of this
repo makes a folder named after the repo, so rename it or copy its contents in.

### Getting the code onto the Pi

The robot has been updated by USB flash drive: copy the code onto the drive, **eject it properly**
(pulling it out once damaged a model file), copy it to the Pi, then:

```bash
cp -r <unzipped folder>/* ~/docker/tmp/mentorpi_backend/
```

This overwrites the code and keeps the `logs` folder. **Never overwrite `mentorpi/config.py`
wholesale** once the robot's hardware values are in it; add new settings by hand.

### One-time installs

- **Python 3.10 or newer** inside the container.
- **Inside Docker:** `pip install flask requests pytest pyserial`. `pyserial` is needed by the motor
  board driver. Don't pip-install OpenCV if `import cv2` already works (ROS provides it, and a second
  copy can break Hiwonder's software).
- **On the Pi (not Docker):** build llama.cpp (`scripts/start_models.sh` has the build lines) and put
  the model files in `~/models` (see [Models](#models-and-model-servers)).
- **Camera fix:** `scripts/fastdds_udp.xml` must be used via `FASTRTPS_DEFAULT_PROFILES_FILE` (the
  quick start does this).
- **Dashboard:** in `dashboard/mentorpi_monitor.html`, replace `<PI_IP>` (2 places) with the Pi's
  address from `hostname -I`. Ignore `172.17.0.1`; that's Docker's internal address.

### Before you start (each session)

- After a boot, Hiwonder's software starts its own motor and lidar programs. **Never run two copies.**
  The quick start restarts the motor programs once; check that `/controller/cmd_vel` shows
  `Subscription count: 1`.
- If there is no lidar scan, Hiwonder's lidar program may be stuck: `pkill -f ldlidar_stl_ros2_node`,
  then start one lidar launch.
- Keep the area within 30 cm in front of the lidar clear, including cables. Anything there triggers a
  safety stop, which also blocks turning (unless `MENTORPI_NO_SAFETY=1`).
- The Pi's WiFi address can change. Check `hostname -I` and update the dashboard.
- Start things with `nohup` (as in the quick start) so a dropped connection does not kill them.
- Charge the battery fully; see [Hardware facts](#hardware-facts-learned-the-hard-way).

## Run it on a laptop (simulation and tests)

```bash
pip install -r requirements.txt
python3 -m pytest -q                 # 118 passed
MENTORPI_STUB=1 python3 run.py       # simulated robot on http://localhost:8000
```

Then open `dashboard/mentorpi_monitor.html` with `<PI_IP>` set to `localhost` and click **LIVE**,
or use curl from another shell:

```bash
curl -s localhost:8000/api/state | python3 -m json.tool
curl -s -X POST -H 'Content-Type: application/json' -d '{"target":"person in a red jacket"}' localhost:8000/api/target
curl -s -X POST localhost:8000/api/recall
```

The simulated world makes a fake target appear, the robot goes to it, and random "obstacles"
trigger safety stops so the failure paths get exercised. Stub mode uses map mode (`nav2`) by
default; add `MENTORPI_NAV_MODE=reactive` to simulate no-map driving.

## Driving modes

| Mode | When to use it | How it works |
|---|---|---|
| `reactive` | Unfamiliar room, no map (default on the robot) | Short, slow, timed moves, stopping to look between moves. Zones and the geofence are not used. |
| `nav2` | A mapped room with SLAM and Nav2 | Goals go to Nav2's `NavigateToPose`. Uses zones, a geofence and concealment points from the map. |

### No-map (reactive) moves

Settings are in `config.py` (`REACTIVE_*`) and at the top of `mentorpi/actions/reactive.py`.

- **Explore:** turn 35° at a time and look after each turn. After a full circle with no sighting,
  creep forward 0.5 m if there is room (at most 2 m per target, so it stays near its start).
- **Approach:** turn toward the target's bearing, drive a short step (0.4 m), stop, look again.
  Arrives when the lidar range toward the target is within the standoff distance, or, with
  `MENTORPI_NO_SAFETY=1`, when the target's box fills about 25% of the picture's width.
- **Hide:** turn away from the target and back off up to 0.8 m.
- **Lane-only clearance check (2026-12-04):** forward moves only need the **lane** the car drives
  through to be clear (0.20 m either side of its centre line), not the whole 60° wedge. Before this,
  hallway walls inside the wedge made the car think it had arrived, so it never drove. The safety
  floor's hard stop is unchanged.
- Speeds are slow: 0.4 rad/s turning, 0.12 m/s forward.

### Turn-only mode

`MENTORPI_TURN_ONLY=1` (reactive mode, mecanum chassis only). The car never drives forward. It
spins in place to keep facing the person while the person walks around it.

- **Approach becomes "watch".** It turns toward the target and never "arrives".
- It trusts only the vision model's answers, not the tracker (the tracker was wrong right after the
  car turned).
- **Aim ahead.** It estimates how fast the person is circling and turns to where they will be at the
  next look (only above 1.5°/s, at most 30° ahead).
- **If it loses the person:** it looks once more, then turns 45° at a time in the direction they were
  moving, up to 8 turns (a full circle), then gives up (`target_lost`).
- Each look waits up to 25 s for an answer from the vision model.
- Explore only turns. Hide only turns away. Any forward move is refused. An ackermann chassis is
  refused with a clear message.

**What to expect:** at about 5 s per vision check, the person should walk a few small steps, then
pause (about 10 s). If the car loses the person, they should stand still and it will find them.

## The planner

The planner picks the next action every ~2 s. It reads a short state summary (target, what the
vision model sees, last sighting age, battery, behavior mode, active goals, last 5 goal results)
and returns up to two tool calls with priorities.

All planners share one interface (`decide(context)` and `healthy()`), so switching is one setting.
Every planner's output goes through the same validator and the same safety floor.

### Planner backends

Set `PLANNER_BACKEND` in `config.py`, or `MENTORPI_PLANNER=<name>` for one run.

| Backend | What it is | Status |
|---|---|---|
| `rules` | Fixed decision rules in code (below). Answers in about 0 ms. No model server needed. | **Default.** Follow-me runs on it. |
| `ft` | Fine-tuned LFM2.5-230M (`plannerft-230m-short-Q8_0.gguf`), trained to copy the rules. Short prompt, label `ft-short` in the logs. | Added 2026-12-03. Its server showed "down" on the robot on 12-04 (not yet diagnosed). |
| `llm` | The original LFM2.5-230M with the prompts in `prompts.py` (default version `v2b`). | Kept for comparison; unreliable (see below). |

### The rules (`rules` backend)

First match wins:

1. Battery below 20%: hide (priority 70).
2. Target seen, behavior is HIDE: hide (priority 60), or hold if already hidden.
3. Target seen, behavior is FOLLOW: approach to 1.5 m (priority 60), or hold if it just arrived.
4. Target seen less than 20 s ago: scan toward its last bearing (priority 40).
5. A goal is already running: do nothing new.
6. Zones left to search: explore for 180 s (priority 20).
7. Otherwise: hold for 10 s (priority 10).

### The model-based planners (`ft` and `llm`)

- Both call the llama.cpp server on port 8081 at `/v1/chat/completions`, with temperature 0, at most
  160 tokens, at most 2 calls per cycle, and a 15 s timeout (`PLANNER_TIMEOUT_S`).
- **`llm` constrained output:** `PLANNER_CONSTRAIN_MODE = "json_schema"` forces the answer into
  `{"tool_calls":[{"name","arguments","priority"}]}` with legal tool names and arguments. Other modes:
  `"gbnf"` (`planner/grammar.gbnf`) and `"native"` (needs `--jinja`).
- Every call is checked a second time against the action rules in `goal.py`.
- On a timeout, a dead server or an unreadable answer, `decide()` returns `ok=False` and the loop
  submits `hold_position` (3 s, priority 10).
- Each decision is logged (`planner.decision`) with the prompt version, calls, dropped calls and
  latency.

**Fine-tuned model:** LFM2.5-230M, full fine-tune on 4000 examples labelled by the RulePlanner,
quantized to Q8_0. SHA-256 `82b625b27cc7023475c46bf750228d9306d1a0f44f1bde8605008b022e09ba68`.

**Lessons from testing the untrained 230M model:** it always produced valid JSON but picked the
wrong action (prompt versions v1, v1b and v2 each failed the basic "searching, target not seen"
case), and it took up to 9 s per call. That is why the RulePlanner is the default. Use the
RulePlanner as the answer key when you score any model: it can label as many test states as you
need.

### What the planner can ask for

| Action | Parameters | Uses | Moves the car? |
|---|---|---|---|
| `navigate_to_zone` | `zone_id` | chassis | yes (`nav2` mode only) |
| `explore_until_found` | `ttl_seconds` (10–900) | chassis | yes (turns only in turn-only mode) |
| `approach_target` | `standoff_meters` (0.5–5.0), needs a recent sighting | chassis | yes (watch only in turn-only mode) |
| `reposition_for_concealment` | none | chassis | yes |
| `hold_position` | `seconds` (1–120, default 5) | chassis | no |
| `scan_with_camera` | `pan_deg`, optional `tilt_deg` | pan-tilt | no (the pan-tilt servo is not wired up yet, so this does nothing) |

Planner priorities are 0–79. Recall uses 95. The safety floor has no priority because it is not a
goal.

## The action layer

A goal is `(action, params, priority, ttl, evidence_ts)`.

1. `submit()` checks it and rejects it with a reason if it is not allowed.
2. If the resources it needs (`chassis`, `pan_tilt`) are free, or held by a lower-priority goal, it
   starts immediately and cancels the lower one (`preempted_by_higher_priority`). Otherwise it waits
   in a short queue.
3. A 5 Hz tick runs each goal, ends goals whose time limit has passed, and starts queued goals
   highest priority first. In `reactive` mode the no-map executors in `reactive.py` replace the Nav2
   ones.

**Rejected at submission:** `unknown_action`, `invalid_params`, `unknown_zone`, `outside_geofence`,
`insufficient_battery`, `recall_active`, `priority_out_of_range`, `queue_full`, `duplicate_goal`,
`no_target_set`, `no_recent_sighting`, `robot_pose_unknown` (the last one only in `nav2` mode).

**Ended after starting:** `succeeded`, `ttl_expired`, `preempted_by_higher_priority`, `recalled`,
`canceled_by_operator`, `new_target`, `path_blocked`, `unreachable`, `nav2_rejected_goal`,
`nav2_server_down`, `safety_stop`, `all_zones_searched`, `target_lost`, `target_found`,
`executor_exception`, `shutdown`.

## Safety floor

- **Lidar stop:** an obstacle closer than 0.30 m in the front 60° cone stops the chassis (resumes at
  0.45 m). This also blocks turning.
- **Lidar silence:** no lidar data for 1 s means stop.
- **Geofence** (`nav2` mode only): leaving the fence area stops the chassis.
- **Motion gate:** the floor closes a gate on the motor command topic and sends zeros directly.
  While the gate is closed, only zero-speed commands get through, including the backend's own
  no-map moves.
- **Fail closed everywhere:** a vision error means "not seen", a planner error means "hold", missing
  data means "stop".
- **On shutdown** the backend sends zero-speed commands so the wheels are left stopped.
- Hiwonder's own obstacle avoidance keeps running as an independent backup.
- **Recall** cancels everything, blocks the planner, and holds at priority 95. It does not drive
  home. The robot's power switch is the final stop.
- **`MENTORPI_NO_SAFETY=1`** turns off the lidar stop, the lidar-silence stop and the geofence. The
  log shows `safety.DISABLED` at start-up.

## Models and model servers

The models are not in this repo (too large; `*.gguf` is in `.gitignore`). They live in `~/models` on
the Pi and run in llama.cpp `llama-server`s on the Pi host (not in Docker). Docker uses host
networking, so the backend reaches them at `127.0.0.1`.

| Role | File (in `~/models`) | Port | Server flags | Source |
|---|---|---|---|---|
| Vision | `LFM2.5-VL-450M-Q8_0.gguf` + `mmproj-LFM2.5-VL-450m-Q8_0.gguf` | 8082 | `-t 2 -c 2048 --parallel 1 --mmproj` | `LiquidAI/LFM2.5-VL-450M-GGUF` |
| Planner (original) | `LFM2.5-230M-Q8_0.gguf` | 8081 | `-t 1 -c 2048 --parallel 1 --jinja` | Liquid AI |
| Planner (fine-tuned) | `plannerft-230m-short-Q8_0.gguf` | 8081 | same as above | trained by the author |

- **Never use port 8080.** Hiwonder's camera web server already uses it.
- The planner server is only needed for `ft` and `llm`.
- Health check: `curl -s localhost:8082/health` (and `8081`) should return `{"status":"ok"}`.
- Server logs: `logs/llama_vlm.log` and `logs/llama_planner.log`.
- Check a model file after copying it: `sha256sum ~/models/plannerft-230m-short-Q8_0.gguf` must start
  with `82b625b2`.
- **Vision speed** on the robot is about 4–6 s per check (target about 3 s). To speed it up: use the
  rule planner and don't start the planner server, give the vision server `-t 3`, and make sure the
  power supply is good. Check the speed with:

  ```bash
  grep vision.result /tmp/backend.log | grep -o "latency_ms=[0-9]*" | tail -10
  ```

  Set `VISION_VLM_INTERVAL_S` to about 1.5 times the measured speed.

## HTTP API

Port 8000. Every response has `Access-Control-Allow-Origin: *`. `OPTIONS /api/*` returns 204.
Timestamps are integer milliseconds. `bridge/dashboard_adapter.py` is the only place that converts
between the backend's own format and the dashboard's format.

| Endpoint | What it returns or does |
|---|---|
| `GET /api/state` | Mission, battery, pose, health of each component (`ros2_core`, `planner_llm`, `vision_llm`, `nav2`, `camera`), safety status, last planner decision |
| `GET /api/goals` | One active goal (or null) with live feedback, the queue, and the last 50 goals with status and reason |
| `GET /api/vision` | Latest vision result: match, confidence, box (`x_min,y_min,x_max,y_max`), timestamp |
| `GET /api/health` | Raw health and safety |
| `GET /camera/stream` | MJPEG, capped at `MJPEG_FPS` (6) and `MJPEG_WIDTH` (320) |
| `POST /api/target` | `{"target":"..."}` cancels goals and starts searching |
| `POST /api/behavior` | `{"mode":"follow"}` or `{"mode":"conceal"}` (use `follow` for follow-me and turn-only) |
| `POST /api/recall` | Cancels everything and holds |
| `POST /api/debug/goal`, `POST /api/debug/cancel_all`, `GET /api/debug/config`, `GET /api/debug/state_raw` | Bring-up only. Turn off with `MENTORPI_DEBUG=0`. |

There is no login on the bridge: use it on a trusted network only.

## Threads and logs

| Thread | Cadence |
|---|---|
| Robot adapter (`ros-executor` or `stub-robot`) | callbacks / 10 Hz |
| `safety-floor` | 10 Hz and on every lidar message |
| `action-tick` | 5 Hz |
| `vision` | tracker 4 Hz, vision model every ~1.5 s or slower |
| `planner` | every 2 s |
| `http` | on demand |

Only the robot adapter thread calls rclpy. All loops sleep on `Event.wait()`, so there are no busy
loops.

**Logs:** a text log plus `logs/mentorpi.jsonl`, one JSON object per line (both are kept out of git;
they can contain camera descriptions and robot positions). Main events: `backend.ready`,
`planner.backend`, `planner.decision`, `planner.error`, `planner.fallback`, `goal.submitted`,
`goal.rejected`, `goal.queued`, `goal.preempted`, `goal.transition`, `safety.started`,
`safety.stop`, `vision.result`, `vision.error`, `health.change`, `reactive.turn_only`, `mission.*`,
`operator.*`.

```bash
jq -c 'select(.event=="goal.transition")' logs/mentorpi.jsonl
jq -c 'select(.event=="planner.decision") | {prompt_version, calls, latency_ms}' logs/mentorpi.jsonl
```

## Robot settings in `config.py`

`mentorpi/config.py` holds **every** topic, port, threshold and interval, including this robot's
hardware values. **Edit it by hand; never overwrite it with a copy.** Values verified on this robot
(re-check with `scripts/discover_hw.sh` if anything changes):

| Setting | Value on this robot |
|---|---|
| `CHASSIS_VARIANT` | `mecanum` (`MACHINE_TYPE=MentorPi_Mecanum`) |
| `TOPICS["cmd_vel_motor"]` | `/controller/cmd_vel` |
| `TOPICS["lidar_scan"]` | `/scan_raw` (LD19) |
| `TOPICS["camera_image"]` | `/ascamera/camera_publisher/rgb0/image`, raw (`CAMERA_USE_COMPRESSED = False`) |
| `VLM_URL` / `PLANNER_URL` | ports 8082 / 8081 |
| `PLANNER_BACKEND` | `rules` |
| `NAV_MODE` | `reactive` on the robot |

Still to confirm or set if you use them: the battery topic and `battery_msg_to_percent_volts()`,
`TOPICS["pan_tilt_servo"]` and `Ros2Robot.set_pan_tilt()` (currently log only), and for `nav2` mode
`ZONES`, `GEOFENCE_POLYGON`, `CONCEALMENT_POINTS` and `HOME_POSE`. `grep -rn "TODO" mentorpi/`
gives the full list.

## Hardware facts learned the hard way

- **Chassis:** mecanum (`MACHINE_TYPE=MentorPi_Mecanum`). ROS 2 runs in the Docker container
  `MentorPi`. `/home/pi/docker/tmp` on the Pi is `/home/ubuntu/shared` in the container.
- **Lidar (LD19, `/scan_raw`) counts angles clockwise:** left and right are mirrored compared with
  ROS. `ros2_robot.py` flips it (`a = -ang + offset`). Found with a hand test on 2026-12-04.
- **Motor direction:** with the motor programs restarted via `odom_publisher.launch.py`, forward was
  reversed, so `ros2_robot.py` sends `msg.linear.x = -float(vx)`. If the car ever drives backwards,
  check this line (and `msg.angular.z` if it turns the wrong way).
- **The motors keep doing the last command.** Always follow a hand test with a zero command.
- **After a boot,** Hiwonder's software starts its own motor and lidar programs. The lidar one can
  start stuck, and the motor chain can stop responding after USB devices are re-plugged. Fix:
  restart them once; never run two copies.
- **Camera (HP60C):** `/ascamera/camera_publisher/rgb0/image`, raw only. Our programs (root) only
  receive images with the **UDP-only Fast DDS profile** (`scripts/fastdds_udp.xml`). If the
  picture is black, `pkill -f ascamera_node` (it respawns), or run `scripts/camera_reset.sh`.
- **No battery topic:** battery shows "unknown". Charge it fully; low power (the ⚡ icon) slows the
  vision model and can stop the motors.
- **Vision speed on the Pi:** about 4–6 s per check (2 threads). This is the main limit on how
  fast the car can follow.
- **The Pi's WiFi address changes:** check `hostname -I` and update the dashboard each time.

## Folder layout

| Path | What it does |
|---|---|
| `run.py` | Entry point. `MENTORPI_STUB=1` (default) or `0` for the real robot. |
| `mentorpi/config.py` | Every setting; this robot's hardware values. Edit by hand. |
| `mentorpi/app.py` | Builds the layers, picks the planner, starts the threads, handles shutdown. |
| `mentorpi/state.py` | `SharedState`: one lock, snapshots for the dashboard and the planner. |
| `mentorpi/logging_setup.py` | Text log plus JSON-lines log (`logs/mentorpi.jsonl`). |
| `mentorpi/geometry.py` | Polygon tests, yaw/quaternion helpers. |
| `mentorpi/robot/interface.py` | `RobotInterface`: the only way any layer touches hardware. |
| `mentorpi/robot/ros2_robot.py` | Real robot adapter (rclpy). Only loaded when `MENTORPI_STUB=0`. Holds the lidar and forward flips. |
| `mentorpi/robot/stub_robot.py` | Simulated robot, camera and lidar, fake vision model and planner. No ROS 2 needed. |
| `mentorpi/vision/vlm_client.py` | Vision model call, strict JSON parsing, box to bearing angle. |
| `mentorpi/vision/tracker.py` | Simple tracker between vision checks. |
| `mentorpi/vision/pipeline.py` | Vision thread. |
| `mentorpi/planner/loop.py` | Planner thread: build context, decide, submit, fall back on failure. |
| `mentorpi/planner/rule_planner.py` | The RulePlanner (default). |
| `mentorpi/planner/ft_planner_client.py`, `planner_ft.py` | The fine-tuned planner client and its prompt/parsing. Never raises. |
| `mentorpi/planner/planner_client.py` | The original model planner client (llama.cpp). Never raises. |
| `mentorpi/planner/prompts.py` | Versioned system prompts (v1, v2, v2b) for the original model. |
| `mentorpi/planner/tools.py` | Tool list and JSON schema for constrained output. |
| `mentorpi/planner/grammar.gbnf` | Alternative output grammar. |
| `mentorpi/actions/goal.py` | `Goal`, goal states, reason strings, the action list. |
| `mentorpi/actions/validation.py` | Checks a goal at submission and rejects it with a reason. |
| `mentorpi/actions/registry.py` | Goal history. The only place `goal.state` changes. |
| `mentorpi/actions/executors.py` | One state machine per action (map-based driving with Nav2). |
| `mentorpi/actions/reactive.py` | No-map driving, turn-only mode, the lane check and no-safety arrival. |
| `mentorpi/actions/manager.py` | Layer 3 core: locks, preemption, time limits, queue, recall. |
| `mentorpi/safety/safety_floor.py` | Layer 4, including the `MENTORPI_NO_SAFETY` switch. |
| `mentorpi/bridge/http_server.py` | Layer 5 server. |
| `mentorpi/bridge/dashboard_adapter.py` | Converts internal data to the exact format the dashboard expects. |
| `scripts/start_models.sh` | Starts the llama.cpp model servers. |
| `scripts/fastdds_udp.xml` | UDP-only Fast DDS profile (camera fix). A standard equivalent of the file on the Pi; if they differ, the Pi's copy is the one in use. |
| `scripts/camera_reset.sh` | Restarts the camera node when the picture is black. |
| `scripts/discover_hw.sh` | Prints the ROS topic names and other values `config.py` needs. |
| `dashboard/mentorpi_monitor.html` | The laptop dashboard. Replace `<PI_IP>` (2 places). |
| `tests/` | 118 pytest tests. No ROS 2 or robot needed. |
| `docs/` | Manuals ([follow-me](docs/follow_me_quick_start.md), [turn-only demo](docs/turn_only_demo_manual.md)), the change notes in `docs/changes/`, and the original [v1 README](docs/README_v1.md) and [deploy guide](docs/DEPLOY_v1.md). |
| `logs/` | Runtime logs (kept out of git). |
| `The Pearl back-end Diagram.html`, `mentorpi_backend_architecture.pdf` | Architecture diagram and write-up. |
| `LICENSE` | MIT License. |

## Tests

```bash
python3 -m pytest -q                                                 # all 118 tests
python3 -m pytest -q tests/test_reactive.py tests/test_turn_only.py  # no-map and turn-only driving: 34
python3 -m pytest -q tests/test_lane.py tests/test_no_safety.py      # lane check and no-safety: 12
```

The tests run on any laptop without ROS or a robot. There are no tests for the ROS adapter, the
vision threading, or the Flask app itself.

## History

| Date | Change |
|---|---|
| 2026-09-10 | v1 backend: five layers, stub mode, 41 tests ([`docs/README_v1.md`](docs/README_v1.md), [`docs/DEPLOY_v1.md`](docs/DEPLOY_v1.md)) |
| 2026-09-22 | Bridge rewritten to match the dashboard exactly |
| 2026-10-01 | Planner prompts v1–v2b tested; LFM2.5-230M unreliable, so the deterministic **RulePlanner** was added |
| 2026-10-05 | **No-map (reactive) driving** for unmapped rooms ([change note](docs/changes/2026-10-05_update_rules_no_map.md)) |
| 2026-10-06 | Real camera working (Fast DDS UDP fix); motors working (`pyserial`) |
| 2026-10-22 | **Turn-only mode** and the turn-only demo ([change note](docs/changes/2026-10-22_turn_only.md)) |
| 2026-12-03 | **Fine-tuned planner** adapter, `MENTORPI_PLANNER=ft` ([change note](docs/changes/2026-12-03_fine_tuned_planner.md)) |
| 2026-12-04 | Lidar mirror fix, lane-only clearance check, **no-safety switch**, forward-direction flip; **follow-me works** ([change note](docs/changes/2026-12-04_drive_fix.md)) |

## Known issues and next steps

**Open issues**
- The fine-tuned planner's server showed "down" on the robot on 12-04; it's not yet diagnosed.
  Follow-me runs on the RulePlanner meanwhile.
- The vision model is slow (about 5 s per check), which sets how fast a person can walk. Next step:
  give it 3 CPU threads and don't start the unused planner server.
- Follow-me runs with **safety off**. A safer version would put the lidar stop back with the
  mirror and lane fixes now in place.
- SSH setup, so the car can run with no monitor or keyboard plugged in.

**Known limits**
- Real turns are timed, not measured, so they drift a little. Each new look corrects it.
- Recall holds still; it does not drive home.
- Camera pan-tilt does nothing yet, so `scan_with_camera` has no effect.
- No map in reactive mode: no zones, no geofence, no real hiding spots. Hide just turns away.
- The tracker drifts on size changes and is only meant to bridge gaps between vision checks.
- Planner memory is the last 5 goal results only.
- The planner prompts don't cover every rule in the RulePlanner (for example "already hidden" and
  "goal already running"). Score a model on the covered states and on all states, and decide how
  before you run the test.
- The planner still runs during a safety stop. It is harmless because the floor blocks motion.
- Goal history is in memory. A restart loses it; the log file is the lasting record.
- No login on the HTTP bridge (trusted network only). Debug endpoints are on by default.
- No battery topic on this robot. If one is added, the percent is a straight-line voltage estimate.

## License

MIT. See [`LICENSE`](LICENSE).
