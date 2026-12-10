# MentorPi Backend: AI "Car Buddy"

Onboard software for a **Hiwonder MentorPi** robot car (Raspberry Pi 5, ROS 2 Humble) that
**finds and follows a person you describe in plain English**, such as "person in a green shirt",
using AI models that run **on the robot itself**, with no cloud.

**Author:** Peter M. Connolly (ISU-ITSA) · **Status (2026-12-04):** follow-me driving works on the
real robot.

---

## What it does

1. On a laptop dashboard you type a target description and click **SET TARGET**.
2. A small **vision-language model** (LFM2.5-VL-450M) checks camera frames and answers: *is the
   target visible, and where?*
3. A **planner** decides what to do next: search, approach, hold, hide or scan.
4. An **action layer** turns that into short, slow, timed moves. The car stops to look between
   moves, because each look takes the vision model about 5 seconds on the Pi.
5. A **safety floor** (the lidar collision stop) sits under everything. It can be switched off;
   see *Modes*.

No map is needed. The car works in an unfamiliar room.

## Architecture (five layers)

```
 laptop dashboard ──HTTP──► Layer 5  bridge/        Flask API + dashboard adapter (port 8000)
                             Layer 2  planner/       RulePlanner | fine-tuned LFM2.5-230M | original LFM2.5-230M
 camera ──► Layer 1 vision/ ──►       Layer 3  actions/  goals, priorities, TTLs, no-map moves (reactive.py)
                                             │
                             robot/  ros2_robot.py (real) | stub_robot.py (simulation)
                             Layer 4  safety/        lidar stop, lidar timeout (switchable)
```

| Folder | What's in it |
|---|---|
| `mentorpi/vision/` | VLM client (llama.cpp server on port 8082), a cheap tracker between checks, the vision thread |
| `mentorpi/planner/` | `rule_planner.py` (default), `ft_planner_client.py` + `planner_ft.py` (fine-tuned model), `planner_client.py` + `prompts.py` (original model) |
| `mentorpi/actions/` | `manager.py` (goal lifecycle), `reactive.py` (no-map moves: search, approach, turn-only watch, retreat), `validation.py` |
| `mentorpi/safety/` | `safety_floor.py`: lidar obstacle stop, lidar-timeout stop, geofence |
| `mentorpi/robot/` | `ros2_robot.py` (real hardware), `stub_robot.py` (simulated robot, camera, lidar) |
| `mentorpi/bridge/` | HTTP API the dashboard reads (`/api/state`, `/api/goals`, `/api/vision`, …) |
| `mentorpi/config.py` | **Every** topic, port and setting. Holds this robot's hardware values, so edit it by hand; never overwrite it. |
| `scripts/` | `start_models.sh` (llama.cpp servers), `fastdds_udp.xml` (camera fix), `camera_reset.sh`, `discover_hw.sh` |
| `dashboard/` | `mentorpi_monitor.html`, the laptop dashboard. Set the robot's IP in it (2 places). |
| `tests/` | 118 tests. Run on any laptop without ROS or a robot. |
| `docs/` | Manuals, the change history, and the original v1 README and deploy guide |

## Modes (environment variables)

Everything is chosen when you start `run.py`. `config.py` never needs changing for these.

| Variable | Values | Effect |
|---|---|---|
| `MENTORPI_STUB` | `1` (default) / `0` | `1` = full simulation on a laptop; `0` = the real robot |
| `MENTORPI_NAV_MODE` | `reactive` (default on the robot) / `nav2` | `reactive` = no-map driving; `nav2` = map-based (needs a SLAM map and zones) |
| `MENTORPI_PLANNER` | `rules` (default) / `ft` / `llm` | `rules` = deterministic RulePlanner; `ft` = fine-tuned LFM2.5-230M; `llm` = the original LFM2.5-230M with prompts |
| `MENTORPI_TURN_ONLY` | `0` (default) / `1` | `1` = the car **only turns on the spot** to keep facing you and never drives (safe demo) |
| `MENTORPI_NO_SAFETY` | `0` (default) / `1` | `1` = **no safety stops** and no lidar checks. "Arrived" comes from the camera instead: it stops when your box fills about 25% of the picture's width, about 1.4 m away. |

`MENTORPI_NO_SAFETY=1` is how follow-me currently runs on the robot. **With it on, only RECALL /
STOP, a stop command or the power switch will stop the car.** The motors keep doing their last
command until told otherwise.

## Quick start on the robot (follow-me)

Full version with explanations: `docs/follow_me_quick_start.md`.

```bash
# Pi terminal (NOT Docker)
hostname -I                                            # put this IP in dashboard/mentorpi_monitor.html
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
`docs/turn_only_demo_manual.md`.

**Fine-tuned planner:** put `plannerft-230m-short-Q8_0.gguf` in `~/models`, add
`PLANNER_GGUF=$HOME/models/plannerft-230m-short-Q8_0.gguf` in front of `start_models.sh`, and
`MENTORPI_PLANNER=ft` in front of `run.py`. See `docs/changes/2026-12-03_fine_tuned_planner.md`.

## Run it on a laptop (simulation and tests)

```bash
pip install -r requirements.txt
python3 -m pytest -q                 # 118 passed
MENTORPI_STUB=1 python3 run.py       # simulated robot on http://localhost:8000; open the dashboard and click LIVE
```

## Models (not in this repo; too large)

| Role | File (in `~/models` on the Pi) | Source |
|---|---|---|
| Vision | `LFM2.5-VL-450M-Q8_0.gguf` + `mmproj-LFM2.5-VL-450m-Q8_0.gguf` | `LiquidAI/LFM2.5-VL-450M-GGUF` |
| Planner (original) | `LFM2.5-230M-Q8_0.gguf` | Liquid AI |
| Planner (fine-tuned) | `plannerft-230m-short-Q8_0.gguf`, SHA-256 `82b625b27cc7023475c46bf750228d9306d1a0f44f1bde8605008b022e09ba68` | trained by the author (LFM2.5-230M, full fine-tune, 4000 examples) |

Served by llama.cpp `llama-server`: vision on **8082**, planner on **8081**. **Never use port 8080**,
which is Hiwonder's camera web server.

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
  picture is black, `pkill -f ascamera_node` (it respawns).
- **No battery topic:** battery shows "unknown". Charge it fully; low power (the ⚡ icon) slows the
  vision model and can stop the motors.
- **Vision speed on the Pi:** about 4–6 s per check (2 threads). This is the main limit on how
  fast the car can follow.
- **The Pi's WiFi address changes:** check `hostname -I` and update the dashboard each time.

## History

| Date | Change |
|---|---|
| 2026-09-10 | v1 backend: five layers, stub mode, 41 tests (`docs/README_v1.md`, `docs/DEPLOY_v1.md`) |
| 2026-09-22 | Bridge rewritten to match the dashboard exactly |
| 2026-10-01 | Planner prompts v1–v2b tested; LFM2.5-230M unreliable, so the deterministic **RulePlanner** was added |
| 2026-10-05 | **No-map (reactive) driving** for unmapped rooms (`docs/changes/2026-10-05_update_rules_no_map.md`) |
| 2026-10-06 | Real camera working (Fast DDS UDP fix); motors working (`pyserial`) |
| 2026-10-22 | **Turn-only mode** and the turn-only demo (`docs/changes/2026-10-22_turn_only.md`) |
| 2026-12-03 | **Fine-tuned planner** adapter (`MENTORPI_PLANNER=ft`) |
| 2026-12-04 | Lidar mirror fix, lane-only clearance check, **no-safety switch**, forward-direction flip; **follow-me works** |

## Known issues / next steps

- The fine-tuned planner's server showed "down" on the robot on 12-04; it's not yet diagnosed.
  Follow-me runs on the RulePlanner meanwhile.
- The vision model is slow (about 5 s). Next step: give it 3 CPU threads and don't start the unused
  planner server.
- Follow-me runs with **safety off**. A safer version would put the lidar stop back with the
  mirror and lane fixes now in place.
- SSH setup, so the car can run with no monitor or keyboard plugged in.
- `scripts/fastdds_udp.xml` here is a standard equivalent of the file on the Pi. If they differ,
  the Pi's copy is the one in use.
