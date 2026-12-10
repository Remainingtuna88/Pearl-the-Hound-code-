# MentorPi update, 2026-10-05: rule planner + no-map driving

**Project:** AI car buddy · **Owner:** Peter M. Connolly (ISU-ITSA)

This replaces `mentorpi_demo_hotfix.zip`; everything from the hot fix is included. It's the **whole backend**, so one copy command updates the robot.

## What's in it

| # | Change | Why |
|---|---|---|
| 1 | **Rule planner** (`planner/rule_planner.py`, `PLANNER_BACKEND = "rules"`) | The 230M AI planner chose wrong actions in testing. The rule planner makes the same decisions in code, correctly every time. |
| 2 | **No-map driving** (`actions/reactive.py`, `NAV_MODE = "reactive"`, the default on the real robot) | For a room nobody has mapped. No Nav2, zones, map or geofence needed. |
| 3 | **Camera settings filled in** (`config.py`) | The real camera topic is `/ascamera/camera_publisher/rgb0/image`, raw only, so `CAMERA_USE_COMPRESSED = False`. |
| 4 | **Safety fix** (`robot/ros2_robot.py`, `robot/stub_robot.py`) | Motion commands from the backend are now dropped while the safety floor has the gate closed. Before, only Nav2's commands were gated. The backend also sends a stop when it shuts down. |
| 5 | **Image decoder** handles padded rows and rgba/bgra/yuyv | Raw camera images in some formats would have failed to decode. |
| 6 | `scripts/camera_reset.sh`, the dashboard camera fix, comment fixes in `start_models.sh` | Carried over from the hot fix. |

**Unchanged:** plain stub mode (`MENTORPI_STUB=1`, the professor demo) behaves exactly as before. It still uses Nav2-style simulation and the scripted planner.

## How no-map driving works

Every move is **short, slow and timed**, and the robot **stops to look** between moves. The vision model only answers every 1.5 s or slower, so the robot only trusts a sighting from a frame taken while it was standing still.

| Goal | What the robot does without a map |
|---|---|
| **Search** (`explore_until_found`) | Turns 35° at a time, stopping to look after each turn. After a full circle with no sighting, it creeps forward 0.5 m, but only if the lidar shows at least 1 m of free space. Creeping is capped at **2 m total per target**, so it stays near where it started. Search progress carries over if a search is interrupted. |
| **Approach** (`approach_target`) | Looks. If the target is more than 10° off centre, it turns toward it (60° at most per turn). If centred, it drives a short step (at most 0.4 m). Then it looks again. It stops when the lidar range toward the target is at the standoff distance (1.5 m). It gives up if the target isn't seen on two looks in a row. |
| **Hide** (`reposition_for_concealment`) | There's no map of hiding places, so it **retreats**: it turns until the target is behind it, then drives away up to 0.8 m if there's room. The dashboard will say CONCEALED. In this mode that really means "turned away and backed off." |
| **Hold** | Unchanged: it stops. |
| **Go to zone** | Refused: zones need a map. The rule planner never asks for it. |

**Speeds:** turning 0.4 rad/s (about 23°/s), forward 0.12 m/s. Every speed and distance is in `config.py` section 5b.

**Safety, in layers:**

- The safety floor's **lidar stop** (anything closer than 0.30 m in the front ±30° arc) and **lidar timeout** (no lidar for 1 s = stop) still apply to every move.
- While the safety stop is active, only zero commands reach the motors.
- Forward moves also stop on their own at 0.5 m.
- The robot **never reverses**, because nothing senses behind it.
- Every move ends with an explicit stop. Cancel, recall and shutdown also send a stop.

**Ackermann (A1) vs mecanum (M1):** an ackermann car can't turn on the spot, so it turns by creeping forward slowly while steering, and only if the lidar shows at least 0.8 m of room ahead. Set `CHASSIS_VARIANT` in `config.py` to match the car. Mecanum wheels have small angled rollers; ackermann wheels are plain and the front ones steer.

## Verified (in the cloud copy, 2026-10-05)

- **83 tests pass**: 63 earlier plus 20 new for no-map mode. The new tests cover turn direction, never reversing, stopping early near obstacles, the creep limit, search progress surviving a new goal, ackermann without room, cancel sending a stop, the gate blocking motion, the geofence being off, and validation without a map.
- **Full simulated missions** (rule planner, simulated vision and lidar, target 2.5 m away and out of view at the start):

| Chassis | Target first seen | Arrived | Final distance (wanted 1.5 m) | Furthest from start |
|---|---|---|---|---|
| mecanum | 84 s | 90 s | 1.49 m | 1.07 m |
| ackermann | 47 s | 54 s | 1.48 m | 1.06 m |
| mecanum, 3× more random obstacles | not found in 160 s | — | — | 1.49 m (stayed inside the 2 m limit, stopped every time) |

- Plain stub demo re-checked: same behavior as before.
- Image decoding checked for rgb8, bgr8, mono8, bgra8 and yuyv, with and without row padding.

**Not yet tested on the real robot.** Turning by time is open-loop, so the real angle will differ from the planned one. That's acceptable, because every turn is followed by a fresh look that corrects it.

## Known limits

- It can only find someone who is visible from near the starting spot (within about 2 m of creeping). **Start the car facing into the room, with the person somewhere it can see.**
- "Hide" means retreat, not real cover.
- The camera tilt servo still does nothing. "Scan" only waits.
- **Unknown until tested:** whether Hiwonder's motor controller stops on its own if commands stop arriving (for example if the backend crashes). The wheels-off test below checks this.

## Install (flash drive)

1. Copy `mentorpi_update.zip` onto the flash drive, eject it, and plug it into the Pi.
2. Pi terminal (not Docker): `ls /media/pi/` to find the drive name.
3. `cd ~ && rm -rf ~/update_tmp && unzip -o /media/pi/DRIVENAME/mentorpi_update.zip -d ~/update_tmp`
4. `cp -r ~/update_tmp/mentorpi_update/mentorpi_backend/* ~/docker/tmp/mentorpi_backend/`
5. Eject the drive in the File Manager.
6. Check: `docker exec -it MentorPi bash`, then `cd /home/ubuntu/shared/mentorpi_backend && python3 -m pytest -q`. ✅ Expect **83 passed**.
7. `MENTORPI_STUB=0 python3 -c "from mentorpi import config; print(config.NAV_MODE, config.PLANNER_BACKEND, config.CAMERA_USE_COMPRESSED)"`. ✅ Expect `reactive rules False`.

Overwriting `config.py` is safe **only now**, because no hardware values have been filled in yet. After Stage K, never overwrite `config.py` wholesale.

## Before the wheels touch the floor (required)

1. **Stage K (short version):** start Hiwonder's lidar, run `scripts/discover_hw.sh`, and send the output to Claude. Claude confirms the lidar topic, battery topic, motor topic and `CHASSIS_VARIANT`.
2. **Lidar direction check:** with the backend running in real mode, put your hand about 20 cm in front of the car. The log must show `safety.stop active=True reason=lidar_obstacle`. If it only triggers with your hand **behind** the car, the lidar is mounted backwards: set `LIDAR_YAW_OFFSET_DEG = 180`.
3. **Stand test, wheels off the ground:** set a target, stand in view, and watch the wheels turn and stop in steps. Then:
   - **Hand test:** hand in front → wheels stop.
   - **Stop test:** press RECALL / STOP on the dashboard → wheels stop.
   - **Crash test:** while the wheels are turning, press Ctrl+C on the backend → wheels must stop. Then try `kill -9` on the backend process. If the wheels **keep turning** after `kill -9`, the motor controller has no timeout: don't run unattended, and keep a hand near the power switch.
4. **First floor run:** small clear area, hand near the power switch, person 2–3 m in front of the car.

## Run (real robot, no map)

1. Pi terminal (not Docker), start the vision model: `cd ~/mentorpi_backend && VLM_MMPROJ=$HOME/models/mmproj-LFM2.5-VL-450m-Q8_0.gguf bash scripts/start_models.sh &`
2. `docker exec -it MentorPi bash`
3. If the camera is black: `bash /home/ubuntu/shared/mentorpi_backend/scripts/camera_reset.sh`
4. `source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash`
5. `cd /home/ubuntu/shared/mentorpi_backend && MENTORPI_STUB=0 python3 run.py`
6. Laptop: open the dashboard and click **LIVE**.

To go back to the map-based mode later (after Stage L): `MENTORPI_NAV_MODE=nav2`.
