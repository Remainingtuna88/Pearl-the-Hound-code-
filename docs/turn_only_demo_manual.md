# MentorPi Turn-Only Demo: Instruction Manual

**"The car watches me walk around it"**
**Owner:** Peter M. Connolly (ISU-ITSA) · **Written:** 2026-10-22, after the first working floor run
**Code on the robot:** the update (RulePlanner + no-map mode) + `mentorpi_turn_only.zip` + the look-timeout fix

---

## What this demo is

You type a description ("person in a red shirt") on the laptop. The car's own AI vision model,
running **on the robot, not the cloud**, picks you out. Then the car **turns on the spot to keep
facing you** as you walk around it.

- It **never drives forward or sideways**. It only turns. That makes it safe next to tables, legs
  and walls.
- It's slow. The vision model takes about **4–6 seconds per look** on the Pi. So you walk **2
  small steps, then stand still about 10 seconds**, and repeat.
- If it loses you, **stand still**. It turns in the direction you were walking until it finds
  you again.

**Allow 30–45 minutes** to set up the first time, about 20 once you're used to it.

---

## Part 0: What to bring and check the night before

1. **Charge the robot battery fully.** The software can't read the battery level (it shows
   "unknown"). A low battery also caused the ⚡ low-power warning and probably slows the vision
   model. Don't leave it charging unattended overnight.
2. **Laptop:** the right dashboard file for the network you'll use (see Part 1).
3. **Bring:** the robot, its charger, the laptop and charger, the Pi's **monitor, keyboard and
   mouse** (needed for setup until SSH is set up), a **box** to stand the car on, and a **bright,
   plain-coloured shirt** (red or pink worked; pink matched at confidence 0.95).

---

## Part 1: Network and dashboard

The laptop and the robot must be on the **same network**.

| Network | Dashboard file to open | Robot address |
|---|---|---|
| Home WiFi (worked 2026-10-22) | `mentorpi_monitor_home.html` | `<HOME_PI_IP>` |
| Phone hotspot (best away from home) | `mentorpi_monitor_hotspot.html` | `<HOTSPOT_PI_IP>` |
| Campus WiFi | `mentorpi_monitor_campus.html` | `<CAMPUS_PI_IP>`, but campus WiFi usually **blocks** device-to-device traffic, so use the hotspot instead |

**The address can change** after a restart. (Home's address has changed this way
before.) You'll check it in step 0. If it's different from the table:

1. On the laptop, right-click the dashboard file → **Open with → Notepad**.
2. **Ctrl+H**: Find what = the old address, Replace with = the new address.
3. **Replace All**. It must change **2 places**, the robot link and the camera link. Then **Ctrl+S**.

**Hotspot tips:** turn the hotspot on **before** the car, and keep the hotspot settings screen
open on your phone while the car boots. iPhones only show the hotspot to new devices while that
screen is open.

The network only affects the **dashboard's camera picture**. It does **not** change how fast the
car recognises you, because the vision model runs on the Pi itself.

---

## Part 2: Before you power on

1. **Lidar USB plugged in.** **Camera** in the **blue** USB port.
2. **Nothing in front of the lidar.** Check that no cable, camera lead or tape hangs within about
   10 cm of the spinning lidar, all the way round. (On 10-22 something at 9 cm blocked all turning;
   see Troubleshooting.)
3. Car on the **box with the wheels off the ground** for the setup checks.
4. Monitor, keyboard and mouse plugged into the Pi.
5. Turn the robot on. Wait for the desktop, **then wait another 2–3 minutes**. Hiwonder's own
   programs start in the background.

---

## Part 3: Start everything (ONE terminal, in this order)

Open **one** terminal on the Pi. Paste each command on its own and wait for it to finish. 📷
marks where to take a photo if you want Claude to check.

### Step 0: power and address (normal Pi terminal, NOT Docker)

```
vcgencmd get_throttled
hostname -I
```
- ✅ `throttled=0x0` means the power is fine. Write the value down either way.
- ✅ The **first** address must match your dashboard file (Part 1). Ignore `172.17.0.1`; that's
  Docker's.

### Step 1: start the vision model (still NOT Docker)

```
cd ~/mentorpi_backend && VLM_MMPROJ=$HOME/models/mmproj-LFM2.5-VL-450m-Q8_0.gguf nohup bash scripts/start_models.sh > /tmp/models.log 2>&1 &
```

### Step 2: go into Docker

```
docker exec -it MentorPi bash
```
The prompt changes to `root@raspberrypi:/#`.

### Step 3: setup line (one long line; copy all of it)

```
export LIDAR_TYPE=LD19 MACHINE_TYPE=MentorPi_Mecanum need_compile=False DEPTH_CAMERA_TYPE=ascamera FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/shared/mentorpi_backend/scripts/fastdds_udp.xml && source /opt/ros/humble/setup.bash && source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && cd /home/ubuntu/shared/mentorpi_backend
```
The `FASTRTPS_DEFAULT_PROFILES_FILE` part is **the camera fix**. Without it our programs can't
receive camera images. It's built into this line, so as long as you paste the whole line, it's on.

### Step 4: see what Hiwonder already started

```
ps -eo pid,cmd | grep -v grep | grep -E "odom_publisher|ros_robot_controller|lidar" | cut -c1-120
```
On 2026-10-22, Hiwonder's software had **already started at boot**:
- the **motors**: `ros_robot_controller` and `odom_publisher`. These work. **Leave them alone and
  don't start another copy.**
- the **lidar**: `ldlidar_stl_ros2_node`. This one was **stuck**, running but sending nothing.
  Step 5 handles it.
- `lidar_controller` and `apply_calib` are Hiwonder's apps. Leave them.

📷 Photo.

### Step 5: get the lidar working (exactly ONE lidar program)

```
timeout 15 ros2 topic hz /scan_raw
```

| What it shows | What to do |
|---|---|
| `average rate:` about **10** | ✅ Working. Go to step 6. |
| `does not appear to be published yet` | Hiwonder's lidar is stuck. Do **5a**. |
| A rate of about **1–3** with gaps over 1 s | **Two** lidar programs are fighting. Do **5a**. |

**5a. Restart the lidar with one clean copy:**
```
pkill -f ldlidar_stl_ros2_node
```
Wait 10 seconds. Hiwonder's copy does **not** come back by itself. Then start our one copy:
```
ros2 launch peripherals lidar.launch.py > /tmp/lidar.log 2>&1 &
```
Wait 10 seconds, then:
```
timeout 15 ros2 topic hz /scan_raw
```
✅ `average rate:` about **10.0**, max gap about 0.1 s. 📷 Photo.

**Why this matters:** the safety system stops the car if the lidar is quiet for **1 second**.
Gaps from two fighting copies would make it stop and start randomly.

### Step 6: check the motors (don't start anything)

```
python3 -c "import serial; print('serial ok')"
ros2 topic info /controller/cmd_vel
```
- ✅ `serial ok`. If it errors: `pip3 install pyserial`.
- ✅ `Subscription count: 1`. That's Hiwonder's motor program, which is correct.
- **0:** the motor program isn't running. Start it:
  `ros2 launch controller odom_publisher.launch.py > /tmp/odom.log 2>&1 &`, wait 10 s, check again.
- **2 or more:** two motor programs are fighting over the motor board. Run step 4 again and send
  Claude a photo.

### Step 7: check the lidar's view is clear

Paste this whole block. It prints anything closer than 35 cm in the front 60° (0° is straight
ahead, + is left, − is right). Stand at least 1 m away while it runs.
```
python3 - <<'EOF'
import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node('near_check'); count = [0]
def cb(m):
    near = []
    for i, r in enumerate(m.ranges):
        a = math.degrees(math.atan2(math.sin(m.angle_min + i*m.angle_increment), math.cos(m.angle_min + i*m.angle_increment)))
        if 0.05 <= r < 0.35 and abs(a) <= 30:
            near.append((round(a), round(r, 2)))
    print("close in front:", near if near else "nothing")
    count[0] += 1
    if count[0] >= 10: raise SystemExit
n.create_subscription(LaserScan, '/scan_raw', cb, qos_profile_sensor_data)
try: rclpy.spin(n)
except SystemExit: pass
EOF
```
✅ `close in front: nothing` on all 10 lines. If something shows at about 0.09 m, a cable or part
of the car is in the lidar's view. Move it, then run this again.

### Step 8: check the camera and the vision model

```
curl -s localhost:8082/health
timeout 15 ros2 topic hz /ascamera/camera_publisher/rgb0/image
```
- ✅ `{"status":"ok"}`. If nothing comes back, wait 20 seconds and try again; the model takes
  about 30 seconds to load.
- ✅ A rate of about **9–10**. If it shows nothing, restart Hiwonder's camera (it restarts
  itself), then check again:
  ```
  pkill -f ascamera_node; sleep 25
  ```

### Step 9: start the robot software in TURN-ONLY mode

```
MENTORPI_TURN_ONLY=1 MENTORPI_STUB=0 python3 run.py > /tmp/backend.log 2>&1 &
```
Wait 10 seconds:
```
grep -E "backend.ready|Traceback" /tmp/backend.log
```
✅ `backend.ready`. ❌ `Traceback`: run `tail -30 /tmp/backend.log` and send Claude a photo. 📷

**`MENTORPI_TURN_ONLY=1` must be at the front.** Without it, the car uses the normal no-map mode
and **will drive forward** toward you.

### Step 10: dashboard

On the laptop, open the dashboard file from Part 1 and click **LIVE**. It always starts in MOCK,
so click LIVE after every refresh.

✅ Check:
- **LINK OK** in the header.
- The **real camera picture**.
- Health: ROS2 core, Planner model, Vision model, Nav2 ("not used") and Camera stream all **ok**.
- Battery "unknown (no battery reading)". That's normal.

---

## Part 4: Stand test (wheels still in the air, about 5 minutes)

1. Wear the bright shirt. In **Target**, type it exactly as you're wearing it, e.g. `person in a
   pink shirt`, and click **SET TARGET**. Leave **FOLLOW** selected. **HIDE** makes it turn away
   from you.
2. Stand **1–1.5 m in front** of the car, facing it, in good light. Wait for **MATCH** and a green
   box on the dashboard.
3. Check turn-only mode is on (Pi terminal):
   ```
   grep -c reactive.turn_only /tmp/backend.log
   ```
   ✅ 1 or more.
4. Take **2 small steps** to one side, then stand still 10 seconds.
   ✅ The wheels turn briefly, with the **left and right sides spinning in opposite directions**
   (that's turning on the spot), then stop.
   ❌ They must **never** all spin the same way together; that would be driving forward. If they
   do, flip the power switch and check step 9 had `MENTORPI_TURN_ONLY=1`.
5. Check the safety system isn't blocking:
   ```
   grep "safety.stop" /tmp/backend.log | tail -3
   ```
   A recent `active=True reason=lidar_obstacle` means something is within 30 cm in front. See
   Troubleshooting.
6. Click **RECALL / STOP**. ✅ The wheels stop.

---

## Part 5: The floor demo

1. Click **RECALL / STOP** so it doesn't turn while you move it.
2. **Unplug the monitor, keyboard, mouse and charger from the car.** It turns on the spot and
   would wind the cables up. Unplugging them is safe: everything keeps running, and you control it
   from the laptop.
3. Put the car on the **floor**, facing open space, with about **50 cm clear all around**. Check
   again that no cable moved in front of the lidar. On a table, keep it in the middle.
4. Stand about **1.2 m in front**. Click **SET TARGET** and wait for **MATCH**.
5. **Walk around it: 2 small steps, then stand still about 10 seconds. Repeat.** It turns to keep
   facing you.
   - Stay about 1–1.5 m away. Closer than about 50 cm in front triggers the safety stop, which
     also blocks turning.
   - If it loses you, **stand still**. It turns the way you were walking and finds you.
   - Stronger demo: have a friend in a different colour walk around too. The car should ignore
     them.
6. To end: **RECALL / STOP**. The **power switch is the emergency stop**.

**What to say, honestly:**
- "It recognises me from a plain-English description, using an AI vision model running **on the
  robot itself**, not the cloud."
- "It's slow: each look takes about 5 seconds on a Raspberry Pi. That's why I walk a few steps and
  wait."
- "It only turns on the spot. That's deliberate for safety: it never drives toward people or
  furniture. A lidar safety system stops it if anything comes within 30 cm."

**Backup:** if the real car misbehaves, click **MOCK** on the dashboard. That's the built-in
simulation. Say clearly that it's a simulation.

---

## Part 6: Optional, measure the vision speed

After it has watched you for a minute:
```
grep vision.result /tmp/backend.log | grep -o "latency_ms=[0-9]*" | tail -10
```
On 2026-10-22 it was **4034–5795 ms** (about 5 s). In simulation:

| Vision speed | How you can walk | Time you stayed in view |
|---|---|---|
| about 5 s (now) | 2 small steps, stand **10 s** | 100% |
| about 5 s | 2 small steps, stand 3–6 s | 10–47% (too fast) |
| about 3 s (if sped up) | 2 small steps, stand **3 s** | 100% |
| about 1 s | slow steady walk, about 1 small step a second | 100% |

---

## Part 7: Safe shutdown (in this order)

1. **Dashboard:** click **RECALL / STOP**.
2. Plug the monitor and keyboard back in. The terminal is still there, inside Docker.
3. `pkill -f run.py`, then wait 3 seconds.
4. `exit` to leave Docker. This also stops the lidar program we started.
5. `vcgencmd get_throttled`. Write the number down (power record).
6. `sudo shutdown now`.
7. Wait until the **green light stops blinking** (about 20 s), **then** switch the power off.
   Unplug the charger if connected.

**Never** switch it off or pull the plug while the Pi is still running. That's how files get
damaged.

---

## Troubleshooting

| What you see | Cause | What to do |
|---|---|---|
| **LINK LOST**, but the **camera picture shows** | Robot software (step 9) not running or crashed | `grep -E "backend.ready\|Traceback" /tmp/backend.log`. If the file doesn't exist, you're not in Docker or step 9 wasn't run. Redo steps 2, 3 and 9. |
| **LINK LOST** and **no camera picture** | Laptop and Pi on different networks, or wrong address | Check both are on the same network; `hostname -I`; fix the address in the dashboard file (Part 1). Click LIVE again. |
| Dashboard keeps showing goals `aborted – safety_stop`, wheels don't turn | The safety system is blocking motion | `grep "safety.stop" /tmp/backend.log \| tail -5`, then see the next two rows. |
| `reason=lidar_obstacle` with `min_forward` about **0.09** | Something **on the car** is in the lidar's view (10-22: a cable) | Move cables away from the lidar; run step 7 until `nothing`. |
| `reason=lidar_obstacle` with `min_forward` 0.2–0.3 | You or an object within 30 cm in front | Step back to 1–1.5 m; clear the area. |
| `reason=lidar_timeout` | Lidar stopped or two copies are fighting | Step 5 (`hz` should be about 10). |
| Lidar `does not appear to be published yet` | Hiwonder's boot-time lidar is stuck | Step 5a. |
| Lidar rate about 1–3 | Two lidar programs running | Step 5a (`pkill`, then start one). |
| `/controller/cmd_vel` Subscription count **2** | Two motor programs | Step 4 photo to Claude. Don't start a motor program if Hiwonder's is running. |
| Camera black / NO SIGNAL | Camera stuck after boot | Inside Docker: `pkill -f ascamera_node; sleep 25`. Still black? Unplug the camera, wait 5 s, plug into the **blue** port, `pkill` again. |
| Camera stops when the lidar is plugged in | **Power** may be the issue | Charge the battery. `vcgencmd get_throttled` (not Docker); not `0x0` means low power. A powered USB hub for the lidar is the hardware fix. |
| ⚡ yellow lightning bolt on the Pi's screen | Low power | Charge the battery fully. It also slows the vision model. |
| Always **NO MATCH** | Description too vague, bad light, too far | Colour-first description (`person in a pink shirt`), stand about 1 m away, face the camera, good light. |
| It hesitates a lot, or keeps restarting the goal while you're in view | Look-timeout fix missing | `grep -n "look_deadline = now" mentorpi/actions/reactive.py` must show `25.0 if turn_only()`. If not, apply the fix (below). |
| Wheels all spin the **same** way (driving) | Turn-only mode not on | Power switch. Restart step 9 with `MENTORPI_TURN_ONLY=1` at the front. |
| `docker: command not found` | You're already inside Docker | Skip step 2. |
| A command waits with a `>` prompt | A quote was left open | Ctrl+C and paste it again. |

---

## What's installed on the robot (for reference)

- **The update** (`mentorpi_update.zip`, installed 2026-10-06): RulePlanner, no-map mode, mecanum
  settings, `/scan_raw`, battery "unknown". `config.py` has hand-entered hardware settings, so
  **never overwrite it**.
- **The camera fix file** `scripts/fastdds_udp.xml` was made **on the Pi**. It isn't in any zip,
  so **don't delete the code folder**.
- **Turn-only mode** (`mentorpi_turn_only.zip`, installed 2026-10-22): replaced
  `mentorpi/actions/reactive.py` and added `tests/test_turn_only.py`. The old file is backed up at
  `~/reactive_before_turn_only.py`. Check: `python3 -m pytest -q tests/test_reactive.py
  tests/test_turn_only.py` → **34 passed**.
- **Look-timeout fix** (2026-10-22, applied with `sed`): in turn-only mode, the car waits up to
  25 s instead of 8 s for each answer from the slow vision model. The copy of
  `mentorpi_turn_only.zip` in the chat now includes it. To reapply by hand, inside Docker in
  the backend folder:
  ```
  sed -i 's/self.look_deadline = now + config.REACTIVE_LOOK_TIMEOUT_S$/self.look_deadline = now + (25.0 if turn_only() else config.REACTIVE_LOOK_TIMEOUT_S)/' mentorpi/actions/reactive.py
  ```
- **Without `MENTORPI_TURN_ONLY=1`**, the car behaves exactly as before turn-only mode was added.

## Still to do

1. **Speed up the vision model:** give it 3 CPU cores and don't start the unused planner model.
   Aim for about 3 s per look, which allows short pauses.
2. **SSH** from the laptop, so no monitor or keyboard is needed.
3. **Hotspot test.**
4. Record the end-of-day `vcgencmd get_throttled` value (power).

---

## Quick reference card

```
# Pi terminal (NOT Docker)
vcgencmd get_throttled ; hostname -I
cd ~/mentorpi_backend && VLM_MMPROJ=$HOME/models/mmproj-LFM2.5-VL-450m-Q8_0.gguf nohup bash scripts/start_models.sh > /tmp/models.log 2>&1 &
docker exec -it MentorPi bash

# inside Docker
export LIDAR_TYPE=LD19 MACHINE_TYPE=MentorPi_Mecanum need_compile=False DEPTH_CAMERA_TYPE=ascamera FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/shared/mentorpi_backend/scripts/fastdds_udp.xml && source /opt/ros/humble/setup.bash && source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && cd /home/ubuntu/shared/mentorpi_backend
timeout 15 ros2 topic hz /scan_raw                     # want ~10
#   if nothing or ~2:  pkill -f ldlidar_stl_ros2_node ; sleep 10
#                      ros2 launch peripherals lidar.launch.py > /tmp/lidar.log 2>&1 &
ros2 topic info /controller/cmd_vel                    # want Subscription count: 1 (Hiwonder's)
curl -s localhost:8082/health                          # want {"status":"ok"}
timeout 15 ros2 topic hz /ascamera/camera_publisher/rgb0/image   # want ~9-10
MENTORPI_TURN_ONLY=1 MENTORPI_STUB=0 python3 run.py > /tmp/backend.log 2>&1 &
grep -E "backend.ready|Traceback" /tmp/backend.log

# laptop: dashboard -> LIVE -> SET TARGET -> MATCH -> 2 small steps, stand 10 s

# shutdown
pkill -f run.py ; exit
vcgencmd get_throttled
sudo shutdown now        # wait for the green light to stop, then power switch off
```

---

## Optional: use the fine-tuned planner model (added 2026-12-03)

Needs `mentorpi_ft_planner.zip` installed and `plannerft-230m-short-Q8_0.gguf` in `~/models` (see
`README_FT_PLANNER.md`). The car makes the same decisions, but an AI model makes them instead of
the RulePlanner. **Only two commands change:**

- **Step 1:** add `PLANNER_GGUF=$HOME/models/plannerft-230m-short-Q8_0.gguf` at the front:
  ```
  cd ~/mentorpi_backend && PLANNER_GGUF=$HOME/models/plannerft-230m-short-Q8_0.gguf VLM_MMPROJ=$HOME/models/mmproj-LFM2.5-VL-450m-Q8_0.gguf nohup bash scripts/start_models.sh > /tmp/models.log 2>&1 &
  ```
- **Step 9:** add `MENTORPI_PLANNER=ft` at the front:
  ```
  MENTORPI_PLANNER=ft MENTORPI_TURN_ONLY=1 MENTORPI_STUB=0 python3 run.py > /tmp/backend.log 2>&1 &
  ```
- **Check:** `curl -s localhost:8081/health` gives ok; `grep "planner.backend" /tmp/backend.log` shows
  `backend=ft`; after SET TARGET, `grep "planner.decision" /tmp/backend.log | tail -3` shows
  `ok=True prompt_version=ft-short latency_ms=...`.
- **Back to the RulePlanner:** start step 9 without `MENTORPI_PLANNER=ft`. No reinstall needed.
- It uses one more CPU core than the RulePlanner. If the car gets noticeably slower, switch back.
