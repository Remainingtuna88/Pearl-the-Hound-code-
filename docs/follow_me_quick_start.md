# MentorPi follow-me: quick start and shutdown (working 2026-12-04)

**Mode:** normal no-map driving with **`MENTORPI_NO_SAFETY=1`** (no safety stops; the lidar is not needed).
The car turns to face the target, drives toward it in 0.4 m steps, and stops when the target's box is at
least 25% of the picture wide (about 1.4 m). **RECALL / STOP, the stop command and the power switch are
the only ways to stop it.**

## Before
Charge the battery fully. Camera in the **blue** port. Turn on and wait 3 minutes.

## Start (one terminal)
1. Pi terminal (not Docker): `hostname -I` (put this address in the dashboard as `<PI_IP>`).
2. Vision model (not Docker):
   `cd ~/mentorpi_backend && VLM_MMPROJ=$HOME/models/mmproj-LFM2.5-VL-450m-Q8_0.gguf nohup bash scripts/start_models.sh > /tmp/models.log 2>&1 &`
3. `docker exec -it MentorPi bash`
4. Setup line:
   `export LIDAR_TYPE=LD19 MACHINE_TYPE=MentorPi_Mecanum need_compile=False DEPTH_CAMERA_TYPE=ascamera FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/shared/mentorpi_backend/scripts/fastdds_udp.xml && source /opt/ros/humble/setup.bash && source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && cd /home/ubuntu/shared/mentorpi_backend`
5. **Restart the motor programs EVERY time** (the direction fix was set up with this restart):
   `pkill -f odom_publisher; pkill -f ros_robot_controller; sleep 3`
   `ros2 launch controller odom_publisher.launch.py > /tmp/odom.log 2>&1 &`, then wait 10 s.
6. Camera black: `pkill -f ascamera_node; sleep 25`
7. `MENTORPI_NO_SAFETY=1 MENTORPI_STUB=0 python3 run.py > /tmp/backend.log 2>&1 &`
   then `grep -E "backend.ready|safety.DISABLED|Traceback" /tmp/backend.log`
8. Laptop: dashboard → LIVE.
9. Floor: unplug the monitor and keyboard (everything keeps running), stand about 3 m in front, SET TARGET.
   **Don't `exit` Docker while running**: the motor programs live in that terminal.

## Stop
RECALL / STOP. If the wheels keep going:
`pkill -f "ros2 topic pub"` then `ros2 topic pub -r 10 -t 20 /controller/cmd_vel geometry_msgs/msg/Twist "{}"`.
If that fails, the power switch.

## Safe shutdown
RECALL / STOP → plug the monitor and keyboard back in → `pkill -f run.py; sleep 3` →
`ros2 topic pub -r 10 -t 20 /controller/cmd_vel geometry_msgs/msg/Twist "{}"` → `exit` → `sudo shutdown now` →
wait for the green light to stop blinking → power switch off.

## Facts learned 2026-12-04 (afternoon)
- **The motors keep doing the LAST command** until they get a new one. A hand test (`ros2 topic pub -t ...`)
  must be followed by a zero command. The robot software sends a stop after every move, on cancel and on
  shutdown. If the software crashes mid-move in no-safety mode, the car keeps going.
- **The motor chain stopped responding** (even turning) after USB devices were unplugged and replugged
  (lidar, flash drive). Fix: kill Hiwonder's `odom_publisher` and `ros_robot_controller`, then
  `ros2 launch controller odom_publisher.launch.py` once.
- **With our relaunched motor programs, forward was reversed.** Fixed with `sed` in `ros2_robot.py`:
  `msg.linear.x = -float(vx)` (and `msg.angular.z = -float(wz)` if turning was also reversed; check with
  `grep -n "msg.linear.x\|msg.angular.z" mentorpi/robot/ros2_robot.py`). If it drives backwards after
  starting the motors another way, flip it back.
- The fine-tuned planner server was "down"; this run uses the RulePlanner (default).
