#!/usr/bin/env bash
# camera_reset.sh — unstick the robot camera (demo hot fix, 2026-10-02).
#
# Run INSIDE the container:   docker exec -it MentorPi bash
#                             bash /home/ubuntu/shared/mentorpi_backend/scripts/camera_reset.sh
#
# Why: Hiwonder's autostart runs the camera node (ascamera_node, user "ubuntu")
# at boot. Sometimes it runs but publishes nothing (black stream). Starting a
# second copy fails with "uvc_open:Busy". Hiwonder's launcher respawns the node
# when it is killed, so the fix is: kill every copy, let it respawn, check.
# Do NOT start your own camera node with depth_camera.launch.py.
#
# If this still shows no rate: unplug the camera USB, wait 5 s, plug it back,
# wait 5 s, and run this script again.

TOPIC=/ascamera/camera_publisher/rgb0/image

source /opt/ros/humble/setup.bash

echo "[1/3] stopping any camera nodes (Hiwonder's will restart itself)..."
pkill -f depth_camera.launch 2>/dev/null
pkill -f ascamera_node 2>/dev/null

echo "[2/3] waiting 15 s for the camera node to respawn..."
sleep 15
if ps -eo cmd | grep -v grep | grep -q ascamera_node; then
    echo "      camera node is running"
else
    echo "      WARNING: no camera node running. Reboot the robot, or ask for help."
fi

echo "[3/3] checking for frames on $TOPIC (8 s)..."
OUT=$(timeout 8 ros2 topic hz "$TOPIC" 2>&1)
if echo "$OUT" | grep -q "average rate"; then
    echo "$OUT" | grep "average rate" | tail -1
    echo "OK: camera is publishing. Refresh the dashboard / browser."
    echo "Stream: http://<PI_IP>:8080/stream?topic=$TOPIC"
else
    echo "NO FRAMES. Unplug/replug the camera USB, wait 5 s, run this script again."
fi
