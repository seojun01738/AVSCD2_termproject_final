#!/usr/bin/env bash
# stop.sh — run_all.sh 로 띄운 것을 gz sim 까지 확실히 끈다 (WSL)
#   Simulink 는 MATLAB 에서 Stop 을 누른다.

pkill -INT -f "ros2 launch .*mission.launch.py" 2>/dev/null; sleep 3
pkill -INT -f "gz sim" 2>/dev/null; sleep 2
pkill -9  -f "gz sim" 2>/dev/null
pkill -9  -f "W09_vrx_lite/bin/(ca_viz|ca_bridge|vfh_avoider)" 2>/dev/null
pkill -9  -f "haeyang_mission/(cloud_to_scan|gate_cam|dock_cam).py" 2>/dev/null
pkill -9  -f "ros_gz_bridge|parameter_bridge" 2>/dev/null
sleep 1
if pgrep -f "gz sim" >/dev/null; then
  echo "gz sim 이 아직 남아 있음 — Windows 에서 wsl --shutdown"
else
  echo "모두 꺼짐"
fi
