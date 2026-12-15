#!/usr/bin/env bash
# run_mission.sh — 환경을 잡고 launch/mission.launch.py 를 띄운다 (빌드 없이 바로)
#
#   bash scripts/run_mission.sh                                   # 기본 (gui, 빨강 세모)
#   bash scripts/run_mission.sh target:="blue square" show:=true viz:=true
#   bash scripts/run_mission.sh mode:=headless release:=true
#
#   인자는 launch 인자 그대로 넘긴다 (목록은 launch/mission.launch.py 머리말).
#   끝낼 때 Ctrl+C 한 번 — Gazebo · 회피 · 인지 노드가 같이 꺼진다.

source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash
: "${ROS_DOMAIN_ID:=57}"; export ROS_DOMAIN_ID
if [ -z "$GZ_CONFIG_PATH" ] && [ -d "$HOME/.gz/garden-config" ]; then
  export GZ_CONFIG_PATH="$HOME/.gz/garden-config"
fi
PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID   GZ_PARTITION=${GZ_PARTITION:-<기본>}"
echo "Simulink 모델을 먼저 열어 두었는가? (WSL 포트 예약 문제 — 안 열었으면 Ctrl+C 후 MATLAB 부터)"
#  Ctrl+C 는 ros2 launch 가 받아 노드를 끈다. 이 셸은 죽지 않고 남아서 뒷정리를 한다
trap 'true' INT
ros2 launch "$PKG/launch/mission.launch.py" "$@"
pkill -INT -f "gz sim" 2>/dev/null; sleep 2; pkill -9 -f "gz sim" 2>/dev/null
pkill -9 -f "W09_vrx_lite/bin/(ca_viz|ca_bridge|vfh_avoider)|(ros_ca|ros_percep|haeyang_mission)/(cloud_to_scan|gate_cam|dock_cam).py" 2>/dev/null
echo "모두 껐다"
