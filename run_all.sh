#!/usr/bin/env bash
# run_all.sh — 월드 · 배 · 회피 · 인지 노드를 한 번에 띄운다 (WSL)
#
#   bash run_all.sh                       # 기본: 가제보 창, 지정 표식 빨강 세모
#   bash run_all.sh mode:=headless        # 창 없이
#   bash run_all.sh target:="blue square" # 도킹 지정 표식 바꾸기
#
#   순서 (README 3장)
#     0) Windows 에서 wsl --shutdown
#     1) MATLAB 에서 setup.m 실행 (모델이 열림)
#     2) WSL 에서 bash run_all.sh        ← 이 파일
#     3) Simulink 에서 Run
#
#   배 URDF 는 처음 한 번 ros2_ws/src/haeyang_mission/generated/ 에 만들어진다
#   (절대경로가 박히는 파일이라 저장소에 넣지 않음).
#   끝낼 때 Ctrl+C 한 번, 그래도 남으면 bash stop.sh

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"     # setup.m 의 ros_domain_id 와 같아야 함
# GZ_PARTITION 은 기본으로 비워 둔다. 쓰려면 실행 전에 export GZ_PARTITION=<이름>

bash "$ROOT/ros2_ws/src/haeyang_mission/scripts/run_mission.sh" release:=true "$@"
