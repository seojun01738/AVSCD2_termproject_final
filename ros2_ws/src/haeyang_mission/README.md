# haeyang_mission — 해양누리 미션 WSL 쪽 (인지 + 띄우기)

이 패키지는 **제어를 하지 않는다.** 센서를 읽어 Simulink 가 쓸 값만 토픽으로 낸다.

## 노드

| 파일 | 입력 | 출력 | 하는 일 |
|---|---|---|---|
| `haeyang_mission/cloud_to_scan.py` | 라이다 점군 `.../lidar_wamv_sensor/points` | `.../lidar_wamv_sensor/scan_obs` (LaserScan) | 16층 점군에서 수면 위 · 선체 밖 점만 골라 방위마다 가장 가까운 거리. 낮은 차단벽(1.2 m)을 회피기가 보게 함 |
| `haeyang_mission/gate_cam.py` | 카메라 영상 · camera_info · GPS · 오도메트리(선수각) | `/percep/gate`, `/percep/gate_pos` | 빨강 · 초록 부표 쌍을 찾아 게이트 중심 방위와 거리 (기록용, Simulink 는 안 씀) |
| `haeyang_mission/dock_cam.py` | 카메라 영상 · camera_info · GPS · 오도메트리(선수각) | `/percep/dock` | 흰 판 위 표식의 색 · 모양을 판정해 지정 표식이 걸린 베이의 동 좌표 |
| `haeyang_mission/percep_common.py` | — | — | 토픽 이름 · QoS · 색 문턱값 · 덩어리 찾기 · 모양 판정 (색 문턱값은 강의자료 `TP_vrx_lite/tp_percep.py` 에서 가져옴) |

- 회피기 `vfh_avoider` 와 `ca_bridge` 는 강의자료 W09 바이너리를 그대로 쓴다 (`course/W09_vrx_lite/bin/`). `--ros-args -r` 로 입력 스캔만 `scan_obs` 로 바꾼다
- 카메라 노드의 위치: GPS 위경도를 월드 원점(35.1862095, 128.5665903, `haeyangnuri.sdf`)에 대해 북 · 동 [m] 로 바꾸고, 안테나가 선체 중심보다 0.85 m 뒤에 있는 것을 보정함

## 띄우기

| 파일 | 하는 일 |
|---|---|
| `scripts/run_mission.sh` | ROS · VRX 환경을 잡고 `launch/mission.launch.py` 를 띄움. 저장소 최상위 `run_all.sh` 가 이것을 부름 |
| `launch/mission.launch.py` | 가제보 월드 + 배 + 브리지 → 센서가 뜨면 회피 노드 · 인지 노드. 인자 목록은 파일 머리말 |
| `course/` | 강의자료에서 복사한 것 (월드 · xacro · 회피기 바이너리 · 녹화 도구). 원본은 손대지 않음 |
| `config/gui_rec_small.config` | 녹화용 가제보 창 설정 (960×560, ogre) |

빌드 없이 소스 폴더에서 바로 띄운다. colcon 으로 빌드해도 같은 모양으로 설치된다 (`setup.py`).
