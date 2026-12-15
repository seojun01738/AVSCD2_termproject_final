# AVS캡스톤디자인2 텀프로젝트 — 해양누리 자율운항 (KABOAT 시뮬레이션)

- Simulink·Stateflow 가 유도·제어·추력배분과 임무 판단을 맡는다 (Windows MATLAB)
- WSL 의 ROS 2 파이썬 노드는 인지만 한다 — 카메라로 게이트·도킹 표식, 라이다 점군을 회피기용 스캔으로
- 두 쪽은 ROS 2 토픽으로만 만난다. Simulink 가 내는 것은 추력 셋(FL · FR · 선수)

## 1. 저장소 구성 (요구조건 8-1)

| 번호 | 제출물 | 이 저장소의 자리 |
|---|---|---|
| 1 | Simulink·Stateflow 모델 | `simulink/AVSCD2_missions_dev.slx` (Simulink 편집기에서 직접 구성한 모델이라 생성 스크립트는 없음) |
| 2 | 모델 준비 스크립트 | `setup.m` → `simulink/AVSCD2_dev_setup.m` |
| 3 | ROS 2 인지 패키지 | `ros2_ws/src/haeyang_mission/` (파이썬 원본 + `README.md`) |
| 4 | 실행 스크립트 | `run_all.sh` |
| 5 | 종료 스크립트 | `stop.sh` |
| 6 | README | 이 파일 |
| 7 | Simulink 화면 캡처 | `captures/` (최상위 · 유도 · 제어 · 추력배분 · Stateflow) |
| 8 | GCS | `simulink/TP_gcs.m` · `simulink/gcs_init.m` (모델의 GCS 블록이 부름). 녹화는 `media/09_*.mp4` 의 오른쪽 칸 |
| 9 | 연속 완주 녹화 | `media/09_연속완주_8배속.mp4` (출발 ~ 종료 게이트, 끊김 없음, 8배속) |
| 10 | 실시간 플롯 녹화 | **아직 없음** |
| 11 | 반복 시행 집계표 | `results/반복시행_집계표.md` (+ `results/logs/`) |
| 12 | 보고서 | `report/` |
| — | AI 활용 기록 | `docs/agent_log.md` |

## 2. 설치 (처음 한 번)

강의 1주차 환경을 그대로 쓴다.

| 쪽 | 필요한 것 |
|---|---|
| Windows | MATLAB R2024b + Simulink · Stateflow · ROS Toolbox · Mapping Toolbox (GCS 위성지도, 인터넷 필요) |
| WSL (Ubuntu 22.04) | ROS 2 Humble, VRX 를 `~/vrx_ws` 에 빌드해 둔 것 (`~/vrx_ws/install/setup.bash`), Gazebo Garden, `python3-opencv` · `python3-numpy` |

```bash
# WSL — 저장소 받기
git clone <저장소 주소> && cd <저장소>
```

- 빌드는 따로 하지 않는다. `run_all.sh` 가 소스 폴더에서 바로 띄운다
- 배 URDF 는 처음 실행 때 `ros2_ws/src/haeyang_mission/generated/` 에 만들어진다 (PC 마다 절대경로가 달라 저장소에 넣지 않음)
- 회피기(`vfh_avoider`)·`ca_bridge` 와 월드 `haeyangnuri.sdf` 는 강의자료에서 복사해 `ros2_ws/src/haeyang_mission/course/` 에 넣어 두었다

## 3. 실행

| 순서 | 어디서 | 무엇을 |
|---|---|---|
| 0 | Windows PowerShell | `wsl --shutdown` |
| 1 | MATLAB | 저장소 최상위로 가서 `setup` (경로 · 파라미터를 올리고 모델을 연다) |
| 2 | WSL | `bash run_all.sh` |
| 3 | Simulink | 가제보와 노드가 다 뜬 뒤 (터미널에 "회피 · 인지 노드를 띄운다") **Run** |
| 4 | WSL | 끝나면 `Ctrl+C`, 남은 것이 있으면 `bash stop.sh` |

| 환경 변수 | 값 | 어디서 맞추나 |
|---|---|---|
| `ROS_DOMAIN_ID` | **57** | MATLAB 은 `simulink/AVSCD2_dev_setup.m` 의 `ros_domain_id`, WSL 은 `run_all.sh` 가 기본 57 로 잡음 |
| `GZ_PARTITION` | **설정 안 함** (기본) | 같은 PC 에서 가제보를 둘 띄울 때만 `export GZ_PARTITION=<이름>` 후 `run_all.sh` |

`run_all.sh` 인자 (launch 인자를 그대로 넘김)

| 인자 | 기본 | 뜻 |
|---|---|---|
| `mode` | `gui` | `headless` 면 가제보 창 없이 |
| `target` | `"red triangle"` | 도킹 지정 표식 (색 · 모양) |
| `grade` | `lite` | 라이다·카메라 판. `ultralite` 는 더 가벼움 |
| `gui_config` | 비움 | 가제보 창 설정. 녹화 때 `ros2_ws/src/haeyang_mission/config/gui_rec_small.config` |

> [!warning] 라이다 끊김
> - 회피기는 스캔이 0.5 s 넘게 끊기면 속력 0 을 낸다 ("Sensor input stale — Stopping.")
> - 가제보 창을 크게 띄우면 이 경고가 늘어 장애물 구간에서 멈출 수 있다 (`results/반복시행_집계표.md` 2차)
> - 창을 띄울 때는 `gui_config:=ros2_ws/src/haeyang_mission/config/gui_rec_small.config` (960×560, ogre) 를 권함

## 4. 결과 확인

- GCS 창 (Simulink Run 과 함께 뜸): 위성지도 항적, 선수 방향, 위치유지 판정(`성공 (t = …)`), 추력
- 가제보: 배가 게이트 6쌍 → WP1 → 도킹 → 3색 선회 → WP2 → 장애물 → 종료 게이트
- 판정 다시 계산: Simulink 로그를 `.mat` 으로 저장한 뒤 MATLAB 에서 `cd results; score_dev('logs/run7.mat','out.txt')`
- 제출 영상의 주행(7차): 게이트 6/6, 위치유지 WP1 · WP2 성공, 정답 베이 도킹, 3색 선회 9/9, 장애물 무접촉, 종료 게이트 t = 575 s

## 5. 구조 요약

| 블록 (최상위) | 하는 일 |
|---|---|
| `waypoints` | 지금 경유점 번호 `dest_num` 과 종류 `wp_type` (통과 · 게이트 · 위치유지 · 도킹 · 로이터링 · 회피 · 종료) |
| `Chart` (Stateflow) | following → holding / docking → docked / loitering → passing → following |
| `Guidance2` · `Subsystem` | 경유점 LOS 유도 · 제어 |
| `Guidance` · `Subsystem1` | 도킹 3단계 유도 · 제어 (옆걸음) |
| `Guidance1` · `Subsystem2` | 로이터링 벡터장 · 선회 횟수 · 제어 |
| `InnerLoop3` · `AvoidSeam` · `OaGate` | 회피기 방위를 따르는 제어, 회피 구간에서만 조타를 넘김 |
| `ModeGate` | 모드에 맞는 제어기 추력만 남기고 나머지 PI 적분기는 0 에 묶음 |
| `DockCam` | `/percep/dock` 에서 카메라가 고른 베이를 받음 |
| `GCS` | `TP_gcs.m` 호출 |

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/percep/dock` | WSL → Simulink | 지정 표식의 베이 동 좌표 |
| `/percep/gate` | WSL → (기록용) | 게이트 통과 방위 |
| `/vfh/command` · `/vfh/oa_flag` | WSL → Simulink | 회피기 방위 · 속력 · 작동 여부 |
| `/usv/state/goal_enu` | Simulink → WSL | 회피기 목표점 |
| `/wamv/sensors/position/ground_truth_odometry` | 가제보 → Simulink | 위치 · 선수각 · 속도 (가제보 참값. GPS 로 바꾸지 못함) |
| `/wamv/thrusters/{left,right,bow}/thrust` | Simulink → 가제보 | 좌 · 우 · 선수 추진기 |

- 인지 노드(`gate_cam` · `dock_cam`)의 위치는 GPS(`/wamv/sensors/gps/gps/fix`)에서 구하고 선수각만 오도메트리에서 받는다
