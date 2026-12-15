# AI 에이전트 활용 기록 (agent_log)

> 강의 `00-운영/AI에이전트-활용-정책.md` 2장에 따라 남긴다.
> 사용한 에이전트: Claude Code (Anthropic). 아래 "요청"은 실제로 한 요청을 줄여 적은 것임.
> **검증 기록 칸은 본인이 직접 확인한 내용으로 채울 것** — 초안 단계에서 비워 둔 칸이 있음.

## 1. 요청 기록

| 날짜 | 요청 (프롬프트 요지) | 에이전트가 만든 것 | 본인이 한 것 · 확인한 것 |
|---|---|---|---|
| 2026-12-14 | 직접 만든 통합 모델(`AVSCD2_integrated_missions_.slx`)을 원본은 두고 복사본에서 끝까지 이어 달라 | `AVSCD2_missions_dev.slx` 의 waypoints 출력 확장(wp_type, 로이터링 중심), Stateflow 차트 재구성, ModeGate, 도킹 TaskRef 수정, 셋업 `AVSCD2_dev_setup.m` | 원본 구조(제어기 셋 + 회피 Add, LOS 식, LoiterVF, 도킹 3단계)는 본인 설계. ModeGate 의 w · r(External reset level) 동작을 질문하며 확인 |
| 2026-12-14 | WSL 쪽 인지 · 회피 노드를 한 패키지로 묶어 한 번에 띄우게 | `haeyang_mission` 패키지 (`cloud_to_scan.py`, `gate_cam.py`, `dock_cam.py`, `percep_common.py`, `mission.launch.py`, `run_mission.sh`) | 색 문턱값 · 덩어리 처리는 강의자료 `tp_percep.py` 를 따름을 확인 |
| 2026-12-15 | 카메라 노드의 위치를 가제보 참값 대신 GPS 로 | `cb_gps` 완성, 안테나 0.85 m 보정, 카메라 횡거리를 핀홀 식 `d·(u−cx)/fx` 로 | **NavSatFix 구독과 `cb_gps` 의 위경도 → 북 · 동 식은 본인이 작성.** `math.cos(35.18…)` 에 도(deg)를 그대로 넣은 단위 오류는 에이전트가 지적함 |
| 2026-12-15 | 위치유지가 5 초 정지 판정을 못 넘김 — 고쳐 달라 | Stateflow `holding` 상태를 "도착 뒤 N 초" 에서 "속력 0.08 m/s 미만으로 멈춘 채 hold_wait(6) 초" 로 바꿈 (입력 spd 추가, 60 초 넘으면 넘어감) | 1차(수정 전) · 2차(수정 후) 로그로 정지 연속 시간 1.2 s → 7.3 s 확인 |
| 2026-12-15 | 연속 완주 녹화 | 녹화 스크립트(가제보 창 캡처 + GCS 프레임 저장), 강의자료 `TP_make_video.m` 으로 합침 | 2 · 6차 실패 장면을 보고 재시작 지시, 7차 영상 확인 |
| 2026-12-16 | 제출 양식대로 저장소 구성 | 이 저장소의 `run_all.sh` · `stop.sh` · `setup.m` · README · 집계표 | `run_all.sh` · `stop.sh` · `setup.m` 동작 확인 |
| 2026-12-16 | 보고서 초안 | `report/보고서_초안.md` 전체 문장 (로그 · 대화 기록 기반) | 직접 설계한 부분 구분 확인, 수치는 `results/` 로그와 대조 |

## 2. 검증 기록 (초안 → 최종 diff + 수정 사유 3가지 이상)

| 대상 | diff 위치 | 수정 사유 1 | 수정 사유 2 | 수정 사유 3 |
|---|---|---|---|---|
| `dock_cam.py` · `gate_cam.py` GPS 위치 | (커밋 해시) | 경도 차에 곱하는 cos 에 라디안을 넣어야 함 (`math.radians`) | 안테나 자리가 선체 중심이 아님 (0.85 m 보정) | 횡거리는 `d·sin(방위)` 가 아니라 핀홀 식 `d·(u−cx)/fx` |
| (본인 작성) | | | | |

## 3. 에이전트가 틀렸던 곳 · 잡은 곳

| 무엇 | 어떻게 드러났나 |
|---|---|
| 녹화 첫 시도를 ROS Toolbox 가 없는 MATLAB R2026a 로 돌림 | `ros2lib` 을 못 불러온다는 오류 → R2024b 로 다시 |
| 가제보 창을 크게 띄운 녹화에서 장애물 구간 정지 | 회피기 "Sensor input stale" 경고 24 회 → 창을 줄이고 ogre 엔진으로 |
| `view.sh` 를 Windows 줄 끝(CRLF)으로 복사 | `$'\r': command not found` → LF 판으로 바꿈, `.gitattributes` 로 고정 |
