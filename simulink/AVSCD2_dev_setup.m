%% AVSCD2 셋업 (AVSCD2_missions_dev)
%  원본: AVSCD2_termproject/AVSCD2_integrated_setup.m (sjhan 작성, 2026-12-02) — 원본은 그대로 둔다
%
%  원본에서 하려던 것을 끝까지 이은 것
%    - wp_enu · wp_name · wp_description 을 haeyang_points_parameter_inputable 에 넣어 P 표를 만든다
%    - **description 으로 웨이포인트가 할 일을 지정한다** (원본의 wp_isloiter 를 일반화)
%        '통과'      LOS 로 지나간다 — 도달 반경 Rd 안에 들면 다음
%        '게이트'    LOS 로 지나간다 — 게이트 선(앞 점과 이은 선에 수직)을 넘으면 다음
%        '위치유지'  그 점에 서서 hold_wait 초 버틴다 (차트 holding)
%        '도킹'      도킹 모드로 바뀐다 — 접근점·선석은 task_q (차트 docking)
%        '로이터링'  그 점이 선회 중심이다 — 벡터장으로 loiter_turns 바퀴 (차트 loitering)
%        '회피'      LOS 로 가되 회피기(W09 vfh_avoider)가 조타한다
%        '종료'      그 점에 서서 멈춘다 (마지막 점)
%    - waypoints 블록이 지금 경유점 번호 dest_num 과 그 점의 종류 wp_type 을 내놓고,
%      Stateflow 차트가 wp_type 을 보고 모드를 바꾼다
%
%  좌표 약속 — 표는 ENU [동 북] (make_haeyang_world.py 와 같은 꼴). 모델로 가는 값은 NED [북 동]

%% ROS 도메인 아이디
ros_domain_id = '57';
setenv('ROS_DOMAIN_ID', ros_domain_id);
fprintf('  ROS_DOMAIN_ID = %s  (WSL 의 echo $ROS_DOMAIN_ID 와 같아야 함)\n', ros_domain_id);

%% 해양누리 웨이포인트 — 출발부터 종료까지 순서대로
%  카메라 도킹: cam_on = 1 이면 dock_cam.py 가 지정 표식(색 × 모양)을 찾은 베이로 붙는다.
%               못 찾으면 dock_bay 로 간다 (대비값)
cam_on   = 1;
vfh_on   = 1;                       % 1 = 장애물 구간은 회피기가 조타 (WSL 에서 회피 노드를 띄워야 함)
dock_bay = 2;                       % 1 = 서(파랑 네모), 2 = 가운데(초록 원), 3 = 동(빨강 세모)
bay_east = [-8.6, 0.0, 8.6];        % 베이 중심 동 [m]
dock_e   = bay_east(dock_bay);

%        wp_name      x_e(동)  y_n(북)  Rd[m]  description   메모
pts = { 'start',        0.0,   -32.0,   2.0,  '통과',      '출발선'
        'gate1',        0.0,   -26.0,   2.0,  '게이트',    '항로 게이트 1'
        'gate2',        2.6,   -20.5,   2.0,  '게이트',    '항로 게이트 2'
        'gate3',        2.6,   -15.0,   2.0,  '게이트',    '항로 게이트 3'
        'gate4',        0.0,    -9.5,   2.0,  '게이트',    '항로 게이트 4'
        'gate5',       -2.6,    -4.0,   2.0,  '게이트',    '항로 게이트 5'
        'gate6',       -2.6,     1.5,   2.0,  '게이트',    '항로 게이트 6'
        'wp1',          3.0,     8.0,   2.0,  '위치유지',  'WP1 — 부표(0,10) 남동 3.6 m (부표 위는 접촉)'
        'wp1_out',      3.0,    14.0,   2.0,  '통과',      'WP1 에서 북으로 빠짐'
        'dock',       dock_e,   26.0,   2.0,  '도킹',      '선석 — 실제 목표는 task_q (카메라가 동 좌표를 바꿈)'
        'dock_out',   dock_e,   16.0,   2.0,  '통과',      '베이에서 남쪽으로 빠짐 (카메라 베이를 따라감)'
        'search_via', -18.0,    16.0,   3.0,  '통과',      '도크 서남쪽 우회점'
        'red',        -31.0,    28.0,   3.0,  '로이터링',  '빨강 부표 — 시계 1 회전'
        'green',      -57.0,    23.0,   3.0,  '로이터링',  '초록 부표 — 시계 1 회전'
        'yellow',     -42.0,     7.0,   3.0,  '로이터링',  '노랑 부표 — 반시계 1 회전'
        'wp2_via',    -24.0,     0.0,   3.0,  '통과',      '장애물 경계 북동 모서리(-30,-8) 비켜 감'
        'wp2',        -22.0,   -11.0,   2.0,  '위치유지',  'WP2 — 부표(-20,-14) 북서 3.6 m'
        'obs_in',     -30.0,   -15.0,   1.5,  '통과',      '장애물 진입 게이트 — 여기를 지나면 회피 구간'
        'obs_c1n',    -39.0,   -17.0,   1.5,  '회피',      '통로 1 북'
        'obs_c1s',    -39.0,   -31.5,   2.0,  '회피',      '통로 1 남'
        'obs_c2s',    -49.0,   -31.5,   2.0,  '회피',      '통로 2 남'
        'obs_c2n',    -49.0,   -22.5,   2.0,  '회피',      '통로 2 북'
        'obs_c3n',    -59.0,   -22.5,   2.0,  '회피',      '통로 3 북'
        'obs_c3s',    -59.0,   -31.5,   2.0,  '회피',      '통로 3 남'
        'goal',       -70.0,   -39.0,   1.5,  '회피',      '종료 게이트 중앙'
        'goal_out',   -75.0,   -39.0,   2.0,  '종료',      '종료 게이트 5 m 밖 — 여기서 정지' };

wp_name        = pts(:,1);
wp_enu         = [cell2mat(pts(:,2)), cell2mat(pts(:,3))];     % [동 북]
wp_Rd          = cell2mat(pts(:,4));
wp_description = pts(:,5);
wp_num         = size(wp_enu, 1);       % 행 수 = 경유점 수 (length(wp_enu(1)) 는 1 이 나온다)

P = haeyang_points_parameter_inputable(wp_enu, wp_name, wp_description);

%  description -> 숫자 종류 (차트·MATLAB Function 은 문자열을 못 받는다)
kinds   = {'통과', '게이트', '위치유지', '도킹', '로이터링', '회피', '종료'};
codes   = [  0,      0,        1,        2,       3,        0,      5  ];
[ok, k] = ismember(P.description, kinds);
assert(all(ok), 'description 에 모르는 말이 있다: %s', strjoin(P.description(~ok), ', '));
wp_type = codes(k).';

%% 웨이포인트 추종 (Guidance2/TaskRef · waypoints 블록의 Parameter TR)
TR.wp_list = [P.n_m, P.e_m];        % N×2 NED [북 동]
TR.Rd_list = wp_Rd;
TR.Rd      = 3;                     % (원본 호환용)
TR.Rs      = 1;
TR.Delta   = 6;                     % LOS 전방주시거리 [m] — 선체 4.9 m, 3 이면 출렁임
TR.type    = wp_type;               % 0 지나감 1 위치유지 2 도킹 3 로이터링 5 종료
TR.plane   = double(strcmp(P.description, '게이트'));   % 1 = 게이트 선을 넘으면 다음
TR.oa      = double(strcmp(P.description, '회피'));     % 1 = 회피기 조타 구간
TR.vfh_on  = vfh_on;

%  로이터링 — description 이 '로이터링' 인 점마다 방향(p_c 부호)을 준다
%  규정 5.2(6): 빨강·초록 우현(시계), 노랑 좌현(반시계)
r_d          = 5.0;     % 선회 반경 [m] (요구조건 3-4 절)
p_c          = 0.313;   % |p_c| — 부호는 아래 표
loiter_turns = 1;       % 부표마다 바퀴 수 (TurnCount 의 req). 0 이면 끝없이 돈다
TR.pc_list = zeros(wp_num, 1);
TR.pc_list(strcmp(P.wp_name, 'red'))    = +p_c;
TR.pc_list(strcmp(P.wp_name, 'green'))  = +p_c;
TR.pc_list(strcmp(P.wp_name, 'yellow')) = -p_c;
TR.cam_on  = cam_on;
TR.idx_dock_out = find(strcmp(P.wp_name, 'dock_out'), 1);   % 카메라가 고른 베이로 옮길 점

%  Stateflow 차트 Parameter
hold_wait = 6;      % 위치유지 — **멈춘 채(0.08 m/s 미만)** 이만큼 [s] 이어지면 다음. 규정 5 초 + 여유
                    % (도착 뒤 10 초로 셌더니 멈추기 전에 끝나 TP_gcs 판정이 미달이었다 — 2026-12-14)
dock_wait = 5;      % 선석 도착 뒤 정지 [s]

%% 동역학 모델
m_usv = 211;    Izz = 653;
Xu = 100;  Xuu = 150;
Yv = 100;  Yvv = 100;
Nr = 800;  Nrr = 800;

%% 파라미터 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% 로이터링 (중심·p_c 는 waypoints 블록이 지금 경유점에서 고른다 — 아래 둘은 참고용)
center_north = TR.wp_list(find(TR.type == 3, 1), 1);
center_east  = TR.wp_list(find(TR.type == 3, 1), 2);
u_ref = 1.0;      % 목표 속도 [m/s] — 반경 5 m 선회라 1.5 에서 낮춤
required_turns = loiter_turns;
use_schedule = 0;       % 0 = 위 설정 그대로

%% 제어기 게인 및 포화
Kp_x = 0.4;     Kp_y = 0.4;        % 위치 P (외부루프) [ (m/s) / m ]
Kp_psi = 400;   Kd_psi = 200;      % 헤딩 P-D 요각속도 되먹임

Kp_u   = 300;   Ki_u   = 100;      % 서지 PI (u 되먹임)
Kp_v = 300;     Ki_v = 100;        % 스웨이 PI

u_max = 1.5;    v_max = 0.6;       % 외부루프 속도 지령 포화 [m/s]

Kb   = Ki_u / Kp_u;     % anti-windup 되감기 이득 [1/s]

%% 치수 및 최종 힘 포화
half_beam = 1.027135;   % 후방 2추진기 좌우 반폭 [m]
F_max     = 500;        % 추력 포화 [N]
F_plugin_max = 2353.53383667818;    % [N] 추진기 하나당 (URDF 값 그대로)

l_bow     = 0.75;       % 선수추진기의 x 위치 [m] (무게중심에서 앞으로)
F_bow_max = 250;        % 선수추진기 추력 포화 [N]
bow_on    = 1;

alloc_prm = [half_beam; l_bow; F_max; F_bow_max];

k_prop = 1000 * 0.004422 * 0.2^4;   % 0.0070752 [N/(rad/s)^2]
n_max  = sqrt(F_max / k_prop);
tau_n  = 0.30;

%% 위치 및 시간 관련

% 해양누리공원
lat0_tp = 35.1862095;   % [deg]  가제보 ENU 원점 (동 0 · 북 0) 의 위도
lon0_tp = 128.5665903;  % [deg]  경도

oa_timeout = 0.5;       % /vfh/command 를 몇 초 못 받으면 LOS 로 되돌릴 것인가 [s]
Ts_ctrl = 0.05;

psi_init = 0;           % 출발선에서 북향
x0 = [0.1; 0; 0; TR.wp_list(1,1); TR.wp_list(1,2); psi_init];     % [u v r N E psi]'

origin_north = 0;       % 해양누리 월드는 원점을 빼지 않는다 (시드니는 162 / -532 였다)
origin_east = 0;

%% 임무 — 도킹 (Guidance/TaskRef 가 TR.task_q 로 받는다. 순서가 곧 q(1..16))
%  mode 1·2 자리(hold·sway)는 이 모델에서 안 쓴다 — 위치유지는 waypoints 의 '위치유지' 점이 맡는다
hold_north =  8.0;  hold_east =  3.0;  hold_deg = 0;
sway_north = -11.0; sway_east = -22.0; sway_deg = -90;

%  선석 — 베이 한가운데 북 26.0. 선수를 동(90°)으로 두면 좌현이 북(부두) → berth_side = +1
%  접근점 = 선석에서 남쪽으로 L_app → 북 18.0
dock_north = 26.0;   dock_east = dock_e;   dock_deg = 90;
berth_side = +1;
L_app      = 8.0;
R_dock     = 1.5;
R_stop     = 1.0;
dock_on    = 1;
R_brake    = 8;
U_berth    = 0.2;

TR.task_q = [ hold_north;  hold_east;  deg2rad(hold_deg);
           sway_north;  sway_east;  deg2rad(sway_deg);
           dock_north;  dock_east;  deg2rad(dock_deg);
           R_dock;      L_app;      berth_side;      R_stop;
           dock_on;     R_brake;    U_berth ];

%% GCS — TP_gcs.m (강의자료 TP_manual 의 GCS 창, 이 폴더에 복사)
%  모델의 GCS 블록이 매 제어 주기 부르고, InitFcn(gcs_init) 이 Run 직전에 창을 세운다
gcs_on        = 1;      % 0 = 창을 안 띄운다
animate_every = 0.5;    % 다시 그리는 간격 [s]
hold_radius   = 5.0;    % 위치유지 판정 반경 [m]
hold_speed    = 0.1;    % 위치유지로 보는 속력 상한 [m/s]
hold_time     = 5.0;    % 위치유지로 인정하는 시간 [s] (차트의 hold_wait 과 다르다)
