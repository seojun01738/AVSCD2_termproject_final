# mission.launch.py — 해양누리 미션에 필요한 WSL 쪽을 한 번에 띄운다 (haeyang_mission 패키지)
#
#   띄우는 것
#     1) Gazebo 월드 + 배 + ros_gz_bridge   course/TP_haeyang/haeyang.launch.py 를 Include
#     2) 회피 노드   cloud_to_scan.py (이 패키지) · course/W09 ca_bridge · vfh_avoider (· ca_viz)
#   강의자료 파일은 모두 이 패키지의 course/ 에 복사해 두었다 (~/Capstone-Design 을 읽지 않음).
#   배 URDF 는 처음 한 번 course/TP_vrx_lite/make_wamv_term.sh 가 generated/ 에 만든다.
#     3) 인지 노드   gate_cam.py · dock_cam.py (이 패키지)
#   2) 3) 은 라이다 · 카메라 토픽이 나온 뒤에 띄운다 (wait_sensors 가 끝나면).
#
#   Simulink 는 Windows 라 여기서 못 띄운다. 순서
#     0) wsl --shutdown   1) MATLAB 에서 모델 열기   2) 이 launch
#     3) 배 풀기 (release:=true 면 센서가 뜬 뒤 자동)   4) Simulink 실행
#
#   쓰는 법 (scripts/run_mission.sh 가 환경을 잡고 부른다)
#     bash scripts/run_mission.sh target:="red triangle" viz:=true show:=true
#   colcon 으로 빌드했으면
#     ros2 launch haeyang_mission mission.launch.py target:="red triangle"
#
#   인자
#     grade        lite · ultralite · full                       (lite)
#     mode         gui · headless                                (gui)
#     target       도킹 지정 표식 "색 모양"                        (red triangle)
#     red_right    true = 북진할 때 빨강이 우현                    (true)
#     show         true = gate_cam · dock_cam 탐지 화면 창         (false)
#     save_dir     탐지 그림을 남길 폴더, 비우면 안 남김           ('')
#     viz          true = ca_viz 창                               (false)
#     ca_margin    회피기 keep-out 여유 [m], 2.0 보다 키우지 말 것 (2.0)
#     raw_scan     true = 회피기에 원래 /scan 한 고리를 넣음        (false)
#     release      true = 센서가 뜨면 배를 바로 풀어 줌            (false)
#     gui_config   가제보 창 설정 파일 (녹화 때 course/W06_vrx_lite/gui_shot.config)  ('')
#     x · y · yaw  배를 띄울 자리                                  (0, -32, 1.5708)

import os
import subprocess

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

#  파일 자리 — 소스 폴더에서 바로 띄울 때와 colcon 설치(share/haeyang_mission) 때 모양이 같다
HERE = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.dirname(HERE)
COURSE = os.path.join(PKG, 'course')                      # 강의자료에서 복사해 온 것
TP_HAEYANG = os.path.join(COURSE, 'TP_haeyang')
TP_LITE = os.path.join(COURSE, 'TP_vrx_lite')
W06_LAYOUT = os.path.join(COURSE, 'W06_vrx_lite', 'wamv_bow_thrusters.xacro')
W09_BIN = os.path.join(COURSE, 'W09_vrx_lite', 'bin')
GEN = os.path.join(PKG, 'generated')                      # 만들어 쓰는 것 (URDF — 절대경로가 박혀 저장소에 안 넣음)
NODES = os.path.join(PKG, 'haeyang_mission')
PERCEP = NODES
ROS_CA = NODES

SCAN = '/wamv/sensors/lidars/lidar_wamv_sensor/scan'
CAM = '/wamv/sensors/cameras/front_camera_sensor/image_raw'

ARGS = [('grade', 'lite'), ('mode', 'gui'), ('target', 'red triangle'), ('red_right', 'true'),
        ('show', 'false'), ('save_dir', ''), ('viz', 'false'), ('ca_margin', '2.0'),
        ('raw_scan', 'false'), ('release', 'false'), ('gui_config', ''),
        ('x', '0.0'), ('y', '-32.0'), ('yaw', '1.5708')]


def _true(v):
    return str(v).strip().lower() in ('1', 'true', 'yes', 'on')


def setup(context, *args, **kwargs):
    a = {k: LaunchConfiguration(k).perform(context) for k, _ in ARGS}
    grade, mode = a['grade'], a['mode']
    out = []

    # ---- 남아 있던 우리 노드를 먼저 끈다 (전에 Ctrl+C 없이 창을 닫았을 때)
    subprocess.run(['pkill', '-9', '-f',
                    r'W09_vrx_lite/bin/(ca_viz|ca_bridge|vfh_avoider)|(ros_ca|ros_percep|haeyang_mission)/(cloud_to_scan|gate_cam|dock_cam).py'],
                   check=False)

    # ---- 1) 월드 · 배 — 둘 다 이 패키지 것
    world = os.path.join(TP_HAEYANG, 'haeyangnuri')          # 확장자 없이 — launch 가 .sdf 를 붙인다
    urdf = os.path.join(GEN, f'wamv_term_{grade}.urdf')
    if not os.path.isfile(urdf):
        env = dict(os.environ, LAYOUT=W06_LAYOUT, OUT=urdf)
        subprocess.run(['bash', os.path.join(TP_LITE, 'make_wamv_term.sh'), grade], check=True, env=env)
    with open(urdf, encoding='utf-8') as f:
        u = f.read()
    has_render_sensor = any(t in u for t in ('type="camera"', 'type="gpu_ray"', 'type="gpu_lidar"'))
    gz = '--render-engine-server ogre --render-engine-gui ogre' if has_render_sensor else '--render-engine-gui ogre'
    sim_args = {'world': world, 'urdf': urdf, 'x': a['x'], 'y': a['y'], 'yaw': a['yaw']}
    if mode == 'headless':
        sim_args['headless'] = 'true'
        #  창 없이 서버만 — 카메라 · 라이다는 서버가 그린다. 엔진을 ogre 로 주지 않으면
        #  WSL(llvmpipe) 에서 ogre2 가 못 떠서 센서 토픽이 아예 안 나온다 (2026-12-14 확인)
        if has_render_sensor:
            sim_args['extra_gz_args'] = '--render-engine-server ogre'
    else:
        #  녹화용 — 패널 없는 창 설정 (course/W06_vrx_lite/gui_shot.config, 녹화_지침 4-1 의 shot 모드)
        sim_args['extra_gz_args'] = gz + (f' --gui-config {a["gui_config"]}' if a['gui_config'] else '')
    out.append(LogInfo(msg=f'[mission] 월드 {world}.sdf  배 {urdf}  자리 ({a["x"]}, {a["y"]}, {a["yaw"]})  모드 {mode}'))
    out.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(TP_HAEYANG, 'haeyang.launch.py')),
        launch_arguments=sim_args.items()))

    # ---- 센서 토픽이 나올 때까지 기다리는 프로세스 — 끝나면 2) 3) 을 띄운다
    wait = ExecuteProcess(
        name='wait_sensors',
        cmd=['bash', '-c',
             f'for i in $(seq 1 150); do t=$(ros2 topic list 2>/dev/null); '
             f'echo "$t" | grep -q "^{SCAN}$" && echo "$t" | grep -q "^{CAM}$" && exit 0; sleep 2; done; '
             f'echo "[mission] 5 분이 지나도 센서 토픽이 안 보임"; exit 1'],
        output='screen')
    out.append(wait)

    after = []
    # ---- 2) 회피 노드
    vfh = [os.path.join(W09_BIN, 'vfh_avoider'), '--ros-args', '-p', f'robot.safety_margin_m:={a["ca_margin"]}']
    if not _true(a['raw_scan']):
        after.append(ExecuteProcess(name='cloud_to_scan', cmd=['python3', os.path.join(ROS_CA, 'cloud_to_scan.py')], output='screen'))
        vfh += ['-r', f'{SCAN}:={SCAN}_obs']
    after.append(ExecuteProcess(name='ca_bridge', cmd=[os.path.join(W09_BIN, 'ca_bridge')], output='screen'))
    after.append(ExecuteProcess(name='vfh_avoider', cmd=vfh, output='screen'))
    if _true(a['viz']):
        after.append(ExecuteProcess(name='ca_viz', cmd=[os.path.join(W09_BIN, 'ca_viz')], output='screen',
                                    sigterm_timeout='2'))   # 창 프로그램이라 SIGINT 에 늦게 꺼짐

    # ---- 3) 인지 노드
    tc, ts = (a['target'].split() + ['', ''])[:2]
    g_extra, d_extra = [], []
    if _true(a['show']):
        g_extra.append('--show'); d_extra.append('--show')
    if a['save_dir']:
        g_extra += ['--save-dir', os.path.join(a['save_dir'], 'gate'), '--save-every', '15']
        d_extra += ['--save-dir', os.path.join(a['save_dir'], 'dock'), '--save-every', '30']
    rr = 'true' if _true(a['red_right']) else 'false'
    after.append(ExecuteProcess(name='gate_cam', output='screen',
                                cmd=['python3', os.path.join(PERCEP, 'gate_cam.py')] + g_extra + ['--ros-args', '-p', f'red_right:={rr}']))
    after.append(ExecuteProcess(name='dock_cam', output='screen',
                                cmd=['python3', os.path.join(PERCEP, 'dock_cam.py')] + d_extra +
                                    ['--ros-args', '-p', f'target_color:={tc}', '-p', f'target_shape:={ts}']))

    # ---- 배 풀기 (선택)
    if _true(a['release']):
        after.append(ExecuteProcess(name='release', output='screen',
                                    cmd=['gz', 'topic', '-t', '/vrx/release', '-m', 'gz.msgs.Empty', '-p', '']))
        rel_msg = '배를 풀었음'
    else:
        rel_msg = "배 풀기: gz topic -t /vrx/release -m gz.msgs.Empty -p ''  (Simulink 실행 직전에)"

    out.append(RegisterEventHandler(OnProcessExit(
        target_action=wait,
        on_exit=lambda event, ctx: (
            [LogInfo(msg='[mission] 센서 토픽 확인 — 회피 · 인지 노드를 띄운다'),
             LogInfo(msg=f'[mission] 도킹 지정 표식: {tc} {ts}   keep-out {a["ca_margin"]} m   {rel_msg}')] + after
            if event.returncode == 0 else
            [LogInfo(msg='[mission] 센서가 안 떠서 회피 · 인지 노드를 띄우지 않음')]))))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS] + [OpaqueFunction(function=setup)])
