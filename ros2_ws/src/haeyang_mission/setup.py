from glob import glob
from setuptools import setup

PKG = 'haeyang_mission'

setup(
    name=PKG,
    version='1.0.0',
    packages=[PKG],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PKG]),
        ('share/' + PKG, ['package.xml']),
        ('share/' + PKG + '/launch', glob('launch/*.py')),
        # launch 는 노드를 파일 경로로 띄운다 — 소스 폴더와 같은 모양으로 share 에도 둔다
        ('share/' + PKG + '/' + PKG, glob(PKG + '/*.py')),
        # 강의자료에서 복사해 온 월드 · 배 · 회피기 (course/ 모양 그대로)
        ('share/' + PKG + '/course/TP_haeyang', glob('course/TP_haeyang/*')),
        ('share/' + PKG + '/course/TP_vrx_lite', glob('course/TP_vrx_lite/*')),
        ('share/' + PKG + '/course/W06_vrx_lite', glob('course/W06_vrx_lite/*')),
        ('share/' + PKG + '/course/W09_vrx_lite/bin', glob('course/W09_vrx_lite/bin/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sjhan',
    description='AVSCD2 haeyangnuri mission: perception + collision-avoidance helpers + launch',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gate_cam = haeyang_mission.gate_cam:main',
            'dock_cam = haeyang_mission.dock_cam:main',
            'cloud_to_scan = haeyang_mission.cloud_to_scan:main',
        ],
    },
)
