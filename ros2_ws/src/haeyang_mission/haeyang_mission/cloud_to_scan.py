#!/usr/bin/env python3
"""cloud_to_scan.py — 16층 라이다 점군을 회피기용 LaserScan 한 장으로 접는다.

왜 필요한가
    vfh_avoider 는 .../lidar_wamv_sensor/scan (한 고리) 을 본다. 해양누리 월드의
    차단벽(윗면 1.2 m)·돔(1.35 m)은 라이다(수면 위 약 1.8 m)보다 낮아서 그 한 고리에
    잡히지 않는다 (2026-12-03 실측: 벽에 닿아 있는데 /scan 앞쪽 최소 8.5 m).
    아래쪽 고리들에는 잡히므로 16층 전부에서 '수면 위 · 선체 밖' 점만 골라
    방위각마다 가장 가까운 거리를 낸다.

    입력  /wamv/sensors/lidars/lidar_wamv_sensor/points   (PointCloud2, 라이다 좌표)
    출력  /wamv/sensors/lidars/lidar_wamv_sensor/scan_obs (LaserScan, 같은 좌표·같은 꼴)

    회피기는 고치지 않고 --ros-args -r 로 입력 토픽만 바꿔 준다 (run_ca_haeyang.sh).

거르는 것
    z (라이다 기준, 위 +)  :  Z_MIN 보다 낮으면 수면 반사, Z_MAX 보다 높으면 버림
        라이다는 수면 위 약 1.8 m → 수면은 z ≈ -1.8.  차단벽 윗면 1.2 m → z ≈ -0.6
    선체 사각형 안 (라이다 기준 x -3.2 ~ 1.8, |y| < 1.35) 은 자기 배라 버림
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

SRC = '/wamv/sensors/lidars/lidar_wamv_sensor/points'
DST = '/wamv/sensors/lidars/lidar_wamv_sensor/scan_obs'


class CloudToScan(Node):
    def __init__(self):
        super().__init__('cloud_to_scan')
        self.z_min = self.declare_parameter('z_min', -1.45).value
        self.z_max = self.declare_parameter('z_max', 1.0).value
        self.n_bins = int(self.declare_parameter('bins', 440).value)
        self.r_max = self.declare_parameter('range_max', 40.0).value
        self.pub = self.create_publisher(LaserScan, DST, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, SRC, self.cb, qos_profile_sensor_data)
        self.n = 0
        self.get_logger().info(f'{SRC} -> {DST}   z {self.z_min}..{self.z_max} m, {self.n_bins} bins')

    def cb(self, msg):
        a = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if a.size == 0:
            return
        x = np.asarray(a['x'], dtype=np.float64)
        y = np.asarray(a['y'], dtype=np.float64)
        z = np.asarray(a['z'], dtype=np.float64)
        r = np.hypot(x, y)
        keep = np.isfinite(r) & (r > 0.3) & (r < self.r_max) & (z > self.z_min) & (z < self.z_max)
        hull = (x > -3.2) & (x < 1.8) & (np.abs(y) < 1.35)
        keep &= ~hull
        inc = 2 * math.pi / self.n_bins
        ranges = np.full(self.n_bins, np.inf, dtype=np.float32)
        if keep.any():
            idx = ((np.arctan2(y[keep], x[keep]) + math.pi) / inc).astype(int) % self.n_bins
            np.minimum.at(ranges, idx, r[keep].astype(np.float32))
        s = LaserScan()
        s.header = msg.header
        s.angle_min = -math.pi
        s.angle_max = math.pi - inc
        s.angle_increment = inc
        s.time_increment = 0.0
        s.scan_time = 0.1
        s.range_min = 0.3
        s.range_max = float(self.r_max)
        s.ranges = ranges.tolist()
        self.pub.publish(s)
        self.n += 1
        if self.n % 100 == 1:
            fin = ranges[np.isfinite(ranges)]
            self.get_logger().info(f'scan #{self.n}: {fin.size} bins hit, nearest {fin.min() if fin.size else float("nan"):.2f} m')


def main():
    rclpy.init()
    n = CloudToScan()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
