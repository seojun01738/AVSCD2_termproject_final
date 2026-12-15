#!/usr/bin/env python3
"""gate_cam.py — 항로추종 게이트(빨강·초록 부표 한 쌍)를 카메라로 찾아 통과 방위를 낸다.

  입력  카메라 영상 · camera_info · GPS(위치) · 참값 오도메트리(선수각만)
  출력  /percep/gate      geometry_msgs/Point
          x = 1 이면 게이트 한 쌍을 찾음, 0 이면 못 찾음
          y = 게이트 중심으로 가는 절대 선수각 psi [rad, NED: 북 0, 시계 +]
          z = 게이트까지 추정 거리 [m]
        /percep/gate_pos  geometry_msgs/Point   x = 동, y = 북 (추정 게이트 중심, 월드 ENU), z = ok
                          — 기록·확인용. Simulink 는 /percep/gate 만 쓴다

  하는 일
    1) 빨강·초록 덩어리를 찾는다. 수평선보다 위에 뜬 것(도킹 표식 등)은 버린다
    2) 부표 지름(1.5 m)과 화면 폭으로 거리를 잰다    d = fx * D / w
    3) 짝을 맞춘다 — 초록이 왼쪽·빨강이 오른쪽(red_right=True), 두 거리가 비슷하고,
       둘 사이 실제 간격이 게이트 폭(9 m) 근처인 쌍만. 그중 **가장 가까운 쌍**이 지금 게이트
    4) 두 부표를 선체 좌표로 놓고 가운데 점의 방위를 낸다 (방위 평균보다 정확)
"""
import argparse
import math
import os

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, NavSatFix

try:                                   # 경로로 바로 띄울 때 (launch 기본)
    import percep_common as pc
except ImportError:                    # colcon 으로 설치해 ros2 run 으로 띄울 때
    from haeyang_mission import percep_common as pc


class GateCam(Node):
    def __init__(self, a):
        super().__init__('gate_cam')
        self.red_right = self.declare_parameter('red_right', True).value
        self.D = self.declare_parameter('buoy_diameter', 1.5).value
        self.W = self.declare_parameter('gate_width', 9.0).value
        self.cam_x = self.declare_parameter('cam_x', 1.0).value
        self.max_d = self.declare_parameter('max_range', 30.0).value
        self.save_dir = a.save_dir
        self.save_every = a.save_every
        self.once = a.once
        self.show = a.show
        self.K = None
        self.odom = None
        self.ned_n = self.ned_e = None          # GPS 로 구한 안테나 자리 [m]
        self.n = 0
        self.pub = self.create_publisher(Point, '/percep/gate', 10)
        self.pub_pos = self.create_publisher(Point, '/percep/gate_pos', 10)
        self.create_subscription(CameraInfo, pc.CAM_INFO, self.cb_info, pc.SENSOR_QOS)
        self.create_subscription(Odometry, pc.ODOM, self.cb_odom, pc.SENSOR_QOS)
        self.create_subscription(NavSatFix, pc.GPS, self.cb_gps, pc.SENSOR_QOS)
        self.create_subscription(Image, pc.CAM_IMAGE, self.cb_img, pc.SENSOR_QOS)
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)
        self.get_logger().info('gate_cam ready  (red on %s)' % ('starboard' if self.red_right else 'port'))

    def cb_info(self, m):
        self.K = (m.k[0], m.k[2], m.k[5])

    def cb_odom(self, m):
        self.odom = m

    def cb_gps(self, m: NavSatFix):
        self.ned_n = (m.latitude - 35.1862095) * 6378137 * math.pi / 180
        self.ned_e = (m.longitude - 128.5665903) * 6378137 * math.pi / 180 * math.cos(math.radians(35.1862095))

    def detect(self, bgr, fx, cx, cy):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        found = {}
        Wimg = bgr.shape[1]
        for col in ('red', 'green'):
            #  이 색이 놓이는 쪽 — 게이트 열을 비스듬히 보면 먼 부표들이 가까운 부표 안쪽(화면 가운데 쪽)에
            #  겹쳐 한 덩어리가 된다. 그래서 가까운 부표는 덩어리의 **바깥쪽 끝**에 있다
            outer_left = (col == 'green') == self.red_right
            keep = []
            for b in pc.blobs(pc.color_mask(hsv, col), 15):
                if b['v'] < cy - 4:            # 수평선 위 — 부표가 아니다 (표식·먼 물체)
                    continue
                cut_l, cut_r = b['x'] <= 1, b['x'] + b['w'] >= Wimg - 1
                ar = b['w'] / float(b['h'])
                if not (cut_l or cut_r) and not (0.6 < ar < 6.0):
                    continue
                #  거리는 높이로 — 공은 폭 = 높이. 옆이 잘리거나 겹쳐도 높이는 가장 가까운 부표의 것
                d = fx * self.D / b['h']
                if d > self.max_d:
                    continue
                r = b['h'] / 2.0
                if cut_l:                      # 왼쪽 가장자리에 잘림 — 보이는 오른쪽 끝에서 반지름만큼
                    u = b['x'] + b['w'] - r
                elif cut_r:
                    u = b['x'] + r
                elif outer_left:               # 겹친 덩어리 — 가까운 부표는 바깥 끝
                    u = b['x'] + r
                else:
                    u = b['x'] + b['w'] - r
                b['u'] = u
                bb = math.atan2(u - cx, fx)               # 우현 +
                b.update(col=col, d=d, b=bb,
                         xb=self.cam_x + d, yb=d * (u - cx) / fx)     # d 는 광축 방향 깊이
                keep.append(b)
            found[col] = keep
        best = None
        for r in found['red']:
            for g in found['green']:
                if self.red_right and not (g['u'] < r['u']):
                    continue
                if (not self.red_right) and not (r['u'] < g['u']):
                    continue
                if not (0.6 < r['d'] / g['d'] < 1.65):
                    continue
                sep = math.hypot(r['xb'] - g['xb'], r['yb'] - g['yb'])
                if not (0.5 * self.W < sep < 1.5 * self.W):
                    continue
                dm = 0.5 * (r['d'] + g['d'])
                if best is None or dm < best[2]:
                    best = (r, g, dm)
        return found, best

    def cb_img(self, m):
        if self.K is None:
            return
        fx, cx, cy = self.K
        bgr = pc.img_to_bgr(m)
        found, best = self.detect(bgr, fx, cx, cy)
        out = Point()
        pos = Point()
        psi = None
        if self.odom is not None and self.ned_n is not None:
            o = self.odom.pose.pose
            psi = math.pi / 2 - pc.yaw_from_quat(o.orientation)     # NED · 오도메트리는 선수각만
            # GPS 안테나는 선체 중심 뒤 0.85 m — 선수 방향으로 0.85 m 옮겨 선체 중심으로
            pe = self.ned_e + 0.85 * math.sin(psi)
            pn = self.ned_n + 0.85 * math.cos(psi)
        if best is not None and psi is not None:
            r, g, dm = best
            xc = 0.5 * (r['xb'] + g['xb'])
            yc = 0.5 * (r['yb'] + g['yb'])
            bc = math.atan2(yc, xc)
            out.x, out.y, out.z = 1.0, pc.ssa(psi + bc), math.hypot(xc, yc)
            pos.x = pe + xc * math.sin(psi) + yc * math.cos(psi)
            pos.y = pn + xc * math.cos(psi) - yc * math.sin(psi)
            pos.z = 1.0
        self.pub.publish(out)
        self.pub_pos.publish(pos)
        self.n += 1
        if self.show or (self.save_dir and (self.once or self.n % self.save_every == 0)):
            img = self.draw(bgr, found, best, out, cx, cy)
            if self.save_dir and (self.once or self.n % self.save_every == 0):
                cv2.imwrite(os.path.join(self.save_dir, 'gate_%05d.png' % self.n), img)
            if self.show:
                cv2.imshow('gate_cam', cv2.resize(img, None, fx=1.5, fy=1.5))
                cv2.waitKey(1)
        if self.n % 50 == 1 or self.once:
            self.get_logger().info('frame %d: red %d green %d  pair %s  psi_gate %.1f deg  d %.1f m  pos E %.1f N %.1f'
                                   % (self.n, len(found['red']), len(found['green']),
                                      'yes' if best else 'no', math.degrees(out.y), out.z, pos.x, pos.y))
        if self.once:
            raise SystemExit

    def draw(self, bgr, found, best, out, cx, cy):
        img = bgr.copy()
        h, w = img.shape[:2]
        cv2.line(img, (0, int(cy)), (w, int(cy)), (120, 120, 120), 1)
        for col in ('red', 'green'):
            for b in found[col]:
                cv2.rectangle(img, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), pc.DRAW[col], 1)
                cv2.putText(img, '%.0fm' % b['d'], (b['x'], b['y'] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.35, pc.DRAW[col], 1)
        if best:
            r, g, _ = best
            for b in (r, g):
                cv2.rectangle(img, (b['x'] - 2, b['y'] - 2), (b['x'] + b['w'] + 2, b['y'] + b['h'] + 2), (255, 255, 255), 2)
            uc = int(0.5 * (r['u'] + g['u']))
            cv2.line(img, (uc, 0), (uc, h), (255, 255, 0), 1)
        txt = 'GATE %s  psi %.0f deg  d %.1f m' % ('OK' if out.x > 0.5 else '--', math.degrees(out.y), out.z)
        cv2.putText(img, txt, (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--save-dir', default='')
    ap.add_argument('--save-every', type=int, default=20)
    ap.add_argument('--once', action='store_true')
    ap.add_argument('--show', action='store_true', help='탐지 결과를 실시간 창으로 띄운다')
    a, rest = ap.parse_known_args()
    rclpy.init(args=rest)
    n = GateCam(a)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
