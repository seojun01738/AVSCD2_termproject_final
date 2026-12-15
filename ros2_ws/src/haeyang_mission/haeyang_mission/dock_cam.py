#!/usr/bin/env python3
"""dock_cam.py — 도킹 표식(색 × 모양)을 카메라로 읽어 지정 표식이 걸린 베이를 고른다.

  입력  카메라 영상 · camera_info · GPS(위치) · 참값 오도메트리(선수각만)
  출력  /percep/dock   geometry_msgs/Point
          x = 1 이면 지정 표식의 베이를 정했음 (표가 충분히 모임), 0 이면 아직
          y = 고른 베이 중심의 동 좌표 [m, 월드 ENU x]
          z = 그 베이가 받은 표 수
  파라미터
    target_color  red · green · blue · orange · yellow     (기본 red)
    target_shape  triangle · circle · square               (기본 triangle)
    bay_east      베이 중심 동 좌표 목록 (기본 -8.6, 0, 8.6)

  하는 일
    1) 수평선 위쪽에서 다섯 색의 덩어리를 찾는다 (표식 중심 높이 3.0 m > 카메라 1.5 m)
    2) 둘레가 **흰 판**인 덩어리만 표식으로 본다 — 도크 벽(파랑)·바다·하늘을 거른다
    3) 모양을 판정하고, 표식 크기(1.0 m)로 거리를 재어 월드 동 좌표를 낸다
    4) 그 동 좌표에 가장 가까운 베이에 (색, 모양) 표를 하나 준다
    5) 지정 (색, 모양) 의 표가 min_votes 이상이고 다른 베이보다 확실히 많으면 그 베이로 정한다
       — 한 프레임으로 정하지 않는 까닭 : 멀리서는 삼각형이 원으로 보이는 프레임이 섞인다
"""
import argparse
import math
import os
from collections import defaultdict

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

COLS = ('red', 'green', 'blue', 'orange', 'yellow')


class DockCam(Node):
    def __init__(self, a):
        super().__init__('dock_cam')
        self.t_col = self.declare_parameter('target_color', 'red').value
        self.t_shp = self.declare_parameter('target_shape', 'triangle').value
        self.bays = list(self.declare_parameter('bay_east', [-8.6, 0.0, 8.6]).value)
        self.sym = self.declare_parameter('symbol_size', 1.0).value
        self.cam_x = self.declare_parameter('cam_x', 1.0).value
        self.min_votes = int(self.declare_parameter('min_votes', 15).value)
        self.max_d = self.declare_parameter('max_range', 25.0).value
        self.save_dir, self.save_every, self.once, self.show = a.save_dir, a.save_every, a.once, a.show
        self.K, self.odom, self.n = None, None, 0
        self.ned_n = self.ned_e = None          # GPS 로 구한 안테나 자리 [m]
        self.votes = defaultdict(lambda: defaultdict(int))     # votes[bay][(col,shape)]
        self.pub = self.create_publisher(Point, '/percep/dock', 10)
        self.create_subscription(CameraInfo, pc.CAM_INFO, self.cb_info, pc.SENSOR_QOS)
        self.create_subscription(Odometry, pc.ODOM, self.cb_odom, pc.SENSOR_QOS)
        self.create_subscription(Image, pc.CAM_IMAGE, self.cb_img, pc.SENSOR_QOS)
        self.create_subscription(NavSatFix, pc.GPS, self.cb_gps, pc.SENSOR_QOS)
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)
        self.get_logger().info('dock_cam ready  target = %s %s,  bays %s' % (self.t_col, self.t_shp, self.bays))

    def cb_info(self, m):
        self.K = (m.k[0], m.k[2], m.k[5])

    def cb_odom(self, m):
        self.odom = m

    def cb_gps(self, m:NavSatFix):
        self.ned_n = (m.latitude - 35.1862095) * 6378137 * math.pi / 180
        self.ned_e = (m.longitude - 128.5665903) * 6378137 * math.pi / 180 * math.cos(math.radians(35.1862095))

    def detect(self, bgr, fx, cx, cy):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        H, W = hsv.shape[:2]
        white = cv2.inRange(hsv, np.array((0, 0, 165), np.uint8), np.array((179, 55, 255), np.uint8))
        out = []
        for col in COLS:
            for b in pc.blobs(pc.color_mask(hsv, col), 12):
                if b['v'] > cy - 6 or b['w'] > 0.15 * W or b['h'] > 0.3 * H:
                    continue
                ar = b['w'] / float(b['h'])
                if not (0.4 < ar < 2.5):
                    continue
                #  둘레 띠(덩어리 크기의 0.35 배 바깥)가 흰 판인가
                px, py = int(0.35 * b['w']) + 2, int(0.35 * b['h']) + 2
                x0, y0 = max(b['x'] - px, 0), max(b['y'] - py, 0)
                x1, y1 = min(b['x'] + b['w'] + px, W), min(b['y'] + b['h'] + py, H)
                ring = white[y0:y1, x0:x1].astype(bool)
                inner = np.zeros_like(ring)
                inner[b['y'] - y0:b['y'] - y0 + b['h'], b['x'] - x0:b['x'] - x0 + b['w']] = True
                frac = ring[~inner].mean() if (~inner).any() else 0.0
                if frac < 0.35:
                    continue
                b.update(col=col, shape=pc.shape_of(b), white=frac)
                out.append(b)
        return out

    def cb_img(self, m):
        if self.K is None or self.odom is None or self.ned_n is None:
            return
        fx, cx, cy = self.K
        bgr = pc.img_to_bgr(m)
        syms = self.detect(bgr, fx, cx, cy)
        o = self.odom.pose.pose
        psi = math.pi / 2 - pc.yaw_from_quat(o.orientation)     # 오도메트리는 선수각만 쓴다
        # GPS 안테나는 선체 중심 뒤 0.85 m — 선수 방향으로 0.85 m 옮겨 선체 중심으로
        pe = self.ned_e + 0.85 * math.sin(psi)
        pn = self.ned_n + 0.85 * math.cos(psi)
        for s in syms:
            #  fx*크기/픽셀 은 광축 방향 깊이 — 앞 = 깊이, 옆 = 깊이 * (u-cx)/fx
            d = fx * self.sym / max(s['w'], s['h'])
            xb, yb = self.cam_x + d, d * (s['u'] - cx) / fx
            s['E'] = pe + xb * math.sin(psi) + yb * math.cos(psi)
            s['N'] = pn + xb * math.cos(psi) - yb * math.sin(psi)
            s['d'] = d
            k = int(np.argmin([abs(s['E'] - e) for e in self.bays]))
            s['bay'] = k if abs(s['E'] - self.bays[k]) < 3.5 else -1
            if d > self.max_d:                 # 멀면 표식이 몇 픽셀뿐 — 모양이 뭉개져 세모로 보인다
                s['bay'] = -1
            if s['bay'] >= 0 and s['shape'] != 'unknown':
                self.votes[k][(s['col'], s['shape'])] += 1
        # 지정 표식의 베이
        tgt = (self.t_col, self.t_shp)
        tv = [self.votes[k][tgt] for k in range(len(self.bays))]
        k_best = int(np.argmax(tv))
        second = sorted(tv)[-2] if len(tv) > 1 else 0
        ok = tv[k_best] >= self.min_votes and tv[k_best] >= 3 * max(second, 1)
        p = Point()
        p.x = 1.0 if ok else 0.0
        p.y = float(self.bays[k_best]) if ok else 0.0
        p.z = float(tv[k_best])
        self.pub.publish(p)
        self.n += 1
        if self.n % 30 == 1 or self.once:
            table = '  '.join('bay%d(E%+.1f): %s' % (k, self.bays[k],
                              ','.join('%s-%s:%d' % (c, s, v) for (c, s), v in sorted(self.votes[k].items(), key=lambda t: -t[1])[:2]) or '-')
                              for k in range(len(self.bays)))
            self.get_logger().info('frame %d  syms %d  target %s-%s -> %s   | %s'
                                   % (self.n, len(syms), self.t_col, self.t_shp,
                                      ('bay E%+.1f (%d votes)' % (p.y, p.z)) if ok else 'undecided', table))
        do_save = self.save_dir and (self.once or (syms and self.n % self.save_every == 0))
        if do_save or self.show:
            img = self.draw(bgr, syms, p, cy)
            if do_save:
                cv2.imwrite(os.path.join(self.save_dir, 'dock_%05d.png' % self.n), img)
            if self.show:
                cv2.imshow('dock_cam', cv2.resize(img, None, fx=1.5, fy=1.5))
                cv2.waitKey(1)
        if self.once:
            raise SystemExit

    def draw(self, bgr, syms, p, cy):
        img = bgr.copy()
        h, w = img.shape[:2]
        cv2.line(img, (0, int(cy)), (w, int(cy)), (120, 120, 120), 1)
        for s in syms:
            c = pc.DRAW[s['col']]
            cv2.rectangle(img, (s['x'], s['y']), (s['x'] + s['w'], s['y'] + s['h']), c, 2)
            cv2.putText(img, '%s %s' % (s['col'][:3].upper(), s['shape'][:3].upper()),
                        (s['x'] - 10, s['y'] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, c, 1, cv2.LINE_AA)
            cv2.putText(img, 'bay%d E%+.1f' % (s['bay'], s['E']), (s['x'] - 10, s['y'] - 3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1, cv2.LINE_AA)
        txt = 'target %s %s -> %s' % (self.t_col, self.t_shp,
                                     ('bay E%+.1f (%d)' % (p.y, p.z)) if p.x > 0.5 else 'undecided (%d)' % p.z)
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
    n = DockCam(a)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
