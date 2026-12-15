#!/usr/bin/env python3
"""percep_common.py — gate_cam.py · dock_cam.py 가 함께 쓰는 토막

색 문턱값은 TP_vrx_lite/tp_percep.py 의 값을 그대로 가져왔다 (원본은 건드리지 않음).
cv_bridge 없이 numpy 로 영상을 푼다 — 의존성을 줄이려고.

좌표 약속
  화면   u 오른쪽 +, v 아래 +
  상대방위 b  선수 기준, 우현 + [rad]
  NED   psi 북 0, 시계 +      ENU  yaw 동 0, 반시계 +     psi = pi/2 - yaw
"""
import math

import cv2
import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
ODOM = '/wamv/sensors/position/ground_truth_odometry'
GPS = '/wamv/sensors/gps/gps/fix'

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)

COLORS = {
    'red':    [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'green':  [((40, 60, 40), (85, 255, 255))],
    'yellow': [((22, 90, 90), (34, 255, 255))],
    'blue':   [((100, 90, 50), (130, 255, 255))],
    'orange': [((11, 120, 120), (21, 255, 255))],
}
DRAW = {'red': (40, 40, 230), 'green': (60, 200, 60), 'yellow': (40, 220, 230),
        'blue': (230, 120, 40), 'orange': (40, 150, 255), 'white': (240, 240, 240)}


def img_to_bgr(msg):
    a = np.frombuffer(msg.data, np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        a = a.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a.copy()
    if msg.encoding in ('rgba8', 'bgra8'):
        a = a.reshape(msg.height, msg.step)[:, :msg.width * 4].reshape(msg.height, msg.width, 4)
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR if msg.encoding == 'rgba8' else cv2.COLOR_BGRA2BGR)
    raise ValueError('encoding ' + msg.encoding)


def color_mask(hsv, color):
    m = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in COLORS[color]:
        m |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    return m


def blobs(mask, min_area=20):
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        out.append({'u': x + w / 2.0, 'v': y + h / 2.0, 'x': x, 'y': y, 'w': w, 'h': h,
                    'area': a, 'fill': a / float(w * h), 'cnt': c})
    out.sort(key=lambda b: -b['area'])
    return out


def shape_of(b):
    """삼각형 · 네모 · 원형. 꼭짓점 수 + 채움률 (tp_percep.shape_of 와 같은 생각, 문턱만 조금 다름)."""
    c = b['cnt']
    peri = cv2.arcLength(c, True)
    if peri <= 0:
        return 'unknown'
    n = len(cv2.approxPolyDP(c, 0.04 * peri, True))
    f = b['fill']
    if n == 3 or f < 0.62:
        return 'triangle'
    if n == 4 and f > 0.82:
        return 'square'
    if f > 0.68:
        return 'circle'
    return 'unknown'


def yaw_from_quat(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ssa(a):
    return math.atan2(math.sin(a), math.cos(a))
