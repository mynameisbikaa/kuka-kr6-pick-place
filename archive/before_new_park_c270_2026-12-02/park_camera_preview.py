#!/usr/bin/env python3
"""Live view of one or more cameras for setting a new park (observation)
pose and checking a second camera.

Per camera: image with a centre cross, the ArUco markers it sees (with
their IDs), and -- from 4+ markers -- the camera tilt from straight down,
its height, which way the image is turned on the table (so an upside-down
camera is fine) and where on the table the image centre lands.

Only the wrist C310 has calibrated intrinsics; other cameras are shown
without undistortion, so their tilt/height are rough (marker IDs and the
table position are still right to a few mm).

Keys (in any window):  s = save raw frames of all cameras   q / Esc = quit
Usage: ~/kuka_venv/bin/python park_camera_preview.py [device ...]
"""
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from kuka_ros2_demo.camera_geometry import (  # noqa: E402
    CAMERA_MATRIX, DIST_COEFFS, new_camera_matrix, MARKER_POINTS_MM,
)

WRIST = '/dev/v4l/by-id/usb-046d_081b_302A0310-video-index0'   # C310
SECOND = '/dev/v4l/by-id/usb-046d_0825_22A4D010-video-index0'  # C270
DEVS = sys.argv[1:] or [WRIST, SECOND]
OUT_DIR = os.path.dirname(os.path.abspath(__file__))
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)
DETECTOR = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())


def camera_pose(H, k):
    """Camera tilt from vertical (deg) and centre (mm) from a pixel->table H."""
    m = np.linalg.inv(k) @ np.linalg.inv(H)
    lam = 1.0 / np.linalg.norm(m[:, 0])
    if m[2, 2] * lam < 0:
        lam = -lam
    r1, r2, t = m[:, 0] * lam, m[:, 1] * lam, m[:, 2] * lam
    r = np.column_stack([r1, r2, np.cross(r1, r2)])
    u, _, vt = np.linalg.svd(r)
    r = u @ vt
    axis = r.T @ np.array([0.0, 0.0, 1.0])   # optical axis in table frame
    tilt = np.degrees(np.arccos(min(1.0, abs(axis[2]))))
    c = -r.T @ t
    return tilt, c


def open_cam(dev):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    # MJPG: two webcams at raw YUYV can exceed the USB bandwidth.
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def process(raw, calibrated):
    h, w = raw.shape[:2]
    if calibrated:
        k = new_camera_matrix(w, h)
        img = cv2.undistort(raw, CAMERA_MATRIX, DIST_COEFFS, None, k)
    else:
        f = 0.9 * w   # rough webcam focal length, only for tilt/height
        k = np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1.0]])
        img = raw.copy()
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = DETECTOR.detectMarkers(gray)
    src, dst, seen = [], [], []
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(img, corners, ids)
        for c, mid in zip(corners, ids.flatten().tolist()):
            seen.append(mid)
            u, v = c[0].mean(axis=0)
            cv2.putText(img, str(mid), (int(u) - 8, int(v) + 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4)
            cv2.putText(img, str(mid), (int(u) - 8, int(v) + 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
            if mid in MARKER_POINTS_MM:
                src.append((u, v))
                dst.append(MARKER_POINTS_MM[mid])
    lines = [f'markers: {sorted(seen)}']
    if len(src) >= 4:
        H, _ = cv2.findHomography(np.array(src), np.array(dst), cv2.RANSAC, 15.0)
        if H is not None:
            tilt, c = camera_pose(H, k)
            def tab(u, v):
                p = H @ np.array([u, v, 1.0])
                return p[:2] / p[2]
            cx, cy = tab(w / 2.0, h / 2.0)
            # Image "up" direction on the table: shows a turned/flipped camera.
            up = tab(w / 2.0, h / 2.0 - 50) - np.array([cx, cy])
            up_deg = np.degrees(np.arctan2(up[1], up[0]))
            mark = '' if calibrated else ' (rough)'
            lines.append(f'tilt from vertical: {tilt:.1f} deg{mark}')
            lines.append(f'camera above table: {c[2]:.0f} mm{mark}')
            lines.append(f'image centre on table: X={cx:.0f} Y={cy:.0f} mm')
            lines.append(f'image up points to: {up_deg:.0f} deg (0 = +X)')
    else:
        lines.append('need 4+ known markers for position/tilt')
    cv2.line(img, (w // 2 - 25, h // 2), (w // 2 + 25, h // 2), (0, 0, 255), 1)
    cv2.line(img, (w // 2, h // 2 - 25), (w // 2, h // 2 + 25), (0, 0, 255), 1)
    for i, t in enumerate(lines):
        cv2.putText(img, t, (10, 25 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(img, t, (10, 25 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
    return img


def main():
    cams = []
    for i, dev in enumerate(DEVS):
        cap = open_cam(dev)
        if not cap.isOpened():
            print(f'Cannot open camera {dev} (is detect_node/vision_node using it?)')
            continue
        name = 'wrist' if dev == WRIST else ('second' if dev == SECOND else f'cam{i}')
        win = f'{name} camera  (s = save, q = quit)'
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win, 800, 600)
        cams.append(dict(cap=cap, name=name, win=win, calibrated=(dev == WRIST), raw=None))
    if not cams:
        return 1
    while True:
        for cam in cams:
            ok, raw = cam['cap'].read()
            if ok:
                cam['raw'] = raw
                cv2.imshow(cam['win'], process(raw, cam['calibrated']))
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            break
        if key == ord('s'):
            stamp = time.strftime('%Y%m%d_%H%M%S')
            for cam in cams:
                if cam['raw'] is not None:
                    path = os.path.join(OUT_DIR, f"park_frame_{cam['name']}_{stamp}.png")
                    cv2.imwrite(path, cam['raw'])
                    print(f'saved {path}', flush=True)
    for cam in cams:
        cam['cap'].release()
    cv2.destroyAllWindows()
    return 0


if __name__ == '__main__':
    sys.exit(main())
