#!/usr/bin/env python3
"""
Stored (fallback) homography for the wrist camera's 1280x960 mode.

vision_detect_node re-solves the homography from the markers in every frame;
this file is only used when fewer than 6 markers are visible. Same method as
the live one: undistort with the 1280x960 intrinsics (camera_geometry.py),
marker centres -> MARKER_POINTS_MM, RANSAC.

Arm at PARK, vision nodes stopped (or pass a saved 1280x960 park frame):
    python3 solve_homography_hd.py                 # grabs a frame
    python3 solve_homography_hd.py frame.png
Writes aruco_homography_1280x960.npy next to this script, then
colcon build --packages-select kuka_ros2_demo.
Does NOT touch aruco_homography.npy (640x480, vision_node).
"""
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from kuka_ros2_demo.camera_geometry import undistort_image, MARKER_POINTS_MM, HD_SIZE, camera_centre_mm  # noqa: E402

CAMERA = '/dev/v4l/by-id/usb-046d_0825_22A4D010-video-index0'
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)


def detect(gray):
    if hasattr(cv2.aruco, 'ArucoDetector'):
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        c, ids, _ = cv2.aruco.ArucoDetector(DICT, p).detectMarkers(gray)
    else:
        p = cv2.aruco.DetectorParameters_create()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        c, ids, _ = cv2.aruco.detectMarkers(gray, DICT, parameters=p)
    return c, ids


def grab():
    real = os.path.realpath(CAMERA)
    cap = cv2.VideoCapture(int(real[10:]) if real.startswith('/dev/video') else CAMERA, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, HD_SIZE[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HD_SIZE[1])
    frame = None
    for _ in range(40):          # let auto-exposure settle
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    if frame is None:
        raise SystemExit('No frame -- is a vision node using the camera?')
    name = os.path.join(HERE, time.strftime('park_frame_c270_1280x960_%Y-%m-%d_%H%M.png'))
    cv2.imwrite(name, frame)
    print('frame saved:', name)
    return frame


def main():
    frame = cv2.imread(sys.argv[1]) if len(sys.argv) > 1 else grab()
    if frame is None or (frame.shape[1], frame.shape[0]) != HD_SIZE:
        raise SystemExit(f'Need a {HD_SIZE[0]}x{HD_SIZE[1]} frame')
    und = undistort_image(frame)
    corners, ids = detect(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY))
    seen = [(int(i), c[0].mean(axis=0)) for c, i in zip(corners, ids.flatten())
            if int(i) in MARKER_POINTS_MM] if ids is not None else []
    if len(seen) < 6:
        raise SystemExit(f'Only {len(seen)} markers visible -- need 6+')
    src = np.array([p for _, p in seen], np.float64)
    dst = np.array([MARKER_POINTS_MM[i] for i, _ in seen], np.float64)
    H, inl = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
    err = np.linalg.norm(cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2) - dst, axis=1)
    for (i, _), e, ok in sorted(zip(seen, err, inl.ravel()), key=lambda r: r[0][0]):
        print(f'  marker {i:2d}: {e:5.2f} mm' + ('' if ok else '  (outlier, not used)'))
    print(f'{len(seen)} markers, mean error {err[inl.ravel() > 0].mean():.2f} mm')
    print('camera centre (mm): %.0f %.0f %.0f' % camera_centre_mm(H, *HD_SIZE))
    out = os.path.join(HERE, 'aruco_homography_1280x960.npy')
    np.save(out, H)
    print('saved', out)


if __name__ == '__main__':
    main()
