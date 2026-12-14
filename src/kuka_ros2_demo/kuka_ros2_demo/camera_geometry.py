#!/usr/bin/env python3
"""
camera_geometry.py

Single source of truth for the wrist-camera intrinsics and the pixel ->
base-frame mapping shared by vision_node.py (color path) and
vision_detect_node.py (YOLO path).

Why this exists (2026-10-27):
  - aruco_homography.npy is solved by updated_aruco.py on an UNDISTORTED
    image (cv2.undistort with getOptimalNewCameraMatrix, alpha=1). Any pixel
    fed into H must therefore be in that same undistorted pixel space.
    vision_detect_node.py used to feed RAW pixels into H, which costs 2-6 mm
    depending on where in the frame the object sits.
  - H maps the TABLE plane (the plane the ArUco markers lie on). The camera
    sees the TOP of an object, which is above that plane, so the result is
    pushed radially away from the camera nadir by r * h / (Hc - h)
    (Hc ~= 1.13 m camera height, h = object height). For a 20 mm cube near
    the workspace edge that is ~5-7 mm. correct_parallax() removes it, using
    the camera centre recovered from H itself -- no extra measurement needed.
"""

import numpy as np
import cv2


# --- Camera intrinsics (wrist camera) ---
# 2026-12-02: Logitech C270 on the wrist, own calibration (data/calibrate_camera.py,
# 26 chessboard views, RMS 0.147 px, full frame covered; leave-one-out 0.13 px
# median). Result file data/c270_calibration_2026-12-02_133855.yaml.
# The old C310 numbers (fx 865.31 fy 861.38 cx 257.06 cy 266.08,
# dist 0.2018 -0.1666 0.0050 -0.0225 0) are in
# ~/kuka_ws/archive/before_c270_intrinsics_2026-12-02.
CAMERA_MATRIX = np.array([
    [803.561411263103, 0.0,               327.196167318837],
    [0.0,              803.9153732843976, 240.4724955360199],
    [0.0,              0.0,               1.0],
])
DIST_COEFFS = np.array([
    -0.00033481087373888084, 0.9218533811372797,
    0.0006677391633849979, -0.002577984829487826, -2.8107485326751775
])


# --- 1280x960 mode (2026-12-07) ---
# CAMERA_MATRIX above is for 640x480 frames. The C270's 640x480 mode is a
# scaled-down CROP of its 1280x960 mode: registering a park frame taken in
# both modes (ECC, correlation 0.9986) gives
#     u_hd = 1.74158 * u + 80.35,   v_hd = 1.74153 * v + 60.35   (no shear)
# so the 1280x960 intrinsics follow exactly, with the same distortion
# coefficients (they live in normalised coordinates). No new chessboard run.
# Check at park: marker fit 1.02 mm mean over 11 markers (640x480: 1.06 mm).
# Parts are 1.74x bigger in pixels and the view is wider.
HD_SIZE = (1280, 960)
HD_SCALE = 1.74156
_HD_FROM_VGA = np.array([
    [1.7415808, 0.0,       80.350708],
    [0.0,       1.7415311, 60.351467],
    [0.0,       0.0,       1.0],
])
CAMERA_MATRIX_HD = _HD_FROM_VGA @ CAMERA_MATRIX


def intrinsics_for(width, height):
    """(camera matrix, distortion) for a frame of this size. Anything that
    is not 1280x960 gets the 640x480 calibration, as before."""
    if (int(width), int(height)) == HD_SIZE:
        return CAMERA_MATRIX_HD, DIST_COEFFS
    return CAMERA_MATRIX, DIST_COEFFS


def new_camera_matrix(width, height):
    """Same alpha=1 new camera matrix updated_aruco.py undistorts with."""
    k, d = intrinsics_for(width, height)
    new_k, _ = cv2.getOptimalNewCameraMatrix(k, d, (width, height), 1, (width, height))
    return new_k


def undistort_image(frame):
    h, w = frame.shape[:2]
    k, d = intrinsics_for(w, h)
    return cv2.undistort(frame, k, d, None, new_camera_matrix(w, h))


def undistort_pixel(u, v, width, height):
    """Map a RAW-image pixel into the undistorted pixel space H expects."""
    pt = np.array([[[u, v]]], dtype=np.float64)
    k, d = intrinsics_for(width, height)
    out = cv2.undistortPoints(pt, k, d, P=new_camera_matrix(width, height))
    return float(out[0, 0, 0]), float(out[0, 0, 1])


def pixel_to_table_mm(H, u, v):
    """Undistorted pixel -> base-frame (X, Y) in mm on the table plane."""
    p = H @ np.array([u, v, 1.0])
    return p[0] / p[2], p[1] / p[2]


def camera_centre_mm(H, width=640, height=480):
    """Recover the camera optical centre (X, Y, Z) in base-frame mm, with
    Z measured above the marker/table plane, by decomposing H with the
    undistorted camera matrix. For the 2026-10-21 calibration this gives
    roughly (251, 62, 1128) mm."""
    m = np.linalg.inv(new_camera_matrix(width, height)) @ np.linalg.inv(H)
    lam = 1.0 / np.linalg.norm(m[:, 0])
    if m[2, 2] * lam < 0:
        lam = -lam
    r1, r2, t = m[:, 0] * lam, m[:, 1] * lam, m[:, 2] * lam
    r = np.column_stack([r1, r2, np.cross(r1, r2)])
    u_, _, vt = np.linalg.svd(r)
    r = u_ @ vt
    c = -r.T @ t
    return float(c[0]), float(c[1]), abs(float(c[2]))


def correct_parallax(x_mm, y_mm, cam_centre, object_height_mm):
    """Shift a table-plane reading of an object's TOP face back to the point
    directly below it. object_height_mm = height of the visible top face
    above the table plane."""
    if object_height_mm <= 0.0:
        return x_mm, y_mm
    cx, cy, cz = cam_centre
    k = 1.0 - object_height_mm / cz
    return cx + (x_mm - cx) * k, cy + (y_mm - cy) * k


# --- Camera-drift check -----------------------------------------------------
# Ground-truth marker positions (base frame, mm) -- same table as
# data/updated_aruco.py. Used only to check, at runtime, that the camera has
# not moved on its mount since the homography was solved (it has, twice, on
# 2026-10-27: each ~1 deg knock costs 2-4 cm at the table).
_MARKER_POINTS_MEASURED_MM = {
    0: (303.11, 299.80), 1: (112.55, -344.22), 2: (115.11, 342.09),
    3: (157.78, -201.06), 4: (522.11, 337.59), 5: (521.76, 6.73),
    6: (527.19, -337.73), 7: (298.08, -344.08), 8: (293.85, 9.34),
    9: (216.57, 174.20), 10: (422.84, 174.79), 11: (298.34, -176.92),
}
# 2026-11-26: the table above was measured with the OLD gripper (tilted
# 28.7 deg toward +X) touching the markers while the SmartPad showed the
# FLANGE (Tool 0) position, so every entry is ~25 mm short in X. Confirmed
# with the new vertical gripper: sent to marker 8, it stopped 25 mm toward
# the base. MARKER_SHIFT_MM moves the whole table to the real positions.
# Y: low marker test over marker 8 -- with Y shift -8 the gripper sat
# toward marker 11 (-Y), with +8 it sat 8 mm toward marker 0 (+Y), so the
# right Y shift is about 0 (2026-11-26). Full low test over all markers
# with Y=0: 10 of 12 sat 2-4 mm toward +Y (median 3), X ~0 -> Y = -3.
MARKER_SHIFT_MM = (25.0, -1.0)  # 2026-11-27: was -3; washer pick sat ~2 mm toward marker 7 (-Y)
MARKER_POINTS_MM = {k: (x + MARKER_SHIFT_MM[0], y + MARKER_SHIFT_MM[1])
                    for k, (x, y) in _MARKER_POINTS_MEASURED_MM.items()}
_ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)


def marker_drift_mm(H, undistorted_bgr):
    """Median offset (dx, dy) in mm between where H puts the visible
    markers and where they really are, plus how many were seen. None if
    fewer than 3 markers are visible."""
    gray = cv2.cvtColor(undistorted_bgr, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, _ARUCO_DICT)
    if ids is None:
        return None
    offsets = []
    for c, mid in zip(corners, ids.flatten().tolist()):
        if mid not in MARKER_POINTS_MM:
            continue
        u, v = c[0].mean(axis=0)
        x, y = pixel_to_table_mm(H, u, v)
        tx, ty = MARKER_POINTS_MM[mid]
        offsets.append((x - tx, y - ty))
    if len(offsets) < 3:
        return None
    dx, dy = np.median(np.array(offsets), axis=0)
    return float(dx), float(dy), len(offsets)
