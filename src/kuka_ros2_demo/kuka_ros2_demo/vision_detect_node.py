#!/usr/bin/env python3
"""
vision_detect_node.py

Real object-detection service node for the KUKA surgical/hardware pick-and-place
demo, following the same split you described:

    YOLO (Ultralytics YOLO11-seg, best.pt)  -> WHAT the object is
    ArUco-derived homography (aruco_homography.npy) -> WHERE it is (robot base frame)

Exposes /detect_object as a ROS2 service, on-demand (inference only runs when a
request comes in), matching the pattern of the existing color-based
vision_node.py rather than the continuous webcam loop of the original scripts.

--------------------------------------------------------------------------
Uses a dedicated surgical_msgs/srv/DetectObjectYolo.srv (separate from the
existing DetectObject.srv, which stays untouched for the color-detection
path in vision_node.py):

    string target_class       # optional filter, "" = accept best hit
    ---
    bool found
    float64 x                 # metres, robot base frame (table plane)
    float64 y                 # metres, robot base frame (table plane)
    string object_class
    float32 confidence

Exposed on /detect_object_yolo, not /detect_object, so this node can run
alongside vision_node.py without either one fighting over the service name.

No z is returned -- same convention as DetectObject.srv. Z comes from
pick_place_constants.PICK_Z_M when pick_place_coordinator.py builds the pick
pose for /execute_task.
--------------------------------------------------------------------------
"""

import math
import os
import time
import types

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from ultralytics import YOLO

from ament_index_python.packages import get_package_share_directory

from surgical_msgs.srv import DetectObjectYolo, DetectAllYolo
from kuka_ros2_demo.tray_layout import tip_direction

from kuka_ros2_demo.hardware_database import (
    SCREW_DATABASE, CONFUSED_GROUP, PIXELS_PER_MM, NEVER_PICK_CLASSES, PICK_AT_CENTROID_CLASSES,
    INSTRUMENT_CLASSES,
)
from kuka_ros2_demo.pick_place_constants import (
    WS_X_MIN, WS_X_MAX, WS_Y_MIN, WS_Y_MAX,
    GRIPPER_FINGER_WIDTH_MM, GRIPPER_MAX_OPEN_MM, GRASP_CENTRE_WEIGHT,
    GRASP_MIN_ELONGATION, GRASP_CENTRE_ZONE,
)

# The robot's own base/housing shows at the bottom of the park-pose frame
# and is a recurring false positive. Nothing within this radius of the base
# axis is reachable for a top-down pick anyway.
ROBOT_BASE_EXCLUSION_M = 0.10
# Narrower hex_key mask = no L leg seen -> a needle_file if one overlaps (detect_all).
HEX_KEY_MIN_WIDTH_MM = 15.0

# Stable path of the Logitech C310 -- /dev/videoN numbering changes whenever
# USB devices re-enumerate (camera_index 2 worked one day, only video1
# existed the next).
# 2026-12-02: wrist camera is now the C270 (C310 was /dev/v4l/by-id/usb-046d_081b_302A0310-video-index0).
DEFAULT_CAMERA_DEVICE = '/dev/v4l/by-id/usb-046d_0825_22A4D010-video-index0'

# Extra models for classes best_v2.pt doesn't know, tried in order, first
# existing file wins (looked up in the package data/ dir):
#   scissors_pen.pt     -- trained by training/train_new_classes.py
#   yoloe_scissors.pt   -- open-vocabulary YOLOE, scissors only (zero-shot
#                          works for scissors, NOT for pen -- tested)
# 2026-12-02: tools7_v1.pt (scissors, pen + needle_file, modeling_tool, hex_key,
# tweezers, spatula; C270 photos) first. The first file that exists is used:
# remove data/tools7_v1.pt to go back to scissors_pen.pt.
DEFAULT_EXTRA_WEIGHTS = ['tools7_v1.pt', 'scissors_pen.pt', 'yoloe_scissors.pt']
# 2026-12-08: tools7_hd_v1.pt = same 7 classes retrained on 1280x960 frames
# (imgsz 1280). Used first in 1280x960 mode only; remove the file (or run
# with frame_width:=640 frame_height:=480) to go back to tools7_v1.pt.
HD_EXTRA_WEIGHTS = ['tools7_hd_v1.pt']

# Second camera (Logitech C270), fixed in front of the table looking at it
# at an angle (2026-11-26). Fallback only: the wrist camera has priority and
# the C270 is asked only when the wrist camera did not find the target. It
# has no calibration file -- its pixel -> table mapping is solved from the
# ArUco markers in the very frame it takes (needs 4+ known markers), so it
# can be moved without recalibrating. No lens intrinsics: a few mm worse
# than the wrist camera, more at the frame edges.
# 2026-12-02: the C270 moved to the wrist and there is no other camera ->
# no fallback camera ('' = off). Was '/dev/v4l/by-id/usb-046d_0825_22A4D010-video-index0'.
DEFAULT_SECOND_CAMERA = ''
SECOND_MIN_MARKERS = 4
# Wrist camera: re-solve its homography from the markers in EVERY frame
# (2026-11-26) -- the camera slips on its mount (seen again: 7 / 13 mm
# off), which a stored calibration can't follow. Needs this many markers
# and a good fit, else the stored aruco_homography.npy is used.
WRIST_LIVE_MIN_MARKERS = 6
WRIST_LIVE_MAX_REPROJ_MM = 3.0
SECOND_MAX_REPROJ_MM = 6.0
# 2026-12-10 speed-up (user): instead of a fixed 2 s wait at park
# (POINT_PARK_SETTLE_S), detection waits until the camera image is STILL
# (STILL_FRAMES consecutive frame pairs with mean abs difference of the
# blurred 160x120 grey image below STILL_DIFF) AND the markers say the
# camera is at park (stored-homography offset <= PARK_MAX_OFFSET_MM).
# The real arm can lag the simulated one: a still image taken at a
# stop on the way (not park) is refused by the marker check.
STILL_DIFF = 1.0   # still scene measured 0.20-0.23 (C270 640x480, 2026-12-10)
STILL_FRAMES = 2
STILL_TIMEOUT_S = 4.0
PARK_MAX_OFFSET_MM = 15.0
from kuka_ros2_demo.camera_geometry import (
    undistort_pixel, pixel_to_table_mm, camera_centre_mm, correct_parallax,
    new_camera_matrix, CAMERA_MATRIX, DIST_COEFFS, undistort_image,
    MARKER_POINTS_MM, intrinsics_for, HD_SIZE, HD_SCALE,
)
# Stored (fallback) homography for 1280x960 frames; aruco_homography.npy is
# the 640x480 one and stays vision_node's. Solved by data/solve_homography_hd.py.
HD_HOMOGRAPHY_FILE = 'aruco_homography_1280x960.npy'
# A model trained on 640x480 frames, run on a 1280x960 frame: 1280 / 1.74
# = 736 keeps the parts the pixel size it was trained on.
HD_IMGSZ_FOR_VGA_MODEL = 736


def detect_if_silver(roi_image):
    """Analyzes the color properties of the object to isolate silver items."""
    if roi_image is None or roi_image.size == 0:
        return False
    hsv = cv2.cvtColor(roi_image, cv2.COLOR_BGR2HSV)
    saturation = hsv[:, :, 1].mean()
    value = hsv[:, :, 2].mean()
    return saturation < 45 and value > 100


def smart_hardware_resolver(yolo_class, auto_len, auto_dia, roi_frame):
    """Same disambiguation logic as the original scripts, now covering all
    10 real classes and guarded against a zero-diameter measurement."""
    measured_ratio = auto_len / auto_dia if auto_dia > 0 else 0.0
    is_silver_detected = detect_if_silver(roi_frame)

    match_scores = {}
    for name, specs in SCREW_DATABASE.items():
        len_err = abs(auto_len - specs["length_mm"]) / 3.0
        dia_err = abs(auto_dia - specs["diameter_mm"]) / 1.0
        spec_ratio = specs["length_mm"] / specs["diameter_mm"]
        rat_err = abs(measured_ratio - spec_ratio) / 0.4
        base_score = (0.60 * len_err) + (0.30 * rat_err) + (0.10 * dia_err)
        if specs["is_silver"] and not is_silver_detected:
            base_score += 2.0
        match_scores[name] = base_score

    sorted_candidates = sorted(match_scores.items(), key=lambda x: x[1])
    best_match, _ = sorted_candidates[0]

    if yolo_class in CONFUSED_GROUP or best_match in CONFUSED_GROUP:
        if best_match in ["screw_2in", "screw_1_3_4in"]:
            final_class = "screw_2in" if auto_len > 46.5 else "screw_1_3_4in"
            explanation = f"Disambiguated to {final_class} via length threshold ({auto_len:.1f}mm)."
        elif best_match in ["screw_3_16_1_2in", "screw_5_32_3_8in"]:
            final_class = "screw_5_32_3_8in" if auto_len < 13.5 else "screw_3_16_1_2in"
            explanation = f"Disambiguated to {final_class} via size boundary gate ({auto_len:.1f}mm)."
        else:
            final_class = best_match
            explanation = f"Verified matching hardware specs for {final_class}."
    else:
        final_class = yolo_class
        explanation = "High-confidence YOLO classification, no disambiguation needed."

    return {"final_class": final_class, "explanation": explanation}


def overlap_ratio(a, b):
    """Intersection over the SMALLER box's area -- 1.0 when one box sits
    inside the other, which IoU would understate."""
    iw = min(a[2], b[2]) - max(a[0], b[0])
    ih = min(a[3], b[3]) - max(a[1], b[1])
    if iw <= 0 or ih <= 0:
        return 0.0
    smaller = min((a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1]))
    return float(iw * ih / smaller) if smaller > 0 else 0.0


# 2026-12-08: a mask sometimes carries a small stray blob on a NEIGHBOUR
# inside its box (modeling_tool 3270 px + 35 px on the tweezers next to it:
# measured 163x75 mm instead of 163x13, part centre and axis off -> the tool
# landed 3 cm off its tray slot). Pieces smaller than this share of the
# biggest piece are dropped; a part really split in two by glare (hex_key
# 959 + 413 px) keeps both.
MASK_MIN_PIECE_RATIO = 0.2


def clean_mask(mask):
    n, lab, st, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n <= 2:
        return mask
    areas = st[1:, cv2.CC_STAT_AREA]
    keep = [i + 1 for i, a in enumerate(areas) if a >= MASK_MIN_PIECE_RATIO * areas.max()]
    return np.isin(lab, keep).astype(np.uint8)


def inner_pick_point(mask):
    """Pixel deepest inside the mask (max of the distance transform). For
    shapes whose centroid falls in empty space -- scissors with the handle
    loops, an open clamp, a hinge with its knuckle gap -- the centroid would
    put the suction cup on the bare table."""
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    v, u = np.unravel_index(int(np.argmax(dist)), dist.shape)
    return float(u), float(v)


_ARUCO = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)


def detect_markers(gray):
    """ArUco corners/ids on either OpenCV API (5.x has only ArucoDetector)."""
    if hasattr(cv2.aruco, 'ArucoDetector'):
        det = cv2.aruco.ArucoDetector(_ARUCO, cv2.aruco.DetectorParameters())
        corners, ids, _ = det.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, _ARUCO)
    return corners, ids


def _profile(s, t, half, lo_s, hi_s):
    """(s0, width, mid_t) for finger-wide cross-sections from lo_s to hi_s."""
    out = []
    for s0 in np.arange(lo_s, hi_s + 1e-6, 1.0):
        sel = np.abs(s - s0) <= half
        if sel.sum() < 5:
            continue
        lo, hi = float(t[sel].min()), float(t[sel].max())
        out.append((float(s0), hi - lo, (lo + hi) / 2.0))
    return out


def scissors_neck(s, t, half, max_open_mm):
    """Scissors (user, 2026-11-26): any place narrow enough for the gripper,
    but as close to the PIVOT as possible (the neck between the rings and
    the blades is first choice when it fits).

    Width profile along the length: the rings are the wide end, the blades
    the narrow end. The pivot is taken where the profile has come down a
    quarter of the way from the widest ring section to the blade width --
    the end of the steep ring-to-blade taper. Among the sections that fit,
    the one nearest that point wins.
    Returns (s0, width, mid_t, s_pivot) or None if nothing fits."""
    prof = _profile(s, t, half, s.min() + half, s.max() - half)
    if len(prof) < 5:
        return None
    n = len(prof)
    head = np.mean([w for _, w, _ in prof[:n // 3]])
    tail = np.mean([w for _, w, _ in prof[-(n // 3):]])
    if head < tail:                 # make the list run rings -> blade tip
        prof = prof[::-1]
    widths = np.array([w for _, w, _ in prof])
    i_max = int(np.argmax(widths))
    blade = float(np.median(widths[-(n // 3):]))
    level = blade + 0.25 * (widths[i_max] - blade)
    i_piv = next((k for k in range(i_max, n) if widths[k] <= level), n - 1)
    s_piv = prof[i_piv][0]
    fits = [r for r in prof if max_open_mm is None or r[1] <= max_open_mm]
    if not fits:
        return None
    best = min(fits, key=lambda r: abs(r[0] - s_piv))
    return best[0], best[1], best[2], s_piv


def choose_grasp(pts_mm, finger_w_mm, max_open_mm, centre_weight, min_elong,
                 centre_zone=0.5, part_class=''):
    """Two-finger grasp from the part's mask, in base-frame table mm.

    pts_mm: (N, 2) table-plane positions of the mask pixels. The fingers
    close across the part's long axis (PCA). Every cross-section along that
    axis is scored as  width + centre_weight * distance from the centre of
    mass,  where width is the widest extent under the whole finger (finger_w
    long), so a thin spot right next to a wide head is not taken. Lowest
    score wins: the thinnest place close to the centre.

    Only the central part of the length is searched (centre_zone = fraction
    of the length, around the centre of mass): the narrowest spots of a pen
    or scissors are their pointed ends, which are no place to grip -- the
    first version went 7-8 cm out to the tips (2026-11-26).

    Returns None for round / tiny parts, else dict(x_mm, y_mm, yaw_deg,
    width_mm, fits) -- yaw = direction the fingers close along, [-90, 90)."""
    if len(pts_mm) < 30:
        return None
    centre = pts_mm.mean(axis=0)
    rel = pts_mm - centre
    evals, evecs = np.linalg.eigh(np.cov(rel.T))
    if evals[0] <= 1e-9 or math.sqrt(evals[1] / evals[0]) < min_elong:
        return None
    major = evecs[:, 1]
    minor = np.array([-major[1], major[0]])
    s = rel @ major          # along the part
    t = rel @ minor          # across = finger closing direction
    half = finger_w_mm / 2.0
    if part_class == 'scissors':
        neck = scissors_neck(s, t, half, max_open_mm)
        if neck is not None:
            s0, width, tm, s_piv = neck
            p = centre + s0 * major + tm * minor
            yaw = (math.degrees(math.atan2(minor[1], minor[0])) + 90.0) % 180.0 - 90.0
            return dict(x_mm=float(p[0]), y_mm=float(p[1]), yaw_deg=yaw,
                        width_mm=width, fits=True,
                        where=f'scissors, {abs(s0 - s_piv):.0f} mm from pivot')
    zone = centre_zone * (s.max() - s.min()) / 2.0
    lo_s = max(s.min() + half, -zone)
    hi_s = min(s.max() - half, zone)
    if hi_s < lo_s:            # part shorter than a finger: its centre
        lo_s = hi_s = 0.0
    best = None
    for s0 in np.arange(lo_s, hi_s + 1e-6, 1.0):
        sel = np.abs(s - s0) <= half
        if sel.sum() < 5:
            continue
        lo, hi = float(t[sel].min()), float(t[sel].max())
        width = hi - lo
        fits = max_open_mm is None or width <= max_open_mm
        score = width + centre_weight * abs(s0)
        key = (not fits, score)
        if best is None or key < best[0]:
            best = (key, s0, (lo + hi) / 2.0, width, fits)
    if best is None:
        return None
    _, s0, tm, width, fits = best
    p = centre + s0 * major + tm * minor
    yaw = (math.degrees(math.atan2(minor[1], minor[0])) + 90.0) % 180.0 - 90.0
    return dict(x_mm=float(p[0]), y_mm=float(p[1]), yaw_deg=yaw,
                width_mm=width, fits=fits, where='narrowest near centre')


def part_axis(pts_mm, part_class, end_frac=0.2):
    """Long axis of a part from its mask points (table mm), for the tray.
    Returns dict(mid_x, mid_y, axis_deg, has_tip, length, width) or None:
    mid = centre of the part's bounding rectangle along/across its axis,
    axis_deg = direction of the long axis, toward the TIP when has_tip
    (tray_layout.TIP_END: which end is the tip, from the mask width at the
    two ends)."""
    if len(pts_mm) < 30:
        return None
    centre = pts_mm.mean(axis=0)
    rel = pts_mm - centre
    _, evecs = np.linalg.eigh(np.cov(rel.T))
    major = evecs[:, 1]
    minor = np.array([-major[1], major[0]])
    s = rel @ major
    t = rel @ minor
    length = float(s.max() - s.min())
    width = float(t.max() - t.min())
    end = end_frac * length

    def end_width(sel):
        return float(t[sel].max() - t[sel].min()) if sel.sum() >= 5 else 0.0
    w_neg = end_width(s <= s.min() + end)
    w_pos = end_width(s >= s.max() - end)
    sign = tip_direction((w_neg, w_pos), part_class)
    if sign < 0:
        major = -major
    mid = centre + ((s.max() + s.min()) / 2.0) * evecs[:, 1] + ((t.max() + t.min()) / 2.0) * minor
    return dict(mid_x=float(mid[0]), mid_y=float(mid[1]),
                axis_deg=math.degrees(math.atan2(major[1], major[0])),
                has_tip=sign != 0, length=length, width=width,
                ends=(round(w_neg, 1), round(w_pos, 1)))


class VisionDetectNode(Node):
    def __init__(self):
        super().__init__('vision_detect_node')

        self.declare_parameter('weights_path', '')
        self.declare_parameter('homography_path', '')
        self.declare_parameter('camera_index', 2)
        # Device path; takes precedence over camera_index. '' = DEFAULT_CAMERA_DEVICE
        # if it exists, else camera_index.
        self.declare_parameter('camera_device', '')
        self.declare_parameter('extra_weights', '')
        self.declare_parameter('extra_conf_threshold', 0.35)
        # 0.25 let through confident-looking false positives (glare on the
        # plate, the robot base); 0.4 is the floor until the model is retrained
        # with background images.
        self.declare_parameter('conf_threshold', 0.4)
        # When set, every request saves the raw frame + an annotated copy here
        # -- for debugging misdetections, and the raw frames (taken exactly at
        # the park pose) are ideal new training images.
        self.declare_parameter('save_dir', '')
        # Height (mm) of the object's visible top face above the table, for
        # parallax correction. Hardware parts are low, so 0 = no correction.
        self.declare_parameter('object_height_mm', 0.0)
        # Fallback camera, '' = off. See DEFAULT_SECOND_CAMERA.
        self.declare_parameter('second_camera_device', DEFAULT_SECOND_CAMERA)
        # Wrist camera frame size. 640x480 = as before (camera default mode);
        # 1280x960 = full sensor view, parts 1.74x bigger in pixels
        # (2026-12-07, see camera_geometry.py). Needs models trained at 1280.
        # 2026-12-08: default is now 1280x960 (was 640 / 480).
        self.declare_parameter('frame_width', 1280)
        self.declare_parameter('frame_height', 960)

        weights_path = self.get_parameter('weights_path').get_parameter_value().string_value
        homography_path = self.get_parameter('homography_path').get_parameter_value().string_value
        self.camera_index = self.get_parameter('camera_index').get_parameter_value().integer_value
        self.conf_threshold = self.get_parameter('conf_threshold').get_parameter_value().double_value
        self.object_height_mm = self.get_parameter('object_height_mm').get_parameter_value().double_value
        self.save_dir = os.path.expanduser(self.get_parameter('save_dir').get_parameter_value().string_value)
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)

        # Default to files living alongside aruco_homography.npy in the
        # package's data/ dir, same convention vision_node.py already uses.
        pkg_share = get_package_share_directory('kuka_ros2_demo')
        if not weights_path:
            weights_path = os.path.join(pkg_share, 'data', 'best_v2.pt')
        self.frame_size = (self.get_parameter('frame_width').get_parameter_value().integer_value,
                           self.get_parameter('frame_height').get_parameter_value().integer_value)
        self.hd = self.frame_size == HD_SIZE
        if not homography_path:
            homography_path = os.path.join(
                pkg_share, 'data', HD_HOMOGRAPHY_FILE if self.hd else 'aruco_homography.npy')

        if not os.path.exists(weights_path):
            self.get_logger().error(f"YOLO weights not found at: {weights_path}")
            raise FileNotFoundError(weights_path)
        if not os.path.exists(homography_path):
            self.get_logger().error(f"Homography file not found at: {homography_path}")
            raise FileNotFoundError(homography_path)

        self.get_logger().info(f"Loading YOLO model from {weights_path} ...")
        self.model = YOLO(weights_path)
        self.get_logger().info(f"Model loaded. Classes: {list(self.model.names.values())}")

        # (model, conf, classes taken from it). The extra model only
        # contributes classes the main one lacks, so it can't override it.
        self.models = [(self.model, self.conf_threshold, set(self.model.names.values()))]
        extra = self.get_parameter('extra_weights').get_parameter_value().string_value
        candidates = [extra] if extra else [os.path.join(pkg_share, 'data', f)
                                               for f in (HD_EXTRA_WEIGHTS if self.hd else []) + DEFAULT_EXTRA_WEIGHTS]
        extra = next((c for c in candidates if os.path.exists(c)), None)
        if extra:
            extra_model = YOLO(extra)
            extra_classes = set(extra_model.names.values()) - self.models[0][2]
            extra_conf = self.get_parameter('extra_conf_threshold').get_parameter_value().double_value
            self.models.append((extra_model, extra_conf, extra_classes))
            self.get_logger().info(f"Extra model {extra}: adds classes {sorted(extra_classes)}")
        detectable = set().union(*(m[2] for m in self.models))
        # Inference size per model on 1280x960 frames (None = model default).
        self.model_imgsz = {}
        for m, _, _ in self.models:
            trained = 640
            try:
                trained = int((getattr(m, 'ckpt', None) or {}).get('train_args', {}).get('imgsz', 640))
            except Exception:
                pass
            self.model_imgsz[id(m)] = (1280 if trained >= 1280 else HD_IMGSZ_FOR_VGA_MODEL) if self.hd else None
        if self.hd:
            self.get_logger().info(
                f"1280x960 mode: inference sizes {[self.model_imgsz[id(m)] for m, _, _ in self.models]}")

        missing = sorted(set(SCREW_DATABASE) - detectable)
        if missing:
            self.get_logger().warn(
                f"hardware_database.py lists classes this model cannot detect: {missing} "
                f"-- voice commands for them will always come back not found.")

        self.homography = np.load(homography_path)
        self.get_logger().info(f"Loaded homography from {homography_path}")
        self.cam_centre = camera_centre_mm(self.homography, *self.frame_size)
        self.get_logger().info(
            "Camera centre from homography (mm): "
            f"({self.cam_centre[0]:.1f}, {self.cam_centre[1]:.1f}, {self.cam_centre[2]:.1f})")

        camera_device = self.get_parameter('camera_device').get_parameter_value().string_value
        if not camera_device and os.path.exists(DEFAULT_CAMERA_DEVICE):
            camera_device = DEFAULT_CAMERA_DEVICE
        if camera_device:
            self.cap = cv2.VideoCapture(camera_device, cv2.CAP_V4L2)
        else:
            self.cap = cv2.VideoCapture(self.camera_index)
        # Ask the driver for a minimal buffer -- not all V4L2 backends honor
        # this, hence the explicit drain in handle_detect_object() below as
        # a backstop.
        if self.frame_size != (640, 480):
            # MJPG: YUYV gives only 7.5 fps at 1280x960
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_size[0])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_size[1])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            self.get_logger().error(f"Could not open camera {camera_device or self.camera_index}")
            raise RuntimeError("Camera open failed")
        if self.frame_size != (640, 480):
            ok, first = self.cap.read()
            got = (first.shape[1], first.shape[0]) if ok and first is not None else None
            if got != self.frame_size:
                self.get_logger().error(
                    f"Camera gives {got}, not the requested {self.frame_size} -- the "
                    f"calibration would not match. Stopping.")
                raise RuntimeError("Camera frame size mismatch")
            self.get_logger().info(f"Wrist camera at {got[0]}x{got[1]}")

        self.second_device = self.get_parameter('second_camera_device').get_parameter_value().string_value
        if self.second_device and not os.path.exists(self.second_device):
            self.get_logger().warn(f"Second camera {self.second_device} not found -- wrist camera only.")
            self.second_device = ''
        if self.second_device:
            self.get_logger().info(f"Second camera (fallback): {self.second_device}")

        self.wrist_view = types.SimpleNamespace(
            name='wrist', to_mm=self._wrist_to_mm, cam_centre=self.cam_centre)

        self.srv = self.create_service(DetectObjectYolo, '/detect_object_yolo', self.handle_detect_object)
        self.srv_all = self.create_service(DetectAllYolo, '/detect_all_yolo', self.handle_detect_all)
        # 2026-12-10: warm the models up once (the first real detection
        # took ~3.9 s instead of ~1 s). Same models / sizes as later.
        try:
            t0 = time.monotonic()
            self._run_models(np.zeros((self.frame_size[1], self.frame_size[0], 3), np.uint8))
            self.get_logger().info(f"Models warmed up in {time.monotonic() - t0:.1f} s")
        except Exception as exc:
            self.get_logger().warn(f"Model warm-up failed (harmless): {exc}")
        self.get_logger().info("vision_detect_node ready: /detect_object_yolo + /detect_all_yolo services active.")

    def pixel_to_world(self, u, v, width, height):
        """RAW-image pixel -> robot-base-frame metres.

        The homography was solved on undistorted frames (updated_aruco.py),
        so the raw centroid is undistorted first -- skipping that step was
        worth 2-6 mm of error. Then parallax for the object's height is
        removed (see camera_geometry.py)."""
        uu, vv = undistort_pixel(u, v, width, height)
        x_mm, y_mm = pixel_to_table_mm(self.homography, uu, vv)
        x_mm, y_mm = correct_parallax(x_mm, y_mm, self.cam_centre, self.object_height_mm)
        return x_mm / 1000.0, y_mm / 1000.0

    def _wrist_to_mm(self, us, vs, width, height):
        """Wrist camera: RAW pixels -> table-plane (X, Y) mm (undistort, then
        the stored homography). No parallax shift."""
        pts = np.stack([us, vs], axis=1).astype(np.float64).reshape(-1, 1, 2)
        k, d = intrinsics_for(width, height)
        und = cv2.undistortPoints(pts, k, d,
                                  P=new_camera_matrix(width, height)).reshape(-1, 2)
        hom = np.hstack([und, np.ones((len(und), 1))]) @ self.homography.T
        return hom[:, :2] / hom[:, 2:3]

    def _wrist_live_view(self, frame):
        """Wrist camera view with a homography solved from the markers in
        this frame (undistorted pixels, same as the stored one). None if
        too few markers / poor fit -> caller uses the stored calibration."""
        h, w = frame.shape[:2]
        und = undistort_image(frame)
        corners, ids = detect_markers(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY))
        src, dst = [], []
        if ids is not None:
            for c, mid in zip(corners, ids.flatten().tolist()):
                if mid in MARKER_POINTS_MM:
                    src.append(c[0].mean(axis=0))
                    dst.append(MARKER_POINTS_MM[mid])
        if len(src) < WRIST_LIVE_MIN_MARKERS:
            self.get_logger().warn(
                f'Wrist camera: only {len(src)} markers -- using the stored calibration.')
            return None
        src, dst = np.array(src, np.float64), np.array(dst, np.float64)
        H, inl = cv2.findHomography(src, dst, cv2.RANSAC, 15.0)
        if H is None:
            return None
        proj = cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2)
        err = np.linalg.norm(proj - dst, axis=1)[inl.ravel() > 0]
        if len(err) < WRIST_LIVE_MIN_MARKERS or err.mean() > WRIST_LIVE_MAX_REPROJ_MM:
            self.get_logger().warn(
                f'Wrist camera: live marker fit poor ({len(err)} inliers, mean '
                f'{err.mean():.1f} mm) -- using the stored calibration.')
            return None
        self.get_logger().info(
            f'Wrist camera: live calibration from {len(err)} markers, mean error {err.mean():.1f} mm')

        def to_mm(us, vs, width, height):
            pts = np.stack([us, vs], axis=1).astype(np.float64).reshape(-1, 1, 2)
            k, d = intrinsics_for(width, height)
            und_pts = cv2.undistortPoints(pts, k, d,
                                          P=new_camera_matrix(width, height))
            return cv2.perspectiveTransform(und_pts, H).reshape(-1, 2)
        return types.SimpleNamespace(name='wrist', to_mm=to_mm,
                                     cam_centre=camera_centre_mm(H, w, h))

    def _second_view(self, frame):
        """C270: pixel -> table mapping solved from the markers in this frame.
        None if too few markers or a poor fit."""
        h, w = frame.shape[:2]
        corners, ids = detect_markers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        src, dst = [], []
        if ids is not None:
            for c, mid in zip(corners, ids.flatten().tolist()):
                if mid in MARKER_POINTS_MM:
                    src.append(c[0].mean(axis=0))
                    dst.append(MARKER_POINTS_MM[mid])
        if len(src) < SECOND_MIN_MARKERS:
            self.get_logger().warn(
                f"Second camera: only {len(src)} known ArUco markers visible "
                f"(need {SECOND_MIN_MARKERS}) -- can't locate anything with it.")
            return None
        src, dst = np.array(src, np.float64), np.array(dst, np.float64)
        H, inl = cv2.findHomography(src, dst, cv2.RANSAC, 15.0)
        if H is None:
            return None
        proj = cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2)
        err = np.linalg.norm(proj - dst, axis=1)[inl.ravel() > 0]
        if len(err) < SECOND_MIN_MARKERS or err.mean() > SECOND_MAX_REPROJ_MM:
            self.get_logger().warn(
                f"Second camera: marker fit too poor ({len(err)} inliers, "
                f"mean {err.mean():.1f} mm) -- not used.")
            return None
        self.get_logger().info(
            f"Second camera: mapping from {len(err)} markers, mean error {err.mean():.1f} mm")
        # Rough camera centre (webcam focal ~0.9*width) -- only used for the
        # parallax correction when object_height_mm > 0.
        f = 0.9 * w
        k = np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1.0]])
        m = np.linalg.inv(k) @ np.linalg.inv(H)
        lam = 1.0 / np.linalg.norm(m[:, 0])
        if m[2, 2] * lam < 0:
            lam = -lam
        r1, r2, t = m[:, 0] * lam, m[:, 1] * lam, m[:, 2] * lam
        r = np.column_stack([r1, r2, np.cross(r1, r2)])
        uu, _, vt = np.linalg.svd(r)
        r = uu @ vt
        c = -r.T @ t

        def to_mm(us, vs, width, height):
            pts = np.stack([us, vs], axis=1).astype(np.float64).reshape(-1, 1, 2)
            return cv2.perspectiveTransform(pts, H).reshape(-1, 2)
        return types.SimpleNamespace(name='second', to_mm=to_mm,
                                     cam_centre=(float(c[0]), float(c[1]), abs(float(c[2]))))

    def _grab_second(self):
        """Open the C270 just for this request (keeps USB bandwidth free the
        rest of the time), let auto-exposure settle, take one frame."""
        cap = cv2.VideoCapture(self.second_device, cv2.CAP_V4L2)
        try:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            if not cap.isOpened():
                self.get_logger().error(f"Could not open second camera {self.second_device}")
                return None
            frame = None
            for _ in range(15):
                ok, f = cap.read()
                if ok:
                    frame = f
            return frame
        finally:
            cap.release()

    def check_markers(self, frame):
        """Where the stored homography puts the ArUco markers visible in this
        frame vs where they really are. A consistent offset means the camera
        is not where it was at calibration (park pose differs / mount slipped)
        -- logged on every request, nothing is corrected."""
        und = undistort_image(frame)
        corners, ids = detect_markers(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY))
        if ids is None:
            self.get_logger().warn('Marker check: no ArUco markers visible.')
            return None
        offs = []
        for c, mid in zip(corners, ids.flatten().tolist()):
            if mid in MARKER_POINTS_MM:
                u, v = c[0].mean(axis=0)
                x, y = pixel_to_table_mm(self.homography, u, v)
                tx, ty = MARKER_POINTS_MM[mid]
                offs.append((x - tx, y - ty))
        if len(offs) < 3:
            self.get_logger().warn(f'Marker check: only {len(offs)} known markers visible.')
            return None
        dx, dy = np.median(np.array(offs), axis=0)
        msg = (f'Marker check ({len(offs)} markers): calibration off by '
               f'dX={dx:+.1f} dY={dy:+.1f} mm')
        if math.hypot(dx, dy) > 5.0:
            self.get_logger().warn(msg + ' -- camera is NOT where it was at '
                                   'calibration (park pose / mount). Detections are off by this much.')
        else:
            self.get_logger().info(msg + ' (OK)')
        return math.hypot(dx, dy)

    def _park_offset(self, frame):
        try:
            return self.check_markers(frame)
        except Exception as exc:   # treat as "not confirmed at park"
            self.get_logger().warn(f'Marker check failed: {exc}')
            return None

    def _still_frame_at_park(self):
        """Frame for detection once the camera has stopped at park (see
        STILL_DIFF). None = camera not at park -> no detection."""
        # Old frames sit in the V4L2 queue from before this request (taken
        # at park last time!) -- drop them first, as before.
        for _ in range(5):
            self.cap.grab()
        t0 = time.monotonic()
        prev, still, diffs, frame = None, 0, [], None
        while time.monotonic() - t0 < STILL_TIMEOUT_S:
            ret, f = self.cap.read()
            if not ret or f is None:
                continue
            frame = f
            small = cv2.GaussianBlur(
                cv2.resize(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (160, 120)), (5, 5), 0)
            if prev is not None:
                d = float(cv2.absdiff(small, prev).mean())
                diffs.append(round(d, 2))
                still = still + 1 if d < STILL_DIFF else 0
            prev = small
            if still >= STILL_FRAMES:
                off = self._park_offset(frame)
                if off is not None and off <= PARK_MAX_OFFSET_MM:
                    self.get_logger().info(
                        f'Camera still after {time.monotonic() - t0:.2f} s (frame diffs {diffs})')
                    return frame
                still = 0      # stopped, but not at park (arm lags) -> keep waiting
        if frame is None:
            return None
        off = self._park_offset(frame)
        if off is None or off > PARK_MAX_OFFSET_MM:
            self.get_logger().error(
                f'Camera not at park after {STILL_TIMEOUT_S:.0f} s (marker offset {off}) '
                f'-- NO detection (frame diffs {diffs[-10:]})')
            return None
        self.get_logger().warn(
            f'Image not still within {STILL_TIMEOUT_S:.0f} s (frame diffs {diffs[-10:]}; '
            f'something moving in view?) -- camera is at park, detecting anyway.')
        return frame

    def handle_detect_object(self, request, response):
        target_class = request.target_class.strip() if request.target_class else ""

        # Stale-frame flush + wait until the camera is still at park
        # (marker check included) -- see _still_frame_at_park().
        frame = self._still_frame_at_park()
        if frame is None:
            response.found = False
            return response

        # Wrist camera first (priority); the C270 only if it found nothing.
        view = None
        try:
            view = self._wrist_live_view(frame)
        except Exception as exc:
            self.get_logger().warn(f'Wrist live calibration failed: {exc}')
        if self._detect(frame, view or self.wrist_view, target_class, response):
            return response
        if not self.second_device:
            return response
        self.get_logger().info(
            f'Wrist camera did not find "{target_class}" -- trying the second camera (C270).')
        frame2 = self._grab_second()
        if frame2 is None:
            return response
        view = self._second_view(frame2)
        if view is None:
            if self.save_dir:
                self._save_frames(frame2, [], 'second')
            return response
        self._detect(frame2, view, target_class, response)
        return response

    def handle_detect_all(self, request, response):
        """Every part on the pick table (wrist camera only), for the tray."""
        frame = self._still_frame_at_park()
        if frame is None:
            self.get_logger().error('detect_all: no camera frame at park')
            return response
        view = None
        try:
            view = self._wrist_live_view(frame)
        except Exception as exc:
            self.get_logger().warn(f'Wrist live calibration failed: {exc}')
        view = view or self.wrist_view
        h, w, _ = frame.shape
        results = self._run_models(frame)
        self._save_frames(frame, results, 'all')
        # Tray scans are always kept (debugging what the camera saw).
        try:
            scan_dir = os.path.expanduser('~/kuka_ws/tray_scans')
            os.makedirs(scan_dir, exist_ok=True)
            stamp = time.strftime('%Y%m%d_%H%M%S')
            cv2.imwrite(os.path.join(scan_dir, f'{stamp}_raw.jpg'), frame)
            cv2.imwrite(os.path.join(scan_dir, f'{stamp}_yolo.jpg'), results[1].plot() if len(results) > 1 else results[0].plot())
        except Exception as exc:
            self.get_logger().warn(f'tray scan not saved: {exc}')
        raw = [(m.names[int(c)], round(float(p), 2)) for (m, _, _), r in zip(self.models, results)
               for c, p in zip(r.boxes.cls, r.boxes.conf)]
        self.get_logger().info(f'detect_all raw YOLO ({len(raw)} boxes): {raw}')

        dets = []   # (cls, conf, mask, model_idx)
        for model_idx, ((model, _, classes), res) in enumerate(zip(self.models, results)):
            if res.masks is None:
                continue
            for i in range(len(res.boxes)):
                cls_name = model.names[int(res.boxes.cls[i])]
                if cls_name not in classes or cls_name in NEVER_PICK_CLASSES:
                    continue
                if i >= len(res.masks.data):
                    continue
                mask = res.masks.data[i].cpu().numpy().astype(np.uint8)
                mask = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
                mask = clean_mask(mask)
                if mask.sum() < 30:
                    continue
                dets.append((cls_name, float(res.boxes.conf[i]), mask, model_idx))
        # Instrument models first (tools7_v1 is the first extra model), then
        # confidence. The same part seen by several models / twice: masks
        # overlapping > 50 % of the smaller one -> keep only the first. Mask
        # overlap, not box overlap: two tools lying diagonally side by side
        # have heavily overlapping boxes.
        dets.sort(key=lambda d: (d[3] == 0, d[3], -d[1]))
        kept = []
        alt = {}   # id(kept det) -> classes of the dropped dets on the same part
        for d in dets:
            area = d[2].sum()
            dup = next((k for k in kept
                        if np.logical_and(d[2], k[2]).sum() > 0.5 * min(area, k[2].sum())), None)
            if dup is not None:
                alt.setdefault(id(dup), set()).add(d[0])
                continue
            kept.append(d)

        lines = []
        for det in kept:
            cls_name, conf, mask, model_idx = det
            vs_, us_ = np.nonzero(mask)
            pts = view.to_mm(us_, vs_, w, h)
            ax = part_axis(pts, cls_name)
            if ax is None:
                continue
            # 2026-12-04: the needle_file is often taken for a hex_key (0.55
            # vs 0.38). A hex key has the short L leg (mask ~26-29 mm wide);
            # a thin "hex_key" (7 mm) with a needle_file seen on the same
            # spot is the needle_file.
            if (cls_name == 'hex_key' and ax['width'] < HEX_KEY_MIN_WIDTH_MM
                    and 'needle_file' in alt.get(id(det), ())):
                lines.append(f'  hex_key ({conf:.2f}) only {ax["width"]:.0f} mm wide, needle_file '
                             f'also seen there -> needle_file')
                cls_name = 'needle_file'
                ax = part_axis(pts, cls_name)
                if ax is None:
                    continue
            mx, my = correct_parallax(ax['mid_x'], ax['mid_y'], view.cam_centre, self.object_height_mm)
            if (not (WS_X_MIN <= mx / 1000 <= WS_X_MAX and WS_Y_MIN <= my / 1000 <= WS_Y_MAX)
                    or math.hypot(mx / 1000, my / 1000) < ROBOT_BASE_EXCLUSION_M):
                lines.append(f'  skip {cls_name} ({conf:.2f}) at {mx:.0f},{my:.0f} mm: outside workspace')
                continue
            grasp = choose_grasp(pts, GRIPPER_FINGER_WIDTH_MM, GRIPPER_MAX_OPEN_MM,
                                 GRASP_CENTRE_WEIGHT, GRASP_MIN_ELONGATION,
                                 GRASP_CENTRE_ZONE, cls_name)
            if grasp is not None:
                gx, gy = correct_parallax(grasp['x_mm'], grasp['y_mm'],
                                          view.cam_centre, self.object_height_mm)
                gw, gyaw, has_g = grasp['width_mm'], grasp['yaw_deg'], True
            else:
                gx, gy, gw, gyaw, has_g = mx, my, ax['width'], 0.0, False
            response.object_class.append(cls_name)
            response.confidence.append(conf)
            response.x.append(gx / 1000.0)
            response.y.append(gy / 1000.0)
            response.has_grasp.append(has_g)
            response.grasp_yaw_deg.append(float(gyaw))
            response.grasp_width_mm.append(float(gw))
            response.mid_x.append(mx / 1000.0)
            response.mid_y.append(my / 1000.0)
            response.axis_deg.append(ax['axis_deg'])
            response.has_tip.append(ax['has_tip'])
            response.length_mm.append(ax['length'])
            response.width_mm.append(ax['width'])
            lines.append(
                f'  {cls_name} ({conf:.2f}) mid {mx:.0f},{my:.0f} mm, {ax["length"]:.0f}x{ax["width"]:.0f} mm, '
                f'axis {ax["axis_deg"]:.0f} deg ' + ('-> tip' if ax['has_tip'] else '(no tip)')
                + f' ends {ax["ends"]}, grasp {gx:.0f},{gy:.0f} width {gw:.1f}')
        self.get_logger().info(f'detect_all: {len(response.object_class)} part(s)\n' + '\n'.join(lines))
        return response

    def _run_models(self, frame):
        """All models on one frame. On a 1280x960 wrist frame each model runs
        at its own inference size (see model_imgsz); otherwise as before."""
        hd_frame = self.hd and (frame.shape[1], frame.shape[0]) == HD_SIZE
        out = []
        for m, conf, _ in self.models:
            size = self.model_imgsz.get(id(m)) if hd_frame else None
            if size:
                out.append(m(frame, conf=conf, verbose=False, device='cpu', imgsz=size)[0])
            else:
                out.append(m(frame, conf=conf, verbose=False, device='cpu')[0])
        return out

    def _detect(self, frame, view, target_class, response):
        """YOLO + grasp on one camera frame. Fills response, returns found."""
        response.found = False
        response.has_grasp = False
        h, w, _ = frame.shape
        tag = view.name

        def world(u, v):
            x_mm, y_mm = view.to_mm(np.array([u]), np.array([v]), w, h)[0]
            x_mm, y_mm = correct_parallax(x_mm, y_mm, view.cam_centre, self.object_height_mm)
            return x_mm / 1000.0, y_mm / 1000.0

        results = self._run_models(frame)
        self._save_frames(frame, results, tag)

        # One candidate list across all models: (class, conf, xyxy, mask, model_idx)
        detections = []
        for model_idx, ((model, _, classes), res) in enumerate(zip(self.models, results)):
            for i in range(len(res.boxes)):
                cls_name = model.names[int(res.boxes.cls[i])]
                if cls_name not in classes:
                    continue
                mask = None
                if res.masks is not None and i < len(res.masks.data):
                    mask = res.masks.data[i].cpu().numpy().astype(np.uint8)
                    mask = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
                    mask = clean_mask(mask)
                detections.append((cls_name, float(res.boxes.conf[i]),
                                   res.boxes.xyxy[i].cpu().numpy(), mask, model_idx))

        # best_v2 never saw scissors/pen, so it labels them as whatever looks
        # closest (scissors -> hinge 0.75, golden_screw 0.68 in testing). Drop
        # any main-model hit that sits on an extra-model object, or "hinge"
        # would point at the scissors.
        extra_boxes = [d[2] for d in detections if d[4] > 0]
        detections = [d for d in detections
                      if d[4] > 0 or d[0] in NEVER_PICK_CLASSES
                      or all(overlap_ratio(d[2], b) < 0.5 for b in extra_boxes)]
        detections = [d[:4] for d in detections]
        detections.sort(key=lambda d: -d[1])  # highest confidence first

        if not detections:
            self.get_logger().info(
                f'Raw YOLO output: 0 detections above threshold '
                f'(requested target_class="{target_class}"). '
                f'Camera saw nothing above threshold -- check the tray is in frame '
                f'and the camera_device parameter points at the right device.')
            return False

        raw_detections = [(c, round(p, 2)) for c, p, _, _ in detections]
        self.get_logger().info(f'Raw YOLO output ({len(raw_detections)} boxes): {raw_detections}')

        chosen = None
        for det in detections:
            cls_name, conf, (bx1, by1, bx2, by2), _ = det
            # Hard exclusion: never let a NEVER_PICK_CLASSES detection (e.g.
            # the ArUco marker) be selected as the pick target, even on an
            # unfiltered request. This is enforced here, not just by
            # omission from SCREW_DATABASE, so it can't be bypassed by
            # accident.
            if cls_name in NEVER_PICK_CLASSES:
                continue
            if target_class and cls_name != target_class:
                continue
            # Reject hits outside the table/workspace (robot base, cable, the
            # floor at the frame edge) before they can block a real object
            # with a lower score.
            wx, wy = world((bx1 + bx2) / 2.0, (by1 + by2) / 2.0)
            if (not (WS_X_MIN <= wx <= WS_X_MAX and WS_Y_MIN <= wy <= WS_Y_MAX)
                    or math.hypot(wx, wy) < ROBOT_BASE_EXCLUSION_M):
                self.get_logger().info(
                    f"Skipping {cls_name} ({conf:.2f}) at "
                    f"x={wx:.3f} y={wy:.3f} m -- outside workspace / on the robot base.")
                continue
            chosen = det
            break

        if chosen is None:
            self.get_logger().info(
                f'{len(raw_detections)} object(s) detected, but none matched '
                f'requested target_class="{target_class}". Raw classes seen: '
                f'{[c for c, _ in raw_detections]}')
            return False

        yolo_class, confidence, xyxy, mask = chosen
        xyxy = xyxy.astype(int)
        x1, y1, x2, y2 = max(0, xyxy[0]), max(0, xyxy[1]), min(w, xyxy[2]), min(h, xyxy[3])
        roi = frame[y1:y2, x1:x2]

        # Use the segmentation mask -- not the axis-aligned box -- for the
        # centroid and for rotation-invariant length/diameter. This is the
        # fix for the earlier bbox-based measurement, which overestimated
        # both dimensions whenever a screw wasn't perfectly axis-aligned.
        cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        # PIXELS_PER_MM belongs to 640x480 frames; 1280x960 is 1.74x finer.
        ppm = PIXELS_PER_MM * (HD_SCALE if (w, h) == HD_SIZE else 1.0)
        calculated_length = (x2 - x1) / ppm
        calculated_diameter = (y2 - y1) / ppm

        if mask is not None:
            ys, xs = np.where(mask > 0)
            if len(xs) > 10:
                cx, cy = float(xs.mean()), float(ys.mean())
                if yolo_class not in PICK_AT_CENTROID_CLASSES and not mask[int(cy), int(cx)]:
                    cx, cy = inner_pick_point(mask)
                    self.get_logger().info(
                        f"Centroid of {yolo_class} is off the part -- picking at the "
                        f"innermost mask point instead.")
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                largest = max(contours, key=cv2.contourArea)
                (_, (rw, rh), _) = cv2.minAreaRect(largest)
                calculated_length = max(rw, rh) / ppm
                calculated_diameter = min(rw, rh) / ppm

        if tag != 'wrist' and mask is not None:
            # PIXELS_PER_MM is the wrist camera's scale; measure on the table.
            vs_, us_ = np.nonzero(mask)
            if len(us_) >= 3:
                (_, (rw, rh), _) = cv2.minAreaRect(
                    view.to_mm(us_, vs_, w, h).astype(np.float32))
                calculated_length, calculated_diameter = max(rw, rh), min(rw, rh)

        if yolo_class in INSTRUMENT_CLASSES:
            final_class = yolo_class
            explanation = "Instrument class retained directly from YOLO."
        else:
            decision = smart_hardware_resolver(
                yolo_class, calculated_length, calculated_diameter, roi)
            final_class = decision["final_class"]
            explanation = decision["explanation"]

        self.get_logger().info(
            f"YOLO said '{yolo_class}' (conf={confidence:.2f}) -> "
            f"resolved '{final_class}'. {explanation}"
        )

        # WHERE: ArUco homography, not YOLO, decides position. No z here --
        # pick_place_coordinator.py adds Z from pick_place_constants.PICK_Z_M
        # when it builds the pick pose, same as it already does for the
        # color-detection path.
        x_m, y_m = world(cx, cy)
        self.get_logger().info(
            f"Centroid pixel=({cx:.1f},{cy:.1f}) -> x={x_m:.4f}m y={y_m:.4f}m")

        # Two-finger grasp: thinnest cross-section near the centre, and the
        # direction to close the fingers along (see choose_grasp).
        response.has_grasp = False
        response.grasp_width_mm = 0.0   # 0 = unknown (no mask)
        if mask is not None:
            vs_, us_ = np.nonzero(mask)
            pts_mm = view.to_mm(us_, vs_, w, h) if len(us_) else np.zeros((0, 2))
            if len(pts_mm) >= 3:
                # Narrowest outer size of the part, for the opening check on
                # round parts too (washer: its diameter).
                (_, (rw, rh), _) = cv2.minAreaRect(pts_mm.astype(np.float32))
                response.grasp_width_mm = float(min(rw, rh))
        if mask is not None and yolo_class not in PICK_AT_CENTROID_CLASSES:
            grasp = choose_grasp(
                pts_mm, GRIPPER_FINGER_WIDTH_MM,
                GRIPPER_MAX_OPEN_MM, GRASP_CENTRE_WEIGHT, GRASP_MIN_ELONGATION,
                GRASP_CENTRE_ZONE, yolo_class)
            if grasp is None:
                self.get_logger().info(
                    f"Grasp: part is round/small -- centre, gripper not turned "
                    f"(width {response.grasp_width_mm:.1f} mm).")
            else:
                gx, gy = correct_parallax(grasp['x_mm'], grasp['y_mm'],
                                          view.cam_centre, self.object_height_mm)
                x_m, y_m = gx / 1000.0, gy / 1000.0
                response.has_grasp = True
                response.grasp_yaw_deg = grasp['yaw_deg']
                response.grasp_width_mm = grasp['width_mm']
                self.get_logger().info(
                    f"Grasp ({grasp['where']}): x={x_m:.4f}m y={y_m:.4f}m, fingers close along "
                    f"{grasp['yaw_deg']:.1f} deg, part width {grasp['width_mm']:.1f} mm")
                if not grasp['fits']:
                    self.get_logger().warn(
                        f"Grasp: narrowest spot ({grasp['width_mm']:.1f} mm) is wider "
                        f"than GRIPPER_MAX_OPEN_MM={GRIPPER_MAX_OPEN_MM} mm.")

        response.found = True
        response.object_class = final_class
        response.x = x_m
        response.y = y_m
        response.confidence = confidence
        self.get_logger().info(f'Found "{final_class}" with the {tag} camera.')
        return True

    def _save_frames(self, frame, results, tag='wrist'):
        if not self.save_dir:
            return
        stamp = time.strftime('%Y%m%d_%H%M%S')
        cv2.imwrite(os.path.join(self.save_dir, f'{stamp}_{tag}_raw.jpg'), frame)
        annotated = frame.copy()
        for res in results:
            annotated = res.plot(img=annotated)
        cv2.imwrite(os.path.join(self.save_dir, f'{stamp}_{tag}_pred.jpg'), annotated)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VisionDetectNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()