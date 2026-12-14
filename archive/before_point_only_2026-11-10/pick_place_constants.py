#!/usr/bin/env python3
"""
pick_place_constants.py

Single source of truth for constants shared between surgical_control_server
and pick_place_coordinator. Import from here in BOTH places -- do not
copy-paste these values again. Several bugs earlier in this project traced
directly back to the same constant (orientation quaternion, units) being
hardcoded independently in multiple files and drifting apart when one got
updated and the other didn't.
"""

# ── Parked / observation pose (2026-07-27 SmartPad ground truth, latest) ────
# The homography (aruco_homography.npy) was solved with the arm at EXACTLY
# this pose. Detection is only valid here -- any other pose invalidates the
# calibration silently (no error, just wrong coordinates). The coordinator
# moves here automatically before every /detect_object call so this is no
# longer a manual "remember to jog there" step.
#
# Cartesian target -- park move goes through MoveIt's Cartesian position +
# orientation constraint, same as every other motion in this pipeline.
#
# Re-run aruco_homography.npy with the arm at THIS pose before trusting
# detections -- any park pose change invalidates the prior calibration.
#
# From SmartPad "Actual position" readout (base frame):
#   X=276.98mm  Y=-7.26mm  Z=1096.98mm  A=-178.22°  B=40.58°  C=-179.49°
# Quaternion calculated using the same ZYX Euler convention as the previous PARK pose.
PARK_X_M = 0.27698
PARK_Y_M = -0.00726
PARK_Z_M = 1.09698
PARK_ORI_X = -0.013026
PARK_ORI_Y = 0.937851
PARK_ORI_Z = 0.001212
PARK_ORI_W = 0.346792

# Park as JOINT values (KRC axis readout, degrees; ROS joint_N == A_N).
# The Cartesian park pose above has several IK solutions (wrist flip
# A4/A5/A6, A6 +-360 deg). They put the flange in the same place, but the
# wrist camera sits differently in each (cable pull / mount play) -- seen
# 2026-10-27 as 0-35 mm of homography drift between runs. Parking by these
# joints always lands in the SAME configuration the homography was solved
# at (aruco_homography.npy, 2026-10-27). Re-calibrate if you change them.
PARK_JOINTS_DEG = (2.170129, -100.399109, 54.750122, -2.067284, 95.106186, 2.817044)

# ── Gripper-calibrated orientation (2026-07-27 SmartPad ground truth) ────────
# Same SmartPad readout as PARK_ORI above (A=-173.42 B=28.68 C=-179.71) --
# pick orientation set to match park orientation per explicit instruction.
ORI_X = -0.0550
ORI_Y = 0.9673
ORI_Z = 0.0118
ORI_W = 0.2474
ORIENTATION_TOLERANCE_RAD = 0.2

# ── Pick XY offset: tool0 -> suction-cup tip (base frame, metres) ───────────
# MoveIt (kr6_r900_2, verified 2026-10-27: its FK matches the KRC $POS_ACT
# to 0.01 mm) positions tool0 == the KUKA flange frame, not the cup. The
# pick orientation is fixed, so any cup offset is a CONSTANT XY shift.
# Measure it if picks still land off-centre:
#   1. put a cube exactly on a marker whose base-frame XY you know,
#   2. run a pick, stop at contact, measure cup-centre minus cube-centre
#      (dx, dy) in base-frame axes,
#   3. subtract (dx, dy) from the values below; repeat at 2-3 places.
# The old hardcoded `x - 0.01` was compensating a stale homography (camera
# had shifted ~1 deg on its mount, vision read X ~20 mm too far), so after
# the 2026-10-27 recalibration this starts at zero.
PICK_OFFSET_X_M = 0.000
PICK_OFFSET_Y_M = 0.000

# ── Default pick height for color cubes ───────────────────────────────────
# Color cubes are the current default suction-gripper target with a fixed
# height of 60 mm. Other object classes can override this with their own
# specific pick height below.
PICK_Z_M = 0.08200  # metres, base_link frame
PICK_Z_M_CLAMP = 0.07915  # metres, base_link frame
PICK_Z_M_WASHER = 0.05631  # metres, base_link frame
# Flat parts lying on the plate (screws, hinge, pen, scissors): washer contact
# height plus their extra thickness. Estimated, not touched off -- only used
# for pointing for now (POINT_ONLY_MODE), which stays POINT_HOVER_M above it.
PICK_Z_M_FLAT = 0.06500  # metres, base_link frame
FLAT_CLASSES = ('screw', 'hinge', 'pen', 'scissors')

# ── Point-only mode (2026-10-27) ──────────────────────────────────────────
# The current suction cup can't hold the pen / scissors and will be replaced.
# Until then the arm only POINTS: goes above the detected object, descends to
# POINT_HOVER_M above its contact height, waits POINT_DWELL_S, goes back up
# and parks. No gripper command, no planning-scene attach. Read by BOTH
# control_server (motion) and pick_place_coordinator (it doesn't loop for
# "more" after a point, the object is still there). Set False to pick again.
POINT_ONLY_MODE = False  # Legacy global switch; keep disabled.
POINT_ONLY_CLASSES = {"scissors", "pen"}
POINT_HOVER_M = 0.050
POINT_DWELL_S = 2.0

def is_point_only_object(object_name: str) -> bool:
    name = (object_name or '').strip().lower()
    return name in POINT_ONLY_CLASSES or POINT_ONLY_MODE


def get_pick_z_for_object(object_name: str) -> float:
    """Return the appropriate pick height for a known object class."""
    name = (object_name or '').strip().lower()
    if name.endswith('_cube'):
        return PICK_Z_M
    if 'clamp' in name:
        return PICK_Z_M_CLAMP
    if 'washer' in name:
        return PICK_Z_M_WASHER
    if name in FLAT_CLASSES:
        return PICK_Z_M_FLAT
    return PICK_Z_M

# ── Fixed handoff / drop-off pose ─────────────────────────────────────────
# Single constant point -- every object goes to the same place, no per-color
# spacing. If cubes need to be kept apart (stacking/collision risk), revisit
# this later; for now it's one point as specified.
HANDOFF_X_M = 0.14275
HANDOFF_Y_M = -0.74651
HANDOFF_Z_M = -0.01726

# ── Safety / transit ──────────────────────────────────────────────────────
APPROACH_CLEARANCE_M = 0.120
Z_SAFE_M = 0.250

# ── Workspace bounds ──────────────────────────────────────────────────────
# Updated 2026-07-XX to match the actual physical table/detection region
# (X: 0 to 59cm from robot base, Y: +-37cm), replacing the old bounds that
# were sized around the original green instrument mat + a stretch to reach
# the handoff point. See note below re: this being a coarse sanity check,
# NOT a substitute for the real reachability limits already characterized
# in axis_sweep.py.
WS_X_MIN, WS_X_MAX = 0.00, 0.59
WS_Y_MIN, WS_Y_MAX = -0.37, 0.37
WS_Z_MIN, WS_Z_MAX = 0.030, 0.600

def park_joint_constraints(tolerance_rad=0.001):
    """MoveIt goal Constraints for PARK_JOINTS_DEG (shared by the
    coordinator and the control server, so both park identically)."""
    import math
    from moveit_msgs.msg import Constraints, JointConstraint
    c = Constraints()
    for i, deg in enumerate(PARK_JOINTS_DEG):
        jc = JointConstraint()
        jc.joint_name = f'joint_{i + 1}'
        jc.position = math.radians(deg)
        jc.tolerance_above = tolerance_rad
        jc.tolerance_below = tolerance_rad
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    return c
