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
# The park MOVE uses PARK_JOINTS_DEG below (joint-space goal). The Cartesian
# values here only record the SmartPad readout.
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
# SmartPad readout A=-173.42 B=28.68 C=-179.71. NOT the same as PARK_ORI:
# the flange axis is tilted 28.7 deg from vertical here, 40.6 deg at park.
ORI_X = -0.0550
ORI_Y = 0.9673
ORI_Z = 0.0118
ORI_W = 0.2474
ORIENTATION_TOLERANCE_RAD = 0.2
# 2026-11-25: ORI_* above (old tilted gripper) is no longer used for motion;
# picks AND point-only moves use PICK_ORI_* below.

# ── Pick orientation for the two-finger gripper (2026-11-25) ───────────────
# Gripper almost vertical, exactly as the table was touched off on the
# SmartPad (Tool 0, Base 0): mean of 10 points A=177.81 B=-2.88 C=-179.49.
# The straight fingers sit right under the flange, so no XY tilt offset.
PICK_ORI_X = -0.019017
PICK_ORI_Y = -0.999492
PICK_ORI_Z = 0.003993
PICK_ORI_W = 0.025246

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

# ── Pick (grip) height, two-finger gripper (2026-11-25) ────────────────────
# Flange (tool0) Z at which the fingers close, touched off on the SmartPad at
# 10 points over the whole table with PICK_ORI (Tool 0, Base 0):
#   min 132.19 mm (pt 9, Y=+349)  max 132.83 mm (pt 2, Y=-346)  spread 0.64 mm
# Table is flat -> ONE height for every object (flat parts, 1 cm fingers).
# The HIGHEST point is used so the fingers never press into the table; on the
# Y+ side they stay <=0.64 mm above it.
# Old suction-cup values (DO NOT use with the new gripper -- they are 5-7 cm
# below the table for it): cube 0.08200, clamp 0.07915, washer 0.05631,
# flat 0.06500.
PICK_Z_M = 0.13283  # metres, base_link frame
PICK_Z_M_CLAMP = PICK_Z_M
PICK_Z_M_WASHER = PICK_Z_M
# Flat parts: washer contact height plus their extra thickness. Estimated,
# not touched off. Note: hinge uses it for a real pick when
# POINT_ONLY_MODE = False. 'screw' never matches the real labels
# (golden_screw, black_screw), so those fall through to PICK_Z_M.
PICK_Z_M_FLAT = PICK_Z_M
FLAT_CLASSES = ('screw', 'hinge', 'pen', 'scissors')

# ── Point-only mode (2026-11-10) ──────────────────────────────────────────
# True: EVERY object is only shown, for safety while the new gripper is being
# built. Sequence: park -> READY_JOINTS_DEG -> above the object at POINT_Z_M
# -> wait POINT_DWELL_S -> park. No descent, no gripper, no planning-scene
# attach, no handoff. Read by control_server and pick_place_coordinator.
#
# False: the full pick-and-place sequence runs again (control_server._run_task
# is unchanged), and only POINT_ONLY_CLASSES are still just shown.
POINT_ONLY_MODE = True
POINT_ONLY_CLASSES = {"scissors", "pen"}

# Fixed tool0 (flange) height for pointing, same for every object. A straight
# 150 mm gripper at the ORI tilt reaches 132 mm below the flange.
POINT_Z_M = 0.250
POINT_DWELL_S = 2.0

# MoveIt runs on fake hardware and gripper_bridge forwards each plan's final
# point, so the real arm is not tracked. Planning at this speed keeps the
# simulated arm from finishing long before the real one (bridge velocity
# should stay >= POINT_VEL), and POINT_PARK_SETTLE_S gives the real arm time
# to stop at park before the next detection.
POINT_VEL = 0.10
POINT_PARK_SETTLE_S = 2.0

# Known-good arm configuration above the table centre (joints sent to the real
# arm on 2026-11-05, wrist near zero). Going here first means IK for the
# object is solved from a nearby start, instead of from park, where it landed
# on a different wrist/elbow branch from run to run.
READY_JOINTS_DEG = (-7.4, -49.4, 134.9, -1.6, -24.2, 0.8)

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
# WS_Z_MIN raised 2026-11-25 (was 0.030 = deep inside the table for the new
# gripper): the control server refuses any pick lower than this, so a wrong
# height can't drive the fingers into the table. Lowest touch-off = 0.13219.
WS_Z_MIN, WS_Z_MAX = 0.1320, 0.600

def park_joint_constraints(tolerance_rad=0.001):
    """MoveIt goal Constraints for PARK_JOINTS_DEG (shared by the
    coordinator and the control server, so both park identically)."""
    return _joint_constraints(PARK_JOINTS_DEG, tolerance_rad)


def ready_joint_constraints(tolerance_rad=0.001):
    """MoveIt goal Constraints for READY_JOINTS_DEG."""
    return _joint_constraints(READY_JOINTS_DEG, tolerance_rad)


def _joint_constraints(joints_deg, tolerance_rad):
    import math
    from moveit_msgs.msg import Constraints, JointConstraint
    c = Constraints()
    for i, deg in enumerate(joints_deg):
        jc = JointConstraint()
        jc.joint_name = f'joint_{i + 1}'
        jc.position = math.radians(deg)
        jc.tolerance_above = tolerance_rad
        jc.tolerance_below = tolerance_rad
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    return c
