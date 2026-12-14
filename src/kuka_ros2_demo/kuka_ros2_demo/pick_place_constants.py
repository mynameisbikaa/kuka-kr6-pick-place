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
# 2026-12-02 new park: read straight from the controller (EKI state port
# 54601, $POS_ACT / $AXIS_ACT, base frame), camera = Logitech C270:
#   X=255.79mm  Y=-37.32mm  Z=1043.96mm  A=-179.64°  B=43.74°  C=179.46°
#   joints A1..A6 = 11.2645, -108.4490, 70.6133, -8.5776, 84.8303, 9.2465
# Park 2026-11-26 (gripper vertical, C310): X=175.95 Y=-0.64 Z=988.37
# A=177.85 B=5.37 C=-179.44, joints (-0.1898, -114.1357, 78.8979, 0.8979,
# 119.892, -1.8822) -- copy in ~/kuka_ws/archive/before_new_park_c270_2026-12-02.
# Quaternion from the same ZYX Euler convention (FK of the joints below
# reproduces this pose to 0.01 mm / 0.01 deg).
# Previous park (2026-10-27): X=276.98 Y=-7.26 Z=1096.98 A=-178.22 B=40.58
# C=-179.49, joints (2.170129, -100.399109, 54.750122, -2.067284, 95.106186,
# 2.817044) -- copy in ~/kuka_ws/archive/before_new_park_2026-11-26.
PARK_X_M = 0.255789
PARK_Y_M = -0.037315
PARK_Z_M = 1.043963
PARK_ORI_X = -0.004689
PARK_ORI_Y = 0.928022
PARK_ORI_Z = 0.005543
PARK_ORI_W = 0.372455

# Park as JOINT values (degrees; ROS joint_N == A_N).
# The Cartesian park pose above has several IK solutions (wrist flip
# A4/A5/A6, A6 +-360 deg). They put the flange in the same place, but the
# wrist camera sits differently in each (cable pull / mount play) -- seen
# 2026-10-27 as 0-35 mm of homography drift between runs. Parking by these
# joints always lands in the SAME configuration the homography was solved
# at. Re-calibrate if you change them.
# 2026-11-26: solved by IK from the SmartPad Cartesian readout (the solution
# nearest the old park, no wrist flip) -- NOT read off the pendant. Compare
# with the pendant's axis readout A1..A6 at the park pose.
# aruco_homography.npy re-solved at this pose (9 markers, mean 0.85 mm).
# 2026-12-02: read from the controller ($AXIS_ACT), not solved by IK.
PARK_JOINTS_DEG = (11.264502, -108.449020, 70.613304, -8.577576, 84.830307, 9.246487)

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

# ── Pick orientation for the two-finger gripper ─────────────────────────────
# 2026-11-26: EXACTLY vertical (tool0 Z straight down, B=0 C=180), the new
# gripper is perpendicular to the flange. Keeps the heading A=177.81 of the
# 2026-11-25 touch-off (which was A=177.81 B=-2.88 C=-179.49, i.e. ~3 deg
# tilted -- carried over from the previous gripper; that put the fingertips
# ~7 mm toward the robot base). Old values: (-0.019017, -0.999492, 0.003993,
# 0.025246), copy in ~/kuka_ws/archive/before_vertical_c270_2026-11-26.
# 2026-12-02 NEW TILTED GRIPPER: flange tilted 45 deg (same orientation as
# the park), from the user's touch-offs over markers 8, 5, 1:
#   A=-179.59 B=43.70 C=179.49 (Tool 0, Base 0).
# Previous (vertical) values: (-0.019136, -0.999817, 0.0, 0.0), copy in
# ~/kuka_ws/archive/before_tilted_gripper_2026-12-02.
PICK_ORI_X = -0.004993
PICK_ORI_Y = 0.928140
PICK_ORI_Z = 0.005446
PICK_ORI_W = 0.372157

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
# 2026-12-02 new tilted gripper, touch-off with PICK_ORI over markers:
#   marker 8 145.22 mm, marker 5 145.15 mm, marker 1 144.69 mm -> highest.
# (5 more points at A=-175.3 B=45.0 gave 144.20-144.37 mm: table flat.)
# Was 0.13283 for the vertical gripper.
PICK_Z_M = 0.14522  # metres, base_link frame -- flange height AT WHICH TO GRIP (user, not the table surface)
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
POINT_ONLY_MODE = False   # 2026-12-02: lift test with the tilted gripper (point test + marker test OK)
POINT_ONLY_CLASSES = set()   # was {"scissors", "pen"}: they may be picked now

# ── Lift test (2026-11-26) ─────────────────────────────────────────────────
# First real picks: grip the part, lift it LIFT_TEST_Z_M (flange), hold
# LIFT_TEST_HOLD_S, put it back on the SAME spot, open, park. No handoff:
# HANDOFF_* re-measured 2026-12-02 for the tilted gripper; False now runs
# control_server._run_handoff (joint goals), not the old Cartesian sequence.
# One lift per command (the part stays on the table).
LIFT_TEST_MODE = True    # 2026-12-02: handoff trial with scissors WORKED (user); back to lift test for model tests
LIFT_TEST_Z_M = 0.250
LIFT_TEST_HOLD_S = 1.0   # 2026-12-10 speed-up (user): was 2.0
# Extra height above PICK_Z_M when gripping. 0: the user's 2026-11-25
# SmartPad values ARE the grip height (how low the gripper must go), not
# the table surface (user, 2026-11-26 -- 3 mm extra was too high).
GRIP_TIP_HEIGHT_M = 0.0
GRIP_CLOSE_S = 1.0          # wait for the pneumatic fingers

# Fixed tool0 (flange) height for pointing, same for every object. A straight
# 150 mm gripper at the ORI tilt reaches 132 mm below the flange.
POINT_Z_M = 0.250
POINT_DWELL_S = 1.0   # 2026-12-10 speed-up (user): was 2.0

# MoveIt runs on fake hardware and gripper_bridge forwards each plan's final
# point, so the real arm is not tracked. Planning at this speed keeps the
# simulated arm from finishing long before the real one (bridge velocity
# should stay >= POINT_VEL), and POINT_PARK_SETTLE_S gives the real arm time
# to stop at park before the next detection.
POINT_VEL = 0.15   # 2026-11-26: was 0.10; site limit for the real arm is 15% (user) -- keep the bridge velocity at 0.15 too
POINT_PARK_SETTLE_S = 0.3   # 2026-12-10 (user): was 2.0; vision_detect_node now waits for a still camera at park itself

# Known-good arm configuration above the table centre (joints sent to the real
# arm on 2026-11-05, wrist near zero). Going here first means IK for the
# object is solved from a nearby start, instead of from park, where it landed
# on a different wrist/elbow branch from run to run.
READY_JOINTS_DEG = (-7.4, -49.4, 134.9, -1.6, -24.2, 0.8)

# ── Two-finger grasp choice (2026-11-26) ──────────────────────────────────
# vision_detect_node picks the narrowest cross-section of the part that is
# close to its centre and reports the direction the fingers must close
# along; control_server turns the gripper about the vertical to match.
#
# GRIPPER_JAW_AXIS: which tool0 axis the fingers close along ('x' or 'y').
# NOT MEASURED YET -- check with a point-only run: above the object the
# fingers must sit on either side of it. If they line up along it instead,
# switch to the other axis.
GRIPPER_JAW_AXIS = 'y'  # 2026-11-26: 'x' tested on a pen -> fingers lined up ALONG it
# Fingertip distance below tool0 (touch-off 2026-11-25: flange 132 mm above
# the table with the fingers on it). Used to keep the fingertip -- not the
# flange -- on the same spot when the wrist turns.
GRIPPER_TIP_LENGTH_M = 0.132   # old vertical gripper; NOT used for the pose any more
# 2026-12-02: fingertip (centre between the fingers) minus flange, base-frame
# XY in metres, at PICK_ORI with the wrist NOT turned. Measured: centre between
# the fingers put over markers 8 / 5 / 1 -> (12.3,3.7) (12.7,4.0) (14.5,4.3) mm,
# spread +-1.3 mm. Turning the wrist about the vertical turns this vector.
GRIPPER_TIP_OFFSET_XY_M = (0.01319, 0.00401)
# Finger width along the part (1 cm fingers): the opening needed is the
# widest bit of the part under the whole finger, not a single line.
GRIPPER_FINGER_WIDTH_MM = 10.0
# Fingers open 15 mm (user, 2026-11-26). Vision is only good to a few mm,
# so keep GRASP_MARGIN_MM spare: a part wider than GRIPPER_MAX_OPEN_MM is
# not picked (the fingers would land on top of it). None = no limit.
GRIPPER_OPEN_MM = 15.0
GRASP_MARGIN_MM = 3.0
# 2026-12-02 (user): parts up to 15 mm may be picked -- no spare margin
# (was GRIPPER_OPEN_MM - GRASP_MARGIN_MM = 12 mm).
GRIPPER_MAX_OPEN_MM = 15.0
# Trade-off "thin" vs "near the centre": 1 mm further from the centre of
# mass must save this many mm of width to be worth it.
GRASP_CENTRE_WEIGHT = 0.3
# Parts rounder than this (major/minor spread ratio) have no preferred
# direction -> centre of mass, gripper not turned (washer).
GRASP_MIN_ELONGATION = 1.5
# Search for the grasp only within this central fraction of the part's
# length: pointed ends (pen tip, scissor tips) are the narrowest spots but
# the worst place to grip.
GRASP_CENTRE_ZONE = 0.5


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _quat_rotate(q, v):
    x, y, z, _ = _quat_mul(_quat_mul(q, (v[0], v[1], v[2], 0.0)),
                           (-q[0], -q[1], -q[2], q[3]))
    return x, y, z


def pick_pose_for_yaw(tip_x, tip_y, flange_z, yaw_deg=None):
    """Flange (tool0) pose for a pick/point at fingertip XY (tip_x, tip_y).

    yaw_deg: base-frame direction the fingers must close along; the wrist
    turns by at most +-90 deg (the jaw is symmetric). None = PICK_ORI as is.

    Tool-tilt correction (2026-11-26): the flange XY is shifted so the
    FINGERTIP (GRIPPER_TIP_LENGTH_M along tool0 Z) lands on the target, for
    any orientation. With PICK_ORI exactly vertical the shift is ~0; it only
    matters if the orientation is tilted.
    Returns (x, y, z, dict(qx,qy,qz,qw), turn_deg)."""
    import math
    q0 = (PICK_ORI_X, PICK_ORI_Y, PICK_ORI_Z, PICK_ORI_W)
    turn = 0.0
    q = q0
    if yaw_deg is not None:
        axis = (1.0, 0.0, 0.0) if GRIPPER_JAW_AXIS == 'x' else (0.0, 1.0, 0.0)
        jx, jy, _ = _quat_rotate(q0, axis)
        jaw_now = math.degrees(math.atan2(jy, jx))
        turn = (yaw_deg - jaw_now + 90.0) % 180.0 - 90.0
        h = math.radians(turn) / 2.0
        q = _quat_mul((0.0, 0.0, math.sin(h), math.cos(h)), q0)
    # 2026-12-02 tilted gripper: measured fingertip offset (base XY at
    # PICK_ORI) turned with the wrist about the vertical. The vertical part
    # of the offset does not change with that turn, so flange_z stays.
    t = math.radians(turn)
    ox, oy = GRIPPER_TIP_OFFSET_XY_M
    dx = ox * math.cos(t) - oy * math.sin(t)
    dy = ox * math.sin(t) + oy * math.cos(t)
    return (tip_x - dx, tip_y - dy, flange_z,
            dict(qx=q[0], qy=q[1], qz=q[2], qw=q[3]), turn)


def pose_for_turn(tip_x, tip_y, flange_z, turn_deg):
    """Flange pose with the wrist turned EXACTLY turn_deg about the vertical
    from PICK_ORI (no +-90 folding, unlike pick_pose_for_yaw): for the tray
    release, where the held part must keep its tip direction. The fingertip
    lands on (tip_x, tip_y). Returns (x, y, z, dict(qx,qy,qz,qw))."""
    import math
    q0 = (PICK_ORI_X, PICK_ORI_Y, PICK_ORI_Z, PICK_ORI_W)
    h = math.radians(turn_deg) / 2.0
    q = _quat_mul((0.0, 0.0, math.sin(h), math.cos(h)), q0)
    t = math.radians(turn_deg)
    ox, oy = GRIPPER_TIP_OFFSET_XY_M
    dx = ox * math.cos(t) - oy * math.sin(t)
    dy = ox * math.sin(t) + oy * math.cos(t)
    return (tip_x - dx, tip_y - dy, flange_z,
            dict(qx=q[0], qy=q[1], qz=q[2], qw=q[3]))


# ── Mayo tray (2026-12-04) ─────────────────────────────────────────────────
# Geometry and slots: tray_layout.py. True = DRY RUN: for each planned part
# the arm goes above the part (turned for the grasp), then above its slot at
# the tray travel height, already turned for the release, waits, parks. No
# descent, no gripper. Shows slots, order and wrist turns safely first.
TRAY_DRY_RUN = False   # 2026-12-04 user: first real transfer (dry runs OK, incl. x=-67 slot)
TRAY_DRY_DWELL_S = 1.0   # 2026-12-10 speed-up (user): was 2.0


def is_one_shot_object(object_name: str) -> bool:
    """Part stays on the table after the task (pointed at, or lift test)
    -> the coordinator must not look for "more" of it."""
    return is_point_only_object(object_name) or LIFT_TEST_MODE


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
# 2026-12-02 NEW (tilted gripper): user jogged to the drop spot on the other
# table, fingers ~1 cm above it, Tool 0 / Base 0:
#   X=127.66 Y=-570.58 Z=58.14  A=-179.61 B=43.73 C=179.49 (= PICK_ORI)
# These are FLANGE (tool0) coordinates at PICK_ORI with the wrist NOT turned.
# Old suction-cup values (0.14275, -0.74651, -0.01726) would drive the new
# fingers into the table -- copy in ~/kuka_ws/archive/before_handoff_2026-12-02.
HANDOFF_X_M = 0.12766
HANDOFF_Y_M = -0.57058
HANDOFF_Z_M = 0.05814
# Handoff path (control_server._run_handoff, joint goals like the lift test,
# because gripper_bridge sends the real arm only each plan's final point):
#   up at pick (LIFT_TEST_Z_M) -> above drop at HANDOFF_TRANSIT_Z_M
#   -> HANDOFF_Z_M + HANDOFF_MID_M -> HANDOFF_Z_M + 0.030 -> HANDOFF_Z_M, open
#   -> back up the same way -> park.
HANDOFF_TRANSIT_Z_M = 0.250
HANDOFF_MID_M = 0.100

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
