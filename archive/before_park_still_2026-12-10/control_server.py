#!/usr/bin/env python3
"""
control_server.py
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Exposes /execute_task (TaskPickPlace.srv).

CHANGES (2026-07-09):
  - ORI, ORIENTATION_TOLERANCE_RAD, and the PARK pose now import from
    kuka_ros2_demo.pick_place_constants instead of being hardcoded
    here separately -- this is the single source of truth shared with
    pick_place_coordinator.py and vision_node.py.
  - PARK is now the SAME pose used as the pre-detection observation
    pose (PARK_X_M/Y_M/Z_M/PARK_ORI_*), not a separate generic resting
    spot. Ending every task there means the arm is already correctly
    positioned for the next detection cycle -- no extra hop through
    two different "park" positions.
  - move_to() now accepts an optional `orientation` dict, defaulting to
    the pick/place gripper orientation (ORI). The final park step passes
    PARK_ORI explicitly, since the observation pose's orientation is
    genuinely different from the pick/place orientation.

CHANGES (2026-07-28):
  - Split the old step 3 ("PTP arc to above place") into 3a/3b: a LIN
    straight-up retract to transit_z at the PICK xy, followed by a PTP
    transit to above place -- both now happen at the same safe height.
    Previously a single PTP went directly from the low pick-contact
    pose to (dx, dy, transit_z). PTP interpolates in joint space, not
    Cartesian space, so it made no guarantee about the tool's path
    between those two points -- in practice this caused a low sweep
    toward +X that could clip the workspace/tray on the way up. Since
    the tool is now already at transit_z before any horizontal PTP
    crossing happens, there is nothing below it left to hit. Mirrors
    the retract-then-transit pattern already used on the place side
    (steps 5 -> "park").

Gripper architecture
────────────────────
  This node does NOT open an EKI socket. Instead it publishes
  gripper commands on /gripper_cmd (std_msgs/Int8: 1=ON, 0=OFF).
  gripper_bridge.py subscribes to that topic and fires the EKI
  packet through its own motion socket — the one that also sends
  robot motion commands. This avoids the EKI single-client-per-
  channel constraint that would otherwise block motion commands.

Z reference values (tool0, base_link frame, with gripper mounted)
──────────────────────────────────────────────────────────────────
  Pick heights come from pick_place_constants.get_pick_z_for_object
  (per object class).
  APPROACH_CLEARANCE = 120 mm
  Z_SAFE       = +250 mm    (must be above approach height)

Collision strategy
──────────────────
  Only per-object collision boxes (if ever added) get attached/detached
  around the grasp. The table/tray surface is NOT added as a static
  collision object -- it previously caused link_5/6 collision during
  LIN descent and a remove/restore workaround caused an executor
  deadlock (blocking spin_until_future_complete inside async). The
  attach_object()/detach_object() sequence still functions correctly
  with no static world objects present.

Point-only sequence (POINT_ONLY_MODE, see pick_place_constants)
───────────────────────────────────────────────────────────────
  1.  PTP (joints) to READY_JOINTS_DEG
  2.  PTP above object at POINT_Z_M, wait POINT_DWELL_S
  3.  PTP (joints) to PARK, wait POINT_PARK_SETTLE_S
  No descent, no gripper command, no handoff.

Pick-and-place sequence (7 steps, POINT_ONLY_MODE = False)
──────────────────────────────────────────────────────────
  1.  PTP to pick XY at transit_z
  2.  LIN down to contact
  3a. Gripper ON → LIN straight up to transit_z at pick XY
  3b. PTP transit → above place (same safe height, no descent involved)
  4.  PTP down to place contact (see move_to() call for why -- not LIN)
  5.  Gripper OFF → LIN retract
  6.  PTP to PARK (== observation pose, PARK_ORI orientation)

Velocity
────────
  VEL_TRANSIT = 50%  (pick-and-place: long PTP transits, park)
  VEL_NEAR    = 20%  (pick-and-place: approach, contact, retract)
  POINT_VEL   = 10%  (every point-only move)
  These scale the MoveIt plan. gripper_bridge sends the real arm only the
  plan's final point, as a PTP at its own `velocity` parameter.
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""

import rclpy
import threading
import time

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from std_msgs.msg import Int8
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    CollisionObject, AttachedCollisionObject, PlanningScene,
    MotionPlanRequest, Constraints,
    PositionConstraint, OrientationConstraint, BoundingVolume,
)
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
from sensor_msgs.msg import JointState
import math
from moveit_msgs.action import MoveGroup
from surgical_msgs.srv import TaskPickPlace

from kuka_ros2_demo.pick_place_constants import (
    ORI_X, ORI_Y, ORI_Z, ORI_W, ORIENTATION_TOLERANCE_RAD,
    PICK_ORI_X, PICK_ORI_Y, PICK_ORI_Z, PICK_ORI_W,
    APPROACH_CLEARANCE_M, Z_SAFE_M,
    WS_X_MIN, WS_X_MAX, WS_Y_MIN, WS_Y_MAX, WS_Z_MIN, WS_Z_MAX,
    PARK_X_M, PARK_Y_M, PARK_Z_M,
    PARK_ORI_X, PARK_ORI_Y, PARK_ORI_Z, PARK_ORI_W,
    get_pick_z_for_object,
    park_joint_constraints, ready_joint_constraints,
    is_point_only_object, POINT_Z_M, POINT_DWELL_S, POINT_VEL,
    POINT_PARK_SETTLE_S,
    pick_pose_for_yaw, PARK_JOINTS_DEG, _joint_constraints,
    LIFT_TEST_MODE, LIFT_TEST_Z_M, LIFT_TEST_HOLD_S, GRIP_TIP_HEIGHT_M, GRIP_CLOSE_S,
    GRIPPER_TIP_OFFSET_XY_M, HANDOFF_TRANSIT_Z_M, HANDOFF_MID_M,
    pose_for_turn, TRAY_DRY_RUN, TRAY_DRY_DWELL_S,
)
from kuka_ros2_demo.tray_layout import (
    TRAY_DROP_Z_M, TRAY_TRANSIT_Z_M, TRAY_MID_M, tray_inner_rect_mm,
)

# ── Frames ────────────────────────────────────────────────────────────────────
FRAME = 'base_link'
TIP   = 'tool0'

GRIPPER_CMD_TOPIC = '/gripper_cmd'

# ── Orientation (imported from pick_place_constants -- single source of truth) ─
# ORI = pick/place orientation (vertical two-finger gripper, 2026-11-25).
# POINT_ORI = the old tilted orientation (no longer used; point-only moves
# use the vertical ORI too since 2026-11-25).
ORI = dict(qx=PICK_ORI_X, qy=PICK_ORI_Y, qz=PICK_ORI_Z, qw=PICK_ORI_W)
POINT_ORI = dict(qx=ORI_X, qy=ORI_Y, qz=ORI_Z, qw=ORI_W)
PARK_ORI = dict(qx=PARK_ORI_X, qy=PARK_ORI_Y, qz=PARK_ORI_Z, qw=PARK_ORI_W)

APPROACH_CLEARANCE = APPROACH_CLEARANCE_M
Z_SAFE = Z_SAFE_M

def approach_z(z_contact: float) -> float:
    return z_contact + APPROACH_CLEARANCE

# ── Workspace bounds (imported) ───────────────────────────────────────────────
# (WS_X_MIN etc. imported directly above)

# ── Park position == observation pose (imported) ─────────────────────────────
PARK_X, PARK_Y, PARK_Z = PARK_X_M, PARK_Y_M, PARK_Z_M

# ── Velocity scaling ──────────────────────────────────────────────────────────
VEL_TRANSIT = 0.15   # 2026-11-26: was 0.5 -- site limit 15% for the real arm
VEL_NEAR    = 0.15   # was 0.2
# Tray run wrist guard (2026-12-04, user OK): A4 kept 15 deg inside its
# +-185 limit, and no wrist joint may change more than this between the
# straight up / down poses of one group (pick group, tray group).
TRAY_A4_LIMIT_DEG = 170.0
TRAY_WRIST_JUMP_MAX_DEG = 30.0

# Planning retries on NO_IK_SOLUTION (KDL IK is randomized -- see move_to()).
IK_RETRIES = 5


def _ros_sleep(node, seconds):
    end = node.get_clock().now().nanoseconds + int(seconds * 1e9)
    while node.get_clock().now().nanoseconds < end:
        time.sleep(0.01)


class ControlServer(Node):

    def __init__(self):
        super().__init__('control_server')
        self.cb = ReentrantCallbackGroup()

        self._move_client = ActionClient(
            self, MoveGroup, '/move_action', callback_group=self.cb)
        self._scene_client = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene')
        self.create_service(
            TaskPickPlace, '/execute_task',
            self.execute_task_callback, callback_group=self.cb)

        self._ik_client = self.create_client(
            GetPositionIK, '/compute_ik', callback_group=self.cb)

        self._task_lock = threading.Lock()

        self._gripper_pub = self.create_publisher(Int8, GRIPPER_CMD_TOPIC, 10)
        self.get_logger().info(f'Publishing gripper commands on {GRIPPER_CMD_TOPIC}')

        self.get_logger().info('Waiting for MoveGroup action server...')
        self._move_client.wait_for_server()
        self.get_logger().info('Waiting for ApplyPlanningScene service...')
        self._scene_client.wait_for_service()
        self.get_logger().info('Control Server online.')

    # ── Gripper ───────────────────────────────────────────────────────────────

    def _send_gripper(self, state: int):
        msg = Int8()
        msg.data = state
        self._gripper_pub.publish(msg)
        label = "ON  (pick)" if state else "OFF (place)"
        self.get_logger().info(f'  [GRIPPER CMD → {label}]')

    # ── Bounds check ──────────────────────────────────────────────────────────

    def _in_bounds(self, x, y, z) -> bool:
        return (WS_X_MIN <= x <= WS_X_MAX and
                WS_Y_MIN <= y <= WS_Y_MAX and
                WS_Z_MIN <= z <= WS_Z_MAX)

    # ── Service callback ──────────────────────────────────────────────────────

    async def execute_task_callback(self, request, response):
        obj = request.object_id
        if not self._task_lock.acquire(blocking=False):
            msg = f'Arm busy — rejected task for "{obj}"'
            self.get_logger().warn(msg)
            response.success = False
            response.message = msg
            return response
        try:
            return await self._run_task(request, response)
        finally:
            self._task_lock.release()

    async def _run_task(self, request, response):
        obj = request.object_id
        self.get_logger().info(f'=== Task: {obj.upper()} ===')

        px = request.pick_pose.position.x
        py = request.pick_pose.position.y
        pz = request.pick_pose.position.z
        dx = request.place_pose.position.x
        dy = request.place_pose.position.y
        dz = request.place_pose.position.z

        if pz <= 0.0:
            requested_z = get_pick_z_for_object(obj)
            self.get_logger().info(
                f'Using object-specific pick height for {obj}: {requested_z:.5f} m')
            pz = requested_z

        # Only the PICK pose gets checked here. It comes from live vision output,
        # which can occasionally be wrong. The PLACE/handoff pose is a fixed,
        # already-proven-safe destination that is intentionally outside the
        # table-region bounds and should not be rejected.
        if not self._in_bounds(px, py, pz):
            return self._fail(response,
                f'pick pose ({px:.3f},{py:.3f},{pz:.3f}) outside workspace')

        # Two-finger grasp: turn the wrist so the fingers close along the
        # direction vision chose; the flange XY shifts so the fingertip
        # stays on the chosen spot.
        # Always through pick_pose_for_yaw: it also shifts the flange so the
        # fingertip, not the flange axis, lands on the target (tool tilt).
        yaw = request.pick_yaw_deg if getattr(request, 'use_pick_yaw', False) else None
        tx, ty = px, py
        px, py, _, pick_ori, turn = pick_pose_for_yaw(px, py, pz, yaw)
        if yaw is not None:
            self.get_logger().info(
                f'  Grasp yaw {yaw:.1f} deg -> wrist turn {turn:+.1f} deg')
        self.get_logger().info(
            f'  Fingertip target ({tx:.4f}, {ty:.4f}) -> flange XY ({px:.4f}, {py:.4f})')

        if getattr(request, 'use_place_turn', False):
            # 2026-12-04 Mayo tray: (dx, dy) = fingertip release point,
            # dz = flange drop height, place_turn_deg = exact wrist turn.
            return await self._run_tray(obj, px, py, pz, pick_ori, dx, dy, dz,
                                        request.place_turn_deg, response)
        if is_point_only_object(obj):
            return await self._run_point(obj, px, py, response, pick_ori)
        if LIFT_TEST_MODE:
            return await self._run_lift_test(obj, px, py, pz, response, pick_ori)
        # 2026-12-02: real pick-and-place with the tilted gripper. The old
        # Cartesian sequence below used ORI (old gripper) for the place legs
        # and a PTP descent, and is kept only for reference.
        return await self._run_handoff(obj, px, py, pz, dx, dy, dz, yaw, response, pick_ori)

        pick_app  = pz + APPROACH_CLEARANCE
        place_app = dz + APPROACH_CLEARANCE
        transit_z = max(pick_app, place_app, Z_SAFE)

        # ── 1. Transit to above pick ──────────────────────────────────────────
        self.get_logger().info('  [1/7] Transit → above pick (PTP)')
        if not await self.move_to(px, py, transit_z, 'PTP', VEL_TRANSIT, pick_ori):
            return self._fail(response, 'Transit to pick column failed')

        # ── 2. LIN down to pick contact ───────────────────────────────────────
        self.get_logger().info('  [2/7] Pick → contact (LIN)')
        await self.remove_object(obj)   # remove before descent so no self-collision
        if not await self.move_to(px, py, pz, 'LIN', VEL_NEAR, pick_ori):
            return self._fail(response, 'Pick contact failed')

        self._send_gripper(1)
        await self.attach_object(obj)
        _ros_sleep(self, 0.5)

        # ── 3a. LIN straight up to safe height at pick XY ─────────────────────
        # PTP interpolates in joint space and gives no guarantee about the
        # Cartesian path between the low pick pose and a distant, higher
        # target -- that previously caused a low sweep toward +X that could
        # clip the workspace/tray. LIN's z increases monotonically, so this
        # leg can't dip below its start height.
        self.get_logger().info('  [3a/7] Retract straight up (LIN)')
        if not await self.move_to(px, py, transit_z, 'LIN', VEL_NEAR, pick_ori):
            return self._fail(response, 'Pick retract failed')

        # ── 3b. Transit → above place (PTP, at safe height only) ──────────────
        # Now that the tool is already at transit_z, a PTP crossing between
        # two points at the same height is safe -- there is nothing below it
        # left to hit.
        self.get_logger().info('  [3b/7] Transit → above place (PTP)')
        if not await self.move_to(dx, dy, transit_z, 'PTP', VEL_TRANSIT):
            return self._fail(response, 'Transit to place column failed')

        # ── 4. Down to place contact (PTP, not LIN -- see note below) ────────
        self.get_logger().info('  [4/7] Place → contact (PTP)')
        if not await self.move_to(dx, dy, dz, 'PTP', VEL_NEAR):
            return self._fail(response, 'Place contact failed')

        self._send_gripper(0)
        await self.detach_object(obj)
        _ros_sleep(self, 0.4)

        # ── 5. LIN retract ────────────────────────────────────────────────────
        self.get_logger().info('  [5/7] Place → retract (LIN)')
        if not await self.move_to(dx, dy, place_app, 'LIN', VEL_NEAR):
            return self._fail(response, 'Place retract failed')

        # ── 6. Park == observation pose (own orientation, NOT gripper ORI) ────
        self.get_logger().info('  [6/7] Parking at observation pose (PTP)')
        await self.move_to_park(VEL_TRANSIT)

        self.get_logger().info(f'=== Complete: {obj.upper()} ===')
        response.success = True
        response.message = f'{obj} transferred OK'
        return response

    async def _ik_from_park(self, x, y, z, ori, seed_deg=None, a4_lim=185.0):
        """IK for tool0 at (x, y, z, ori), seeded with the PARK joints, so the
        answer is the configuration nearest park (same arm/wrist branch).
        Returns joint angles in degrees, or None."""
        if not self._ik_client.service_is_ready():
            self.get_logger().warn('  /compute_ik not available')
            return None
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'manipulator'
        req.ik_request.ik_link_name = TIP
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.nanosec = 500_000_000
        js = JointState()
        js.name = [f'joint_{i}' for i in range(1, 7)]
        seed = list(seed_deg) if seed_deg is not None else list(PARK_JOINTS_DEG)
        js.position = [math.radians(a) for a in seed]
        req.ik_request.robot_state.joint_state = js
        ps = req.ik_request.pose_stamped
        ps.header.frame_id = FRAME
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
        ps.pose.orientation.x = ori['qx']
        ps.pose.orientation.y = ori['qy']
        ps.pose.orientation.z = ori['qz']
        ps.pose.orientation.w = ori['qw']
        res = await self._ik_client.call_async(req)
        if res is None or res.error_code.val != 1:
            code = None if res is None else res.error_code.val
            self.get_logger().warn(f'  IK from park failed (error_code={code})')
            return None
        names = list(res.solution.joint_state.name)
        pos = list(res.solution.joint_state.position)
        try:
            q = [math.degrees(pos[names.index(f'joint_{i}')]) for i in range(1, 7)]
        except ValueError:
            return None
        return self._nearest_wrist(q, seed, a4_lim)

    def _nearest_wrist(self, q, ref=None, a4_lim=185.0):
        """Same pose, wrist angles nearest park. Over the table the vertical
        gripper puts A5 near 0, where (A4, A5, A6) and (A4+180, -A5, A6+180)
        are the same pose and KDL returns either (seen: A4=180), and A6 can
        come back 360 deg off (seen: 316 instead of -44) -- the arm would
        spin the wrist almost a full turn. Pick the combination closest to
        the park joints, within the joint limits; None if there is none."""
        def wrap(a, ref):
            return a - 360.0 * round((a - ref) / 360.0)
        ref = ref if ref is not None else PARK_JOINTS_DEG
        p4, p6 = ref[3], ref[5]
        best = None
        for a4, a5, a6 in ((q[3], q[4], q[5]), (q[3] + 180.0, -q[4], q[5] + 180.0)):
            a4, a6 = wrap(a4, p4), wrap(a6, p6)
            if abs(a4) > a4_lim or abs(a5) > 120.0 or abs(a6) > 350.0:
                continue
            cost = abs(a4 - p4) + abs(a6 - p6)
            if best is None or cost < best[0]:
                best = (cost, [q[0], q[1], q[2], a4, a5, a6])
        if best is None:
            self.get_logger().warn(f'  IK solution outside joint limits: {[round(a, 1) for a in q]}')
            return None
        return best[1]

    async def _run_lift_test(self, obj, px, py, pz, response, pick_ori):
        """Grip, lift, hold, put back on the same spot, open, park.
        All moves are joint goals from IK seeded at park / the pose above,
        wrist kept nearest park (same as point-only)."""
        ori = pick_ori if pick_ori is not None else ORI
        z_grip = pz + GRIP_TIP_HEIGHT_M
        q_up = await self._ik_from_park(px, py, LIFT_TEST_Z_M, ori)
        # Pre-grip 30 mm above: the last 30 mm down/up are then a short
        # joint move that stays vertical (one long PTP drifted 2-4 mm sideways
        # near the table -- enough to push a pen).
        q_pre = await self._ik_from_park(px, py, z_grip + 0.030, ori, q_up) if q_up else None
        q_grip = await self._ik_from_park(px, py, z_grip, ori, q_pre) if q_pre else None
        if q_up is None or q_pre is None or q_grip is None:
            return self._fail(response, 'No IK for the lift test poses')
        r = lambda q: [round(a, 1) for a in q]
        self._send_gripper(0)                     # open before going down
        self.get_logger().info(f'  [1/6] Park → above part (PTP joints {r(q_up)})')
        if not await self.move_to_joints(_joint_constraints(q_up, 0.001), VEL_NEAR, 'ABOVE PART'):
            return self._fail(response, 'Move above part failed')
        if not await self.move_to_joints(_joint_constraints(q_pre, 0.001), VEL_NEAR, 'PRE-GRIP'):
            return self._fail(response, 'Move to pre-grip failed')
        self.get_logger().info(
            f'  [2/6] Down to grip, fingertips {GRIP_TIP_HEIGHT_M*1000:.0f} mm above table '
            f'(PTP joints {r(q_grip)})')
        if not await self.move_to_joints(_joint_constraints(q_grip, 0.001), VEL_NEAR, 'GRIP'):
            return self._fail(response, 'Move down to grip failed')
        self.get_logger().info('  [3/6] Close gripper')
        self._send_gripper(1)
        _ros_sleep(self, GRIP_CLOSE_S)
        self.get_logger().info(f'  [4/6] Lift and hold {LIFT_TEST_HOLD_S:.0f} s')
        if not await self.move_to_joints(_joint_constraints(q_pre, 0.001), VEL_NEAR, 'LIFT 30 mm'):
            return self._fail(response, 'Lift failed')
        if not await self.move_to_joints(_joint_constraints(q_up, 0.001), VEL_NEAR, 'LIFT'):
            return self._fail(response, 'Lift failed')
        _ros_sleep(self, LIFT_TEST_HOLD_S)
        self.get_logger().info('  [5/6] Put it back on the same spot, open')
        if not await self.move_to_joints(_joint_constraints(q_pre, 0.001), VEL_NEAR, 'PRE-PLACE'):
            return self._fail(response, 'Move to pre-place failed')
        if not await self.move_to_joints(_joint_constraints(q_grip, 0.001), VEL_NEAR, 'PUT BACK'):
            return self._fail(response, 'Put back failed')
        self._send_gripper(0)
        _ros_sleep(self, GRIP_CLOSE_S)
        self.get_logger().info('  [6/6] Up and park')
        if not await self.move_to_joints(_joint_constraints(q_pre, 0.001), VEL_NEAR, 'UP 30 mm'):
            return self._fail(response, 'Up after release failed')
        if not await self.move_to_joints(_joint_constraints(q_up, 0.001), VEL_NEAR, 'UP'):
            return self._fail(response, 'Up after release failed')
        if not await self.move_to_park(VEL_NEAR):
            return self._fail(response, 'Park failed')
        _ros_sleep(self, POINT_PARK_SETTLE_S)
        self.get_logger().info(f'=== Lift test done: {obj.upper()} ===')
        response.success = True
        response.message = f'lift test {obj} OK'
        return response

    async def _handoff_joints(self, px, py, pz, dx, dy, dz, yaw, ori):
        """All joint goals of a pick + handoff, solved BEFORE moving (any IK
        failure aborts with the arm still at park). dx, dy, dz: drop pose of
        the flange at PICK_ORI with the wrist not turned (HANDOFF_*). The
        wrist keeps the grasp turn, so the flange XY is shifted to keep the
        FINGERTIP on the measured drop spot."""
        z_grip = pz + GRIP_TIP_HEIGHT_M
        ox, oy = GRIPPER_TIP_OFFSET_XY_M
        hx, hy, _, _, _ = pick_pose_for_yaw(dx + ox, dy + oy, dz, yaw)
        poses = [  # (label, x, y, z) in execution order, pick side then drop side
            ('ABOVE PART', px, py, LIFT_TEST_Z_M),
            ('PRE-GRIP', px, py, z_grip + 0.030),
            ('GRIP', px, py, z_grip),
            ('ABOVE DROP', hx, hy, HANDOFF_TRANSIT_Z_M),
            ('DROP MID', hx, hy, dz + HANDOFF_MID_M),
            ('PRE-DROP', hx, hy, dz + 0.030),
            ('DROP', hx, hy, dz),
        ]
        q = {}
        seed = None
        for label, x, y, z in poses:
            if label == 'ABOVE DROP':
                seed = q['ABOVE PART']
            sol = await self._ik_from_park(x, y, z, ori, seed)
            if sol is None:
                self.get_logger().warn(f'  no IK for {label} ({x:.4f}, {y:.4f}, {z:.4f})')
                return None
            q[label] = sol
            seed = sol
        return q

    async def _run_handoff(self, obj, px, py, pz, dx, dy, dz, yaw, response, pick_ori):
        """Grip like the lift test, carry to the other table, release, park.
        Joint goals only (gripper_bridge forwards each plan's final point as a
        PTP); the low legs are short (30 mm / HANDOFF_MID_M) so they stay
        nearly vertical."""
        ori = pick_ori if pick_ori is not None else ORI
        q = await self._handoff_joints(px, py, pz, dx, dy, dz, yaw, ori)
        if q is None:
            return self._fail(response, 'No IK for the handoff poses')
        r = lambda a: [round(v, 1) for v in a]

        async def go(label, vel=VEL_NEAR):
            self.get_logger().info(f'  → {label} (PTP joints {r(q[label])})')
            return await self.move_to_joints(_joint_constraints(q[label], 0.001), vel, label)

        self._send_gripper(0)                      # open before going down
        self.get_logger().info('  [1/6] Park → above part, down to grip')
        for label in ('ABOVE PART', 'PRE-GRIP', 'GRIP'):
            if not await go(label):
                return self._fail(response, f'Move to {label} failed')
        self.get_logger().info('  [2/6] Close gripper')
        self._send_gripper(1)
        _ros_sleep(self, GRIP_CLOSE_S)
        self.get_logger().info('  [3/6] Lift')
        for label in ('PRE-GRIP', 'ABOVE PART'):
            if not await go(label):
                return self._fail(response, f'Lift ({label}) failed')
        self.get_logger().info('  [4/6] Carry to the other table and lower')
        for label in ('ABOVE DROP', 'DROP MID', 'PRE-DROP', 'DROP'):
            if not await go(label):
                return self._fail(response, f'Move to {label} failed')
        self.get_logger().info('  [5/6] Open')
        self._send_gripper(0)
        _ros_sleep(self, GRIP_CLOSE_S)
        self.get_logger().info('  [6/6] Up and park')
        for label in ('PRE-DROP', 'DROP MID', 'ABOVE DROP'):
            if not await go(label):
                return self._fail(response, f'Up after release ({label}) failed')
        if not await self.move_to_park(VEL_NEAR):
            return self._fail(response, 'Park failed')
        _ros_sleep(self, POINT_PARK_SETTLE_S)
        self.get_logger().info(f'=== Handoff done: {obj.upper()} ===')
        response.success = True
        response.message = f'{obj} transferred OK'
        return response

    # Wrist guard for the tray run (user OK 2026-12-04).
    async def _run_tray(self, obj, px, py, pz, pick_ori, tx, ty, dz, turn, response):
        """Pick like the handoff, release on the tray slot with the wrist
        turned EXACTLY `turn` (the part keeps its tip direction). Every joint
        goal is solved before the arm moves. TRAY_DRY_RUN: only above the
        part, then above the slot at travel height, no descent, no gripper."""
        # Safety: never below the user's lowest tray height, fingertip
        # inside the touched-off tray corners.
        xl, xr, yt, yb = tray_inner_rect_mm(GRIPPER_TIP_OFFSET_XY_M, margin=0.0)
        if dz < TRAY_DROP_Z_M - 1e-6:
            return self._fail(response, f'tray drop z {dz:.4f} below the safe {TRAY_DROP_Z_M:.4f}')
        if not (xl <= tx * 1000.0 <= xr and yb <= ty * 1000.0 <= yt):
            return self._fail(response,
                f'tray release ({tx:.4f}, {ty:.4f}) outside the tray corners')
        ori = pick_ori if pick_ori is not None else ORI
        hx, hy, _, place_ori = pose_for_turn(tx, ty, dz, turn)
        self.get_logger().info(
            f'  Tray: fingertip ({tx:.4f}, {ty:.4f}) wrist turn {turn:+.1f} deg '
            f'-> flange ({hx:.4f}, {hy:.4f}, {dz:.4f})'
            + ('  [DRY RUN]' if TRAY_DRY_RUN else ''))
        z_grip = pz + GRIP_TIP_HEIGHT_M
        # All poses are solved (and wrist-checked) also in the dry run; the
        # dry run only MOVES to ABOVE PART and ABOVE SLOT.
        if True:
            poses = [('ABOVE PART', px, py, LIFT_TEST_Z_M, ori),
                     ('PRE-GRIP', px, py, z_grip + 0.030, ori),
                     ('GRIP', px, py, z_grip, ori),
                     ('ABOVE SLOT', hx, hy, TRAY_TRANSIT_Z_M, place_ori),
                     ('DROP MID', hx, hy, dz + TRAY_MID_M, place_ori),
                     ('PRE-DROP', hx, hy, dz + 0.030, place_ori),
                     ('DROP', hx, hy, dz, place_ori)]
        q, seed = {}, None
        for label, x, y, z, o in poses:
            if label == 'ABOVE SLOT':
                seed = q['ABOVE PART']
            sol = await self._ik_from_park(x, y, z, o, seed, a4_lim=TRAY_A4_LIMIT_DEG)
            # 2026-12-08: seeded from the pose above the part, KDL sometimes
            # returns the arm folded BACKWARDS over the tray (A1 ~ -87) and
            # the slot was refused although reachable (left slots, real run).
            # Then ask again from the park joints with A1 already turned
            # toward the slot: tested on /compute_ik, always the A1 > 0
            # branch. The A1 / wrist checks below still apply.
            if label == 'ABOVE SLOT' and (sol is None or not (0.0 < sol[0] <= 108.0)):
                bearing = min(105.0, max(5.0, -math.degrees(math.atan2(y, x))))
                was = None if sol is None else round(sol[0], 1)
                seed = [bearing] + list(PARK_JOINTS_DEG[1:])
                sol = await self._ik_from_park(x, y, z, o, seed, a4_lim=TRAY_A4_LIMIT_DEG)
                self.get_logger().info(
                    f'  ABOVE SLOT: first IK gave A1={was}; from park with A1={bearing:.0f}: '
                    f'A1={None if sol is None else round(sol[0], 1)}')
            if sol is None:
                return self._fail(response,
                    f'No IK for tray pose {label} ({x:.4f}, {y:.4f}, {z:.4f}), turn {turn:+.1f} '
                    f'(wrist A4 within +-{TRAY_A4_LIMIT_DEG:.0f})')
            # Wrist guard (2026-12-04: the DROP solution flipped A4 -185 -> -5
            # and A6 -3 -> -183 low over the tray with the scissors held, and
            # the real arm stopped there). Inside one group of straight up /
            # down moves the wrist barely moves; a big change there is a
            # wrist flip -> refuse BEFORE anything moves. The transit
            # ABOVE PART -> ABOVE SLOT (high up) is not checked.
            if label not in ('ABOVE PART', 'ABOVE SLOT'):
                jump = max(abs(sol[j] - seed[j]) for j in (3, 4, 5))
                if jump > TRAY_WRIST_JUMP_MAX_DEG:
                    return self._fail(response,
                        f'No IK for tray pose {label}: wrist would turn {jump:.0f} deg '
                        f'(max {TRAY_WRIST_JUMP_MAX_DEG:.0f}) -- wrist flip refused')
            # Tray lies on the -Y side: A1 must be positive and inside the
            # MoveIt limit (+-110 since 2026-12-04) with a margin. A negative A1 there is the arm
            # folded backwards over itself (offline IK found such solutions
            # left of x ~ 0).
            if label not in ('ABOVE PART', 'PRE-GRIP', 'GRIP') and not (0.0 < sol[0] <= 108.0):
                return self._fail(response,
                    f'No IK for tray pose {label}: A1={sol[0]:.1f} deg (needs 0..108)')
            q[label] = sol
            seed = sol
        r = lambda a: [round(v, 1) for v in a]

        async def go(label):
            self.get_logger().info(f'  → {label} (PTP joints {r(q[label])})')
            return await self.move_to_joints(_joint_constraints(q[label], 0.001), VEL_NEAR, label)

        if TRAY_DRY_RUN:
            for label in ('ABOVE PART', 'ABOVE SLOT'):
                if not await go(label):
                    return self._fail(response, f'Move to {label} failed')
                _ros_sleep(self, TRAY_DRY_DWELL_S)
        else:
            self._send_gripper(0)
            for label in ('ABOVE PART', 'PRE-GRIP', 'GRIP'):
                if not await go(label):
                    return self._fail(response, f'Move to {label} failed')
            self._send_gripper(1)
            _ros_sleep(self, GRIP_CLOSE_S)
            for label in ('PRE-GRIP', 'ABOVE PART', 'ABOVE SLOT', 'DROP MID', 'PRE-DROP', 'DROP'):
                if not await go(label):
                    return self._fail(response, f'Move to {label} failed (part still held)')
            self._send_gripper(0)
            _ros_sleep(self, GRIP_CLOSE_S)
            # 2026-12-10 speed-up (user): no stop at DROP MID on the way UP
            # (fingers open, same 30 mm-then-up pattern as the lift test);
            # the way DOWN with the part still stops there.
            for label in ('PRE-DROP', 'ABOVE SLOT'):
                if not await go(label):
                    return self._fail(response, f'Up after release ({label}) failed')
        if not await self.move_to_park(VEL_NEAR):
            return self._fail(response, 'Park failed')
        _ros_sleep(self, POINT_PARK_SETTLE_S)
        self.get_logger().info(f'=== Tray done: {obj.upper()} ===')
        response.success = True
        response.message = f'{obj} on tray' + (' (dry run)' if TRAY_DRY_RUN else '')
        return response

    async def _run_point(self, obj, px, py, response, pick_ori=None):
        """Show the object instead of picking it: stay at POINT_Z_M, never
        descend, never touch the gripper or the planning scene.

        2026-11-26: straight from park to above the object, already turned
        to the grasp angle -- no stop at the READY pose. The goal is a joint
        target solved by IK seeded at park, so the arm stays in the park
        configuration's branch (the reason READY existed). If that IK fails
        or flips the wrist, the old park -> READY -> object path is used."""
        ori = pick_ori if pick_ori is not None else ORI
        q = await self._ik_from_park(px, py, POINT_Z_M, ori)
        if q is not None:
            self.get_logger().info(
                f'  [1/2] Park → above object at z={POINT_Z_M:.3f} m, turned '
                f'(PTP joints {[round(a, 1) for a in q]})')
            if not await self.move_to_joints(
                    _joint_constraints(q, 0.001), POINT_VEL, 'ABOVE OBJECT'):
                return self._fail(response, 'Move above object failed')
        else:
            self.get_logger().warn('  Falling back to park → ready → object.')
            if not await self.move_to_joints(
                    ready_joint_constraints(), POINT_VEL, 'READY'):
                return self._fail(response, 'Move to ready pose failed')
            if not await self.move_to(px, py, POINT_Z_M, 'PTP', POINT_VEL, pick_ori):
                return self._fail(response, 'Move above object failed')
        _ros_sleep(self, POINT_DWELL_S)

        self.get_logger().info('  [2/2] Parking at observation pose (PTP joints)')
        if not await self.move_to_park(POINT_VEL):
            return self._fail(response, 'Park after pointing failed')
        _ros_sleep(self, POINT_PARK_SETTLE_S)

        self.get_logger().info(f'=== Pointed at: {obj.upper()} ===')
        response.success = True
        response.message = f'pointed at {obj}'
        return response

    def _fail(self, response, msg):
        self.get_logger().error(f'  ABORTED: {msg}')
        self._send_gripper(0)
        response.success = False
        response.message = msg
        return response

    # ── Planning scene ────────────────────────────────────────────────────────

    def _apply_scene_sync(self, scene):
        req = ApplyPlanningScene.Request()
        req.scene = scene
        future = self._scene_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

    def add_box(self, name, xyz_m, size_m):
        p = Pose()
        p.position.x, p.position.y, p.position.z = xyz_m
        p.orientation.w = 1.0
        co = CollisionObject()
        co.header.frame_id = FRAME
        co.id = name
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = list(size_m)
        co.primitives = [box]
        co.primitive_poses = [p]
        co.operation = CollisionObject.ADD
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [co]
        self._apply_scene_sync(scene)
        self.get_logger().info(f'  Scene: added "{name}"')

    async def remove_object(self, object_id):
        co = CollisionObject()
        co.header.frame_id = FRAME
        co.id = object_id
        co.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [co]
        req = ApplyPlanningScene.Request()
        req.scene = scene
        await self._scene_client.call_async(req)
        self.get_logger().info(f'  Scene: removed world object "{object_id}"')

    async def attach_object(self, object_id):
        aco = AttachedCollisionObject()
        aco.link_name = TIP
        aco.object.id = object_id
        aco.object.operation = CollisionObject.ADD
        aco.touch_links = [
            'tool0', 'gripper_gripper_base',
            'gripper_suction_cup', 'gripper_tcp',
        ]
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        req = ApplyPlanningScene.Request()
        req.scene = scene
        await self._scene_client.call_async(req)
        self.get_logger().info(f'  Scene: "{object_id}" attached to {TIP}')

    async def detach_object(self, object_id):
        aco = AttachedCollisionObject()
        aco.object.id = object_id
        aco.object.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        req = ApplyPlanningScene.Request()
        req.scene = scene
        await self._scene_client.call_async(req)
        self.get_logger().info(f'  Scene: "{object_id}" detached')

    def setup_scene(self):
        self.get_logger().info('=== Building scene ===')
        # No static collision objects added -- see module docstring.
        self.get_logger().info('=== Scene ready ===')

    # ── Motion ────────────────────────────────────────────────────────────────

    async def move_to_park(self, vel):
        """PTP to PARK_JOINTS_DEG -- joint-space so the wrist (and the camera
        on it) always ends in the same configuration the homography was
        calibrated at."""
        return await self.move_to_joints(park_joint_constraints(), vel, 'PARK')

    async def move_to_joints(self, constraints, vel, label):
        """PTP to a joint-space goal (MoveIt Constraints)."""
        req = MotionPlanRequest()
        req.group_name = 'manipulator'
        req.planner_id = 'PTP'
        req.pipeline_id = 'pilz_industrial_motion_planner'
        req.num_planning_attempts = 3
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = vel
        req.max_acceleration_scaling_factor = vel
        req.goal_constraints = [constraints]

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False

        self.get_logger().info(f'  [PTP {int(vel*100)}%] → {label} joints')
        goal_handle = await self._move_client.send_goal_async(goal)
        if not goal_handle.accepted:
            self.get_logger().error(f'  {label} goal REJECTED by MoveGroup')
            return False
        result_resp = await goal_handle.get_result_async()
        code = result_resp.result.error_code.val
        if code == 1:
            self.get_logger().info('  ✓ SUCCESS')
            return True
        self.get_logger().error(f'  ✗ {label} FAILED (error_code={code})')
        return False

    async def move_to(self, x, y, z, planner='PTP', vel=VEL_NEAR, orientation=None):
        """orientation: optional dict(qx,qy,qz,qw). Defaults to the gripper
        pick/place orientation (ORI). Pass PARK_ORI explicitly for the park
        step, since the observation pose's orientation genuinely differs."""
        ori_to_use = orientation if orientation is not None else ORI

        target = Pose()
        target.position.x = x
        target.position.y = y
        target.position.z = z
        target.orientation.x = ori_to_use['qx']
        target.orientation.y = ori_to_use['qy']
        target.orientation.z = ori_to_use['qz']
        target.orientation.w = ori_to_use['qw']

        req = MotionPlanRequest()
        req.group_name = 'manipulator'
        req.planner_id = planner
        req.pipeline_id = 'pilz_industrial_motion_planner'
        req.num_planning_attempts = 3
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = vel
        req.max_acceleration_scaling_factor = vel

        pos = PositionConstraint()
        pos.header.frame_id = FRAME
        pos.link_name = TIP
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.002]
        bv = BoundingVolume()
        bv.primitives = [sphere]
        bv.primitive_poses = [target]
        pos.constraint_region = bv
        pos.weight = 1.0

        ori = OrientationConstraint()
        ori.header.frame_id = FRAME
        ori.link_name = TIP
        ori.orientation = target.orientation
        ori.absolute_x_axis_tolerance = ORIENTATION_TOLERANCE_RAD
        ori.absolute_y_axis_tolerance = ORIENTATION_TOLERANCE_RAD
        ori.absolute_z_axis_tolerance = ORIENTATION_TOLERANCE_RAD
        ori.weight = 1.0

        goal_con = Constraints()
        goal_con.position_constraints = [pos]
        goal_con.orientation_constraints = [ori]
        req.goal_constraints = [goal_con]

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False

        self.get_logger().info(
            f'  [{planner} {int(vel*100)}%] → ({x:.4f}, {y:.4f}, {z:.4f}) m')
        # KDL IK uses random restarts, so NO_IK_SOLUTION (-31) is often just
        # bad luck for a reachable pose (seen 2026-10-27 at the table centre:
        # the same pose solved or failed depending on the run). Nothing has
        # moved when planning fails, so retrying is safe.
        for attempt in range(1, IK_RETRIES + 1):
            goal_handle = await self._move_client.send_goal_async(goal)
            if not goal_handle.accepted:
                self.get_logger().error('  Goal REJECTED by MoveGroup')
                return False
            result_resp = await goal_handle.get_result_async()
            code = result_resp.result.error_code.val
            if code == 1:
                self.get_logger().info('  ✓ SUCCESS')
                return True
            if code != -31 or attempt == IK_RETRIES:
                break
            self.get_logger().warn(
                f'  NO_IK_SOLUTION, retrying ({attempt}/{IK_RETRIES})...')
        self.get_logger().error(f'  ✗ FAILED (error_code={code})')
        if code == -31:
            self.get_logger().error(
                f'    -31 = NO_IK_SOLUTION after {IK_RETRIES} attempts -- '
                'likely a genuine reachability limit at this (x,y) with the '
                'fixed orientation constraint.')
        return False


def main(args=None):
    rclpy.init(args=args)
    node = ControlServer()
    node.setup_scene()
    time.sleep(1.0)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()