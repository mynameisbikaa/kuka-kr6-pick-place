#!/usr/bin/env python3
"""One-off accuracy test: bring the fingertips LOW over a known ArUco marker
and hold there until Enter, so the miss can be measured with a ruler.

Sequence (all joint PTP goals, IK seeded from park like control_server):
  park -> 250 mm above the marker -> fingertips HOVER_MM above the table
  -> [wait for Enter] -> back up to 250 mm -> park
The gripper is never switched. control_server must NOT be running a task.

Usage (after `source ~/kuka_ws/install/setup.bash`):
  python3 marker_touch_test.py            # marker 8
  python3 marker_touch_test.py 5          # another marker id
  python3 marker_touch_test.py 8 --dry    # only compute, don't move
"""
import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest
from moveit_msgs.srv import GetPositionIK
from sensor_msgs.msg import JointState

from kuka_ros2_demo.camera_geometry import MARKER_POINTS_MM
from kuka_ros2_demo.pick_place_constants import (
    PARK_JOINTS_DEG, PICK_Z_M, POINT_Z_M, POINT_VEL, WS_Z_MIN,
    pick_pose_for_yaw, _joint_constraints,
)

HOVER_MM = 10.0            # fingertip height above the table at the low point


class Tester(Node):
    def __init__(self):
        super().__init__('marker_touch_test')
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.move = ActionClient(self, MoveGroup, '/move_action')
        self.ik.wait_for_service(timeout_sec=10.0)
        self.move.wait_for_server(timeout_sec=10.0)

    def solve(self, x, y, z, ori, seed_deg):
        req = GetPositionIK.Request()
        k = req.ik_request
        k.group_name = 'manipulator'
        k.ik_link_name = 'tool0'
        k.avoid_collisions = True
        k.timeout.nanosec = 500_000_000
        js = JointState()
        js.name = [f'joint_{i}' for i in range(1, 7)]
        js.position = [math.radians(a) for a in seed_deg]
        k.robot_state.joint_state = js
        p = k.pose_stamped
        p.header.frame_id = 'base_link'
        p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
        p.pose.orientation.x, p.pose.orientation.y = ori['qx'], ori['qy']
        p.pose.orientation.z, p.pose.orientation.w = ori['qz'], ori['qw']
        fut = self.ik.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None or res.error_code.val != 1:
            return None
        names = list(res.solution.joint_state.name)
        pos = list(res.solution.joint_state.position)
        q = [math.degrees(pos[names.index(f'joint_{i}')]) for i in range(1, 7)]
        return nearest_wrist(q, seed_deg)

    def go(self, q, label):
        req = MotionPlanRequest()
        req.group_name = 'manipulator'
        req.planner_id = 'PTP'
        req.pipeline_id = 'pilz_industrial_motion_planner'
        req.num_planning_attempts = 3
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = POINT_VEL
        req.max_acceleration_scaling_factor = POINT_VEL
        req.goal_constraints = [_joint_constraints(q, 0.001)]
        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        print(f'-> {label}: joints {[round(a, 1) for a in q]}', flush=True)
        fut = self.move.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if not gh.accepted:
            print('   REJECTED')
            return False
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        code = rf.result().result.error_code.val
        print('   OK' if code == 1 else f'   FAILED (error_code={code})', flush=True)
        return code == 1


def nearest_wrist(q, ref):
    """Same as ControlServer._nearest_wrist: equivalent wrist angles nearest ref."""
    def wrap(a, r):
        return a - 360.0 * round((a - r) / 360.0)
    best = None
    for a4, a5, a6 in ((q[3], q[4], q[5]), (q[3] + 180.0, -q[4], q[5] + 180.0)):
        a4, a6 = wrap(a4, ref[3]), wrap(a6, ref[5])
        if abs(a4) > 185.0 or abs(a5) > 120.0 or abs(a6) > 350.0:
            continue
        cost = abs(a4 - ref[3]) + abs(a6 - ref[5])
        if best is None or cost < best[0]:
            best = (cost, [q[0], q[1], q[2], a4, a5, a6])
    return None if best is None else best[1]


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    dry = '--dry' in sys.argv
    mid = int(args[0]) if args else 8
    mx, my = MARKER_POINTS_MM[mid]
    tx, ty = mx / 1000.0, my / 1000.0
    z_low = PICK_Z_M + HOVER_MM / 1000.0
    if z_low < WS_Z_MIN:
        print('refusing: below WS_Z_MIN')
        return 1
    rclpy.init()
    n = Tester()
    fx, fy, _, ori, _ = pick_pose_for_yaw(tx, ty, POINT_Z_M)
    print(f'Marker {mid}: table X={mx:.1f} Y={my:.1f} mm; flange XY ({fx:.4f}, {fy:.4f}); '
          f'low flange Z {z_low:.4f} m = fingertips ~{HOVER_MM:.0f} mm above table')
    q_high = n.solve(fx, fy, POINT_Z_M, ori, PARK_JOINTS_DEG)
    q_low = n.solve(fx, fy, z_low, ori, q_high) if q_high else None
    if q_high is None or q_low is None:
        print('IK failed -- not moving.')
        return 1
    print(f'high: {[round(a, 1) for a in q_high]}\nlow:  {[round(a, 1) for a in q_low]}')
    if dry:
        return 0
    try:
        if not n.go(q_high, 'above marker (250 mm)'):
            return 1
        if not n.go(q_low, f'LOW, fingertips ~{HOVER_MM:.0f} mm above table'):
            return 1
        input('\n>>> Measure the miss now (centre between the fingers vs marker '
              'centre, X and Y in mm). Press Enter to go back up... ')
        n.go(q_high, 'back up (250 mm)')
        n.go(list(PARK_JOINTS_DEG), 'park')
    finally:
        n.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
