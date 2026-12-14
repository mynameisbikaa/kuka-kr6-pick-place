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
  python3 marker_touch_test.py 8 5 10     # several, in this order
  python3 marker_touch_test.py all        # every marker, in TOUR order
  python3 marker_touch_test.py all --dry  # only compute, don't move
  python3 marker_touch_test.py 8 --turns  # one marker, wrist turned 0/+90/-90/180
  python3 marker_touch_test.py --object pen   # park, detect with the camera
                                   # (detect_node must run), go LOW over the
                                   # chosen grasp point, turned, and wait

At each marker, type the miss as "dX dY" in mm (+X = away from the base,
+Y = to the left seen from the robot), "0 0" if exact, Enter = not
measured, q = stop (goes up and parks). Results are saved to
marker_test_results_<time>.csv next to this script.
"""
import math
import os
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
    PICK_ORI_X, PICK_ORI_Y, PICK_ORI_Z, PICK_ORI_W, GRIPPER_TIP_LENGTH_M,
    _quat_mul, _quat_rotate,
)

HOVER_MM = 10.0            # fingertip height above the table at the low point
# Neighbour-to-neighbour order, centre first, so the arm never sweeps far.
TOUR = [8, 11, 7, 3, 1, 2, 9, 0, 10, 4, 5, 6]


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


def turned_pose(tx, ty, turn_deg):
    """Flange pose with the wrist turned turn_deg about the vertical from
    PICK_ORI, fingertip (on the tool axis) at (tx, ty)."""
    h = math.radians(turn_deg) / 2.0
    q = _quat_mul((0.0, 0.0, math.sin(h), math.cos(h)),
                  (PICK_ORI_X, PICK_ORI_Y, PICK_ORI_Z, PICK_ORI_W))
    # 2026-12-02: same fingertip model as pick_pose_for_yaw (tilted gripper).
    fx, fy, _, _, _ = pick_pose_for_yaw(tx, ty, 0.0, None)
    t = math.radians(turn_deg)
    ox, oy = tx - fx, ty - fy
    dx = ox * math.cos(t) - oy * math.sin(t)
    dy = ox * math.sin(t) + oy * math.cos(t)
    return tx - dx, ty - dy, dict(qx=q[0], qy=q[1], qz=q[2], qw=q[3])


def turns_test(mid, dry):
    """Same marker, wrist turned 0, +90, -90, 180 deg. A miss that turns
    with the wrist = the gripper centre is not on the flange axis (TCP
    offset); a miss that stays put = marker / camera error."""
    import time
    mx, my = MARKER_POINTS_MM[mid]
    z_low = PICK_Z_M + HOVER_MM / 1000.0
    rclpy.init()
    n = Tester()
    plan = []
    for turn in (0.0, 90.0, -90.0, 180.0):
        fx, fy, ori = turned_pose(mx / 1000.0, my / 1000.0, turn)
        q_high = n.solve(fx, fy, POINT_Z_M, ori, PARK_JOINTS_DEG)
        q_low = n.solve(fx, fy, z_low, ori, q_high) if q_high else None
        if q_high is None or q_low is None:
            print(f'turn {turn:+.0f}: IK failed -- skipped')
            continue
        print(f'turn {turn:+.0f}: high {[round(a, 1) for a in q_high]} low {[round(a, 1) for a in q_low]}')
        plan.append((turn, q_high, q_low))
    if dry or not plan:
        n.destroy_node(); rclpy.shutdown()
        return 0
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       time.strftime(f'marker_turns_results_m{mid}_%Y%m%d_%H%M%S.txt'))
    rows = []
    try:
        for turn, q_high, q_low in plan:
            print(f'\n=== Marker {mid}, wrist turned {turn:+.0f} deg ===')
            if not n.go(q_high, 'above marker'):
                break
            if not n.go(q_low, f'LOW, fingertips ~{HOVER_MM:.0f} mm above table'):
                break
            ans = input(f'>>> turn {turn:+.0f}: where is the gripper centre vs the marker '
                        f'centre? (e.g. "3 mm toward 0", "ok"), q = stop: ').strip()
            if ans.lower() == 'q':
                n.go(q_high, 'back up')
                break
            rows.append(f'turn {turn:+.0f}: {ans}')
            n.go(q_high, 'back up')
        n.go(list(PARK_JOINTS_DEG), 'park')
    finally:
        if rows:
            with open(out, 'w') as f:
                f.write(f'marker {mid} at X={mx:.1f} Y={my:.1f} mm\n' + '\n'.join(rows) + '\n')
            print(f'\nSaved to {out}:\n  ' + '\n  '.join(rows))
        n.destroy_node()
        rclpy.shutdown()
    return 0


def object_test(name):
    """Park, ask detect_node for `name`, then hover LOW over the grasp point
    it chose (wrist turned like a real pick) and wait -- the miss on a real
    part can then be measured like on the markers."""
    import time
    from surgical_msgs.srv import DetectObjectYolo
    z_low = PICK_Z_M + HOVER_MM / 1000.0
    rclpy.init()
    n = Tester()
    try:
        if not n.go(list(PARK_JOINTS_DEG), 'park (camera view)'):
            return 1
        time.sleep(2.0)            # real arm settles before the photo
        cli = n.create_client(DetectObjectYolo, '/detect_object_yolo')
        if not cli.wait_for_service(timeout_sec=5.0):
            print('detect_node is not running (/detect_object_yolo).')
            return 1
        req = DetectObjectYolo.Request()
        req.target_class = name
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=30.0)
        r = fut.result()
        if r is None or not r.found:
            print(f'"{name}" not found.')
            return 1
        yaw = r.grasp_yaw_deg if r.has_grasp else None
        print(f'Found {r.object_class} ({r.confidence:.2f}) grasp at X={r.x*1000:.1f} '
              f'Y={r.y*1000:.1f} mm, fingers close along {yaw} deg, width {r.grasp_width_mm:.1f} mm')
        fx, fy, _, ori, turn = pick_pose_for_yaw(r.x, r.y, POINT_Z_M, yaw)
        q_high = n.solve(fx, fy, POINT_Z_M, ori, PARK_JOINTS_DEG)
        q_low = n.solve(fx, fy, z_low, ori, q_high) if q_high else None
        if q_high is None or q_low is None:
            print('IK failed -- not moving.')
            return 1
        if not n.go(q_high, 'above the grasp point'):
            return 1
        if not n.go(q_low, f'LOW, fingertips ~{HOVER_MM:.0f} mm above table'):
            return 1
        ans = input('>>> Where is the gripper centre vs where it should grip? '
                    '(e.g. "3 mm toward the base", "ok"): ').strip()
        out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           time.strftime('object_test_results_%Y%m%d_%H%M%S.txt'))
        with open(out, 'w') as f:
            f.write(f'{r.object_class} grasp X={r.x*1000:.1f} Y={r.y*1000:.1f} yaw={yaw} '
                    f'width={r.grasp_width_mm:.1f} turn={turn:+.1f}: {ans}\n')
        print(f'Saved to {out}')
        n.go(q_high, 'back up')
        n.go(list(PARK_JOINTS_DEG), 'park')
    finally:
        n.destroy_node()
        rclpy.shutdown()
    return 0


def main():
    import csv
    import os
    import time
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    dry = '--dry' in sys.argv
    if '--object' in sys.argv:
        k = sys.argv.index('--object')
        return object_test(sys.argv[k + 1] if len(sys.argv) > k + 1 else 'pen')
    if '--turns' in sys.argv:
        return turns_test(int(args[0]) if args else 8, dry)
    if not args:
        ids = [8]
    elif args == ['all']:
        ids = TOUR
    else:
        ids = [int(a) for a in args]
    z_low = PICK_Z_M + HOVER_MM / 1000.0
    if z_low < WS_Z_MIN:
        print('refusing: below WS_Z_MIN')
        return 1
    rclpy.init()
    n = Tester()
    # Solve everything first: nothing moves unless every marker solves.
    plan = []
    seed = list(PARK_JOINTS_DEG)
    for mid in ids:
        mx, my = MARKER_POINTS_MM[mid]
        fx, fy, _, ori, _ = pick_pose_for_yaw(mx / 1000.0, my / 1000.0, POINT_Z_M)
        q_high = n.solve(fx, fy, POINT_Z_M, ori, seed)
        q_low = n.solve(fx, fy, z_low, ori, q_high) if q_high else None
        if q_high is None or q_low is None:
            print(f'Marker {mid}: IK failed -- not moving at all.')
            return 1
        print(f'Marker {mid}: X={mx:.1f} Y={my:.1f} mm  high {[round(a, 1) for a in q_high]}  '
              f'low {[round(a, 1) for a in q_low]}')
        plan.append((mid, mx, my, q_high, q_low))
        seed = q_high
    if dry:
        return 0
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       time.strftime('marker_test_results_%Y%m%d_%H%M%S.csv'))
    rows = []
    try:
        for k, (mid, mx, my, q_high, q_low) in enumerate(plan, 1):
            print(f'\n=== Marker {mid} ({k}/{len(plan)}): X={mx:.1f} Y={my:.1f} mm ===')
            if not n.go(q_high, f'above marker {mid} (250 mm)'):
                break
            if not n.go(q_low, f'LOW over marker {mid}, fingertips ~{HOVER_MM:.0f} mm above table'):
                break
            ans = input(f'>>> Marker {mid}: miss "dX dY" in mm (+X away from base, '
                        f'+Y left), "0 0" = exact, Enter = skip, q = stop: ').strip()
            if ans.lower() == 'q':
                n.go(q_high, 'back up (250 mm)')
                break
            parts = ans.replace(',', ' ').split()
            if len(parts) == 2:
                try:
                    rows.append((mid, mx, my, float(parts[0]), float(parts[1])))
                except ValueError:
                    print('   (not two numbers -- not recorded)')
            n.go(q_high, 'back up (250 mm)')
        n.go(list(PARK_JOINTS_DEG), 'park')
    finally:
        if rows:
            with open(out, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['marker', 'x_mm', 'y_mm', 'miss_dx_mm', 'miss_dy_mm'])
                w.writerows(rows)
            print(f'\nSaved {len(rows)} measurements to {out}')
            for r in rows:
                print(f'  marker {r[0]:2d}: dX={r[3]:+.1f} dY={r[4]:+.1f} mm')
        n.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
