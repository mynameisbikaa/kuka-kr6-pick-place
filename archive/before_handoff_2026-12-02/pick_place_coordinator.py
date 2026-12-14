#!/usr/bin/env python3
"""
pick_place_coordinator.py

Replaces vision_logic_mock.py. Same role in the pipeline (listens to
/voice_command, dispatches to /execute_task), now supporting TWO detection
paths that can run side by side without conflict, since they're on
different services:

  - COLOR path  -> /detect_object       (surgical_msgs/srv/DetectObject)
                   served by vision_node.py
  - SCREW path  -> /detect_object_yolo  (surgical_msgs/srv/DetectObjectYolo)
                   served by vision_detect_node.py

A voice command is routed based on which set it matches: KNOWN_COLORS or
KNOWN_SCREW_CLASSES. Everything downstream (park -> detect -> pick/place ->
loop -> recovery) is identical for both paths; only which detect client
gets called, and how the object label is derived, differs.

STATE MACHINE:
When commanded to fetch a target (color or screw class), it locks, moves
to park, detects the object, picks it up, places it, and loops back to
park to check for MORE objects of the same target. It stops and releases
the lock when either:
  - vision confirms 0 remaining objects of that target, or
  - a task fails repeatedly at the same detected location (see RECOVERY
    below) -- most commonly a persistent false detection (reflection,
    glare, or the robot's own housing) sitting in the unreachable zone
    near the base, which would otherwise block picking real objects
    forever since both detection paths return a single best/largest hit.

RECOVERY:
  - If a task fails, we record the failed (x, y). If the NEXT detection
    for this target lands within FAILED_POSITION_RADIUS_M of a position
    that already failed, we skip it immediately without re-attempting
    the motion -- it's almost certainly the same persistent false
    detection, not a new object.
  - If MAX_CONSECUTIVE_FAILURES distinct failures happen in a row for
    the same target (without an intervening success), we give up on
    that target for this call rather than retrying indefinitely.
  - Any success resets both the failure count and the failed-position
    history for that target, since a working pick/place cycle means
    we're not stuck on a bad spot anymore.

NOTE on KNOWN_SCREW_CLASSES: imported from hardware_database.py, the same
dependency-free module vision_detect_node.py's SCREW_DATABASE lives in.
Both nodes stay in sync automatically -- no hand-duplicated lists here.

PARK MOVE: joint-space goal (pick_place_constants.PARK_JOINTS_DEG). A
Cartesian park has several wrist IK solutions and the camera sits differently
in each, which silently breaks the homography.

POINT-ONLY: with pick_place_constants.POINT_ONLY_MODE = True every object is
only shown, once per voice command. Set it False for full pick-and-place.
"""

import math
import threading
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import String
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup as MoveGroupAction
from moveit_msgs.msg import MotionPlanRequest
from surgical_msgs.srv import TaskPickPlace, DetectObject, DetectObjectYolo

from kuka_ros2_demo.pick_place_constants import (
    GRIPPER_OPEN_MM, GRIPPER_MAX_OPEN_MM, is_one_shot_object,
    PICK_ORI_X as ORI_X, PICK_ORI_Y as ORI_Y,
    PICK_ORI_Z as ORI_Z, PICK_ORI_W as ORI_W,
    HANDOFF_X_M, HANDOFF_Y_M, HANDOFF_Z_M,
    PICK_OFFSET_X_M, PICK_OFFSET_Y_M,
    get_pick_z_for_object,
    park_joint_constraints,
    is_point_only_object,
)

from kuka_ros2_demo.hardware_database import KNOWN_COLORS, KNOWN_SCREW_CLASSES

PLANNING_GROUP = "manipulator"
BASE_FRAME_ID = "base_link"
EE_LINK = "tool0"

# ── Recovery tuning ────────────────────────────────────────────────────────
FAILED_POSITION_RADIUS_M = 0.03   # 3cm -- close enough to call it "the same spot"
MAX_CONSECUTIVE_FAILURES = 3      # give up on this target after this many in a row


class PickPlaceCoordinator(Node):

    def __init__(self):
        super().__init__('pick_place_coordinator')
        self.cb = ReentrantCallbackGroup()

        self._busy = False
        self._busy_lock = threading.Lock()

        # FIFO of (target, mode) pairs received while busy. A voice command
        # arriving mid-task used to be dropped outright (just a warn log) --
        # now it's queued and dispatched, in arrival order, once the current
        # target's full pick loop releases. See _voice_callback / _release /
        # _dispatch_next.
        self._pending = deque()

        # Recovery state, keyed by target (color OR screw class) -- reset on
        # success, checked on failure
        self._failed_positions = {}      # target -> list of (x, y) that failed
        self._consecutive_failures = {}  # target -> int

        self._task_client = self.create_client(
            TaskPickPlace, '/execute_task', callback_group=self.cb)
        self._detect_client = self.create_client(
            DetectObject, '/detect_object', callback_group=self.cb)
        self._detect_yolo_client = self.create_client(
            DetectObjectYolo, '/detect_object_yolo', callback_group=self.cb)
        self._move_client = ActionClient(
            self, MoveGroupAction, '/move_action', callback_group=self.cb)

        self.create_subscription(
            String, '/voice_command', self._voice_callback, 10)

        self.get_logger().info(
            'Pick-Place Coordinator online. '
            f'Known colors: {sorted(KNOWN_COLORS)} | '
            f'Known screw classes: {sorted(KNOWN_SCREW_CLASSES)}')

    def _voice_callback(self, msg: String) -> None:
        target = msg.data.strip().lower()

        if target in KNOWN_COLORS:
            mode = 'color'
        elif target in KNOWN_SCREW_CLASSES:
            mode = 'yolo'
        else:
            self.get_logger().warn(
                f'Unknown target: "{target}". '
                f'Valid colors: {sorted(KNOWN_COLORS)}, '
                f'valid screw classes: {sorted(KNOWN_SCREW_CLASSES)}')
            return

        detect_client = self._detect_client if mode == 'color' else self._detect_yolo_client
        detect_service_name = '/detect_object' if mode == 'color' else '/detect_object_yolo'
        detect_node_hint = 'vision_node' if mode == 'color' else 'vision_detect_node'

        if not detect_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(
                f'{detect_service_name} service not available -- is {detect_node_hint} running?')
            return
        if not self._task_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(
                '/execute_task service not available -- is surgical_control_server running?')
            return
        if not self._move_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(
                '/move_action server not available -- is MoveIt running?')
            return

        with self._busy_lock:
            if self._busy:
                self._pending.append((target, mode))
                self.get_logger().info(
                    f'Arm busy -- queued "{target}" '
                    f'({len(self._pending)} pending).')
                return
            self._busy = True

        self._start_target(target, mode)

    def _start_target(self, target: str, mode: str) -> None:
        """Actually begin the park->detect->pick loop for one target. Caller
        must already hold _busy=True before calling this -- used both for a
        fresh voice command and for the next item popped off _pending."""
        # Fresh recovery state for this target at the start of its run
        self._failed_positions[target] = []
        self._consecutive_failures[target] = 0

        self.get_logger().info(
            f'"{target}" requested ({mode} path) -- moving to parked '
            f'observation pose before detecting...')
        self._move_to_park(target, mode)

    # ── Park move (must happen before every detection -- the homography is ──
    # ── only valid at this exact pose) ────────────────────────────────────

    def _build_park_goal(self):
        """Joint-space park target (PARK_JOINTS_DEG). Supersedes the Cartesian
        park described in the module docstring -- see the comment below."""
        goal = MoveGroupAction.Goal()
        req = MotionPlanRequest()
        req.group_name = PLANNING_GROUP
        req.pipeline_id = "pilz_industrial_motion_planner"
        req.planner_id = "PTP"
        req.num_planning_attempts = 5
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = 0.05
        req.max_acceleration_scaling_factor = 0.05

        # Joint-space goal, NOT Cartesian: the Cartesian park pose has
        # several wrist IK solutions and the camera sits differently in
        # each, which silently breaks the homography (see
        # pick_place_constants.PARK_JOINTS_DEG).
        constraints = park_joint_constraints()

        req.goal_constraints.append(constraints)
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        goal.planning_options.look_around = False
        return goal

    def _move_to_park(self, target: str, mode: str) -> None:
        goal = self._build_park_goal()
        future = self._move_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, t=target, m=mode: self._park_goal_response_cb(f, t, m))

    def _park_goal_response_cb(self, future, target: str, mode: str) -> None:
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('Park move goal rejected -- aborting before detection.')
            self._release(target)
            return
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda f, t=target, m=mode: self._park_result_cb(f, t, m))

    def _park_result_cb(self, future, target: str, mode: str) -> None:
        result = future.result()
        ec = result.result.error_code.val
        if ec != 1:
            self.get_logger().error(
                f'Park move failed (error_code={ec}) -- aborting before detection. '
                f'Refusing to detect from an unverified pose.')
            self._release(target)
            return

        self.get_logger().info('At parked observation pose -- requesting detection...')
        self._request_detection(target, mode)

    # ── Detection + task dispatch ──────────────────────────────────────

    def _request_detection(self, target: str, mode: str) -> None:
        if mode == 'color':
            req = DetectObject.Request()
            req.color_name = target
            future = self._detect_client.call_async(req)
        else:
            req = DetectObjectYolo.Request()
            req.target_class = target
            future = self._detect_yolo_client.call_async(req)

        future.add_done_callback(
            lambda f, t=target, m=mode: self._on_detected(f, t, m))

    def _matches_failed_position(self, target: str, x: float, y: float) -> bool:
        for fx, fy in self._failed_positions.get(target, []):
            if math.hypot(x - fx, y - fy) <= FAILED_POSITION_RADIUS_M:
                return True
        return False

    def _on_detected(self, future, target: str, mode: str) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f'Detection service call exception: {exc}')
            self._release(target)
            return

        if not result.found:
            self.get_logger().info(f'No (more) "{target}" objects detected. Task sequence complete!')
            self._release(target)
            return

        x, y = result.x, result.y

        # RECOVERY: skip immediately if this is the same spot that already
        # failed -- almost certainly a persistent false detection (reflection,
        # glare, robot's own housing), not a new object. Don't waste a motion
        # attempt re-proving what we already know.
        if self._matches_failed_position(target, x, y):
            self.get_logger().warn(
                f'Detected "{target}" at x={x:.4f}m y={y:.4f}m -- matches a '
                f'previously-failed position (within {FAILED_POSITION_RADIUS_M*100:.0f}cm). '
                f'Skipping, giving up on this target for now.')
            self._release(target)
            return

        # For the YOLO path, the resolved class can differ from the
        # requested target_class filter (disambiguation may correct it) --
        # use what vision_detect_node actually decided for the object_id and
        # logging, falling back to the requested target if it's blank.
        if mode == 'yolo':
            object_label = result.object_class or target
            self.get_logger().info(
                f'Detected "{target}" -> resolved as "{object_label}" '
                f'(confidence={result.confidence:.2f}) at x={x:.4f}m y={y:.4f}m')
        else:
            object_label = f'{target}_cube'
            self.get_logger().info(f'Detected "{target}" at x={x:.4f}m y={y:.4f}m')

        pick_z = get_pick_z_for_object(object_label)
        # Vision gives the object position; the pick pose is for tool0, not
        # the suction-cup tip. PICK_OFFSET_* is the measured constant
        # tool0->cup XY difference at the fixed pick orientation (see
        # pick_place_constants.py) -- replaces the old hardcoded x - 0.01.
        pick_xyz = (x + PICK_OFFSET_X_M, y + PICK_OFFSET_Y_M, pick_z)
        place_xyz = (HANDOFF_X_M, HANDOFF_Y_M, HANDOFF_Z_M)

        task_req = TaskPickPlace.Request()
        task_req.object_id = object_label
        task_req.pick_pose = self._make_pose(pick_xyz)
        task_req.place_pose = self._make_pose(place_xyz)
        # Two-finger grasp direction from vision (YOLO path only; cubes and
        # round parts keep the fixed gripper rotation).
        if mode == 'yolo' and getattr(result, 'has_grasp', False):
            task_req.use_pick_yaw = True
            task_req.pick_yaw_deg = float(result.grasp_yaw_deg)
            self.get_logger().info(
                f'Grasp: fingers close along {result.grasp_yaw_deg:.1f} deg, '
                f'part width {result.grasp_width_mm:.1f} mm')

        # Fingers open only GRIPPER_OPEN_MM: don't drive them down onto a part
        # they can't straddle. Pointing is still allowed (shows the spot).
        width = float(getattr(result, 'grasp_width_mm', 0.0)) if mode == 'yolo' else 0.0
        if (not is_point_only_object(object_label) and GRIPPER_MAX_OPEN_MM is not None
                and width > GRIPPER_MAX_OPEN_MM):
            self.get_logger().error(
                f'{object_label.upper()} is {width:.1f} mm wide at its narrowest '
                f'grasp spot -- more than the gripper can take '
                f'({GRIPPER_OPEN_MM:.0f} mm open, max part {GRIPPER_MAX_OPEN_MM:.0f} mm). Not picking.')
            self._release(target)
            return

        if is_point_only_object(object_label):
            self.get_logger().info(f'Dispatching {object_label.upper()} -> point only')
        else:
            self.get_logger().info(f'Dispatching {object_label.upper()} -> handoff')
        future = self._task_client.call_async(task_req)
        future.add_done_callback(
            lambda f, t=target, m=mode, px=x, py=y, lbl=object_label:
                self._on_task_done(f, t, m, px, py, lbl))

    def _make_pose(self, xyz: tuple) -> Pose:
        p = Pose()
        p.position.x, p.position.y, p.position.z = xyz
        p.orientation.x = ORI_X
        p.orientation.y = ORI_Y
        p.orientation.z = ORI_Z
        p.orientation.w = ORI_W
        return p

    def _on_task_done(self, future, target: str, mode: str, px: float, py: float, label: str) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f'Task service call exception: {exc}')
            self._release(target)
            return

        if result.success and is_one_shot_object(label):
            # The object is still on the table -- re-detecting would point at
            # the same one forever. One point per voice command.
            self.get_logger().info(f'✓ Pointed at {label.upper()}.')
            self._release(target)
            return

        if result.success:
            self.get_logger().info(f'✓ {label.upper()} delivered. Checking for more...')
            # Success -- this target's recovery state resets, we're clearly
            # not stuck on a bad spot anymore.
            self._failed_positions[target] = []
            self._consecutive_failures[target] = 0
            self._move_to_park(target, mode)
            return

        # Failure -- record this position and count it toward the retry cap.
        self.get_logger().error(f'✗ {label.upper()} failed: {result.message}')
        self._failed_positions.setdefault(target, []).append((px, py))
        self._consecutive_failures[target] = self._consecutive_failures.get(target, 0) + 1

        if self._consecutive_failures[target] >= MAX_CONSECUTIVE_FAILURES:
            self.get_logger().error(
                f'{MAX_CONSECUTIVE_FAILURES} consecutive failures for "{target}" -- '
                f'giving up for now rather than retrying indefinitely.')
            self._release(target)
            return

        # Otherwise: could be a transient issue (lighting flicker, momentary
        # glare, a mid-air misclassification) -- worth trying again rather
        # than giving up on the first failure. Loop back through park -> detect.
        self.get_logger().warn(
            f'Retrying "{target}" ({self._consecutive_failures[target]}/{MAX_CONSECUTIVE_FAILURES} '
            f'consecutive failures so far)...')
        self._move_to_park(target, mode)

    def _release(self, target: str) -> None:
        next_up = None
        with self._busy_lock:
            self._busy = False
            if self._pending:
                next_up = self._pending.popleft()
                self._busy = True
        if next_up is not None:
            next_target, next_mode = next_up
            self.get_logger().info(
                f'"{target}" sequence done -- starting queued "{next_target}" '
                f'({len(self._pending)} still pending).')
            self._start_target(next_target, next_mode)


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceCoordinator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()