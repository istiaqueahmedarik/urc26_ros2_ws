#!/usr/bin/env python3

import json
import math
import queue
import threading
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry


@dataclass
class ArucoTarget:
    marker_id: int
    x: float
    y: float
    z: float
    confidence: float
    last_seen_ns: int


class SimplePointToArucoNav(Node):
    def __init__(self):
        super().__init__('simple_point_to_aruco_nav')

        # Parameters
        self.declare_parameter('aruco_topic', '/aruco_global_positions')
        self.declare_parameter('point_topic', '/mission/simple_point')
        self.declare_parameter('odom_topic', '/zed/zed_node/odom')
        self.declare_parameter('waypoint_spacing', 3.0)
        self.declare_parameter('target_timeout_sec', 2.0)
        self.declare_parameter('initial_goal', '')  # e.g. "20 -2 0"

        self.waypoint_spacing = float(self.get_parameter('waypoint_spacing').value)
        self.target_timeout_sec = float(self.get_parameter('target_timeout_sec').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)

        # Nav2
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # State
        self.current_state = 'IDLE'
        self.targets: Dict[int, ArucoTarget] = {}
        self.waypoints: List[Tuple[float, float]] = []
        self.current_wp_index = 0
        self.current_goal_handle = None
        self._active_goal_phase: Optional[str] = None  # point_segment | aruco_dock
        self.last_pose: Optional[Tuple[float, float]] = None
        self.final_goal_xy: Optional[Tuple[float, float]] = None
        self.pending_goal_xyz: Optional[Tuple[float, float, float]] = None
        self._console_queue: "queue.Queue[str]" = queue.Queue()
        self._console_running = True

        # Nav2 readiness
        self._nav2_ready = False
        self._nav2_check_count = 0

        # Latest ZED odom
        self._have_odom = False
        self._latest_odom: Optional[Odometry] = None

        # Subscriptions
        self.create_subscription(String, self.get_parameter('aruco_topic').value, self.aruco_callback, 10)
        self.create_subscription(String, self.get_parameter('point_topic').value, self.point_callback, 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)

        # Publisher for status
        self.status_pub = self.create_publisher(String, '/mission/reached_waypoint', 10)

        # Timers
        self.create_timer(2.0, self.check_nav2_ready)
        self.create_timer(1.0, self.tick)
        self.create_timer(0.2, self._process_console_commands)

        self.get_logger().info('✅ [simple_point_to_aruco_nav] Online.')
        self.get_logger().info(f'Using ZED odom topic: {self.odom_topic}')
        self.get_logger().info('Console commands: "x,y,z" (or "x y z") -> set goal, "s" start, "st" stop, "exit", "help"')

        self._start_console_thread()

        # Optional immediate start from param
        initial_goal = str(self.get_parameter('initial_goal').value).strip()
        if initial_goal:
            parsed = self._parse_goal_text(initial_goal)
            if parsed is not None:
                self.get_logger().info(f"Initial goal parsed: x={parsed[0]:.2f}, y={parsed[1]:.2f}")
                self._start_point_navigation(parsed[0], parsed[1])

    def odom_callback(self, msg: Odometry):
        self._latest_odom = msg
        self._have_odom = True
        p = msg.pose.pose.position
        self.last_pose = (p.x, p.y)

    def _start_console_thread(self):
        thread = threading.Thread(target=self._console_input_loop, daemon=True)
        thread.start()

    def _console_input_loop(self):
        while self._console_running:
            try:
                line = input('Enter command: ').strip()
            except EOFError:
                break
            except Exception:
                continue

            if line:
                self._console_queue.put(line)

    def _process_console_commands(self):
        while not self._console_queue.empty():
            cmd = self._console_queue.get().strip()
            self._handle_console_command(cmd)

    def _handle_console_command(self, cmd: str):
        c = cmd.lower()

        if c in ('help', 'h', '?'):
            self.get_logger().info('Commands: "x y [yaw]" or "x,y,z" set goal (and auto start), "s" start pending goal, "st" cancel, "q" quit.')
            return

        if c in ('s', 'start'):
            if self.pending_goal_xyz is None:
                self.get_logger().warn('No pending goal. Enter: x y z (example: 20 -2 0).')
                return
            x, y, _ = self.pending_goal_xyz
            self._start_point_navigation(x, y)
            return

        if c in ('st', 'stop'):
            if self.current_goal_handle is not None:
                if hasattr(self.current_goal_handle, 'cancel_goal_async'):
                    self.current_goal_handle.cancel_goal_async()
            self.current_goal_handle = None
            self._active_goal_phase = None
            self.waypoints = []
            self.current_wp_index = 0
            self.current_state = 'IDLE'
            self.get_logger().info('Navigation stopped. State=IDLE')
            return

        if c in ('exit', 'quit', 'q'):
            self.get_logger().info('Exit command received. Shutting down node...')
            self._console_running = False
            rclpy.shutdown()
            return

        parsed = self._parse_goal_text(cmd)
        if parsed is not None:
            self.pending_goal_xyz = parsed
            self.get_logger().info(
                f"Goal parsed: x={parsed[0]:.2f}, y={parsed[1]:.2f}, yaw={parsed[2]:.2f}. Starting navigation..."
            )
            self._start_point_navigation(parsed[0], parsed[1])
            return

        self.get_logger().warn('Unknown command. Use: "x y [yaw]", "s", "st", "q", "help"')

    def check_nav2_ready(self):
        if not self._nav2_ready and self._action_client.server_is_ready():
            self._nav2_ready = True
            self.get_logger().info('Nav2 action server READY')
        elif not self._nav2_ready and self._nav2_check_count % 10 == 0:
            self.get_logger().warn('Waiting for Nav2 action server...')
        self._nav2_check_count += 1

    def _get_robot_pose(self) -> Tuple[float, float]:
        if self._have_odom and self._latest_odom is not None:
            p = self._latest_odom.pose.pose.position
            return p.x, p.y

        if self.last_pose is not None:
            return self.last_pose

        self.get_logger().warn(f'No ZED odom received yet on {self.odom_topic}')
        return 0.0, 0.0

    def _generate_waypoints(self, start_x: float, start_y: float, goal_x: float, goal_y: float) -> List[Tuple[float, float]]:
        dx = goal_x - start_x
        dy = goal_y - start_y
        total_dist = math.hypot(dx, dy)

        if total_dist < self.waypoint_spacing:
            return [(goal_x, goal_y)]

        num_segments = int(math.ceil(total_dist / self.waypoint_spacing))
        points: List[Tuple[float, float]] = []
        for i in range(1, num_segments):
            dist_from_start = i * self.waypoint_spacing
            frac = dist_from_start / total_dist
            points.append((start_x + frac * dx, start_y + frac * dy))
        points.append((goal_x, goal_y))
        return points

    def _parse_goal_text(self, text: str) -> Optional[Tuple[float, float, float]]:
        # Accepts: "20 -2 0" or "20,-2,0" or JSON {"x":20,"y":-2,"yaw":0}
        try:
            if text.startswith('{'):
                d = json.loads(text)
                x = float(d['x'])
                y = float(d['y'])
                yaw = float(d.get('yaw', 0.0))
                return x, y, yaw

            parts = text.replace(',', ' ').split()
            if len(parts) < 2:
                return None
            x = float(parts[0])
            y = float(parts[1])
            yaw = float(parts[2]) if len(parts) >= 3 else 0.0
            return x, y, yaw
        except Exception:
            return None

    def point_callback(self, msg: String):
        parsed = self._parse_goal_text(msg.data.strip())
        if parsed is None:
            self.get_logger().warn('Invalid point format. Use: "x y yaw" (example: "20 -2 0").')
            return

        x, y, _yaw = parsed
        self._start_point_navigation(x, y)

    def _start_point_navigation(self, x: float, y: float):
        if not self._nav2_ready:
            self.get_logger().warn('Nav2 not ready yet, cannot process point.')
            return

        if self.current_goal_handle is not None:
            self.get_logger().warn('Already navigating, ignoring new point.')
            return

        curr_x, curr_y = self._get_robot_pose()
        self.waypoints = self._generate_waypoints(curr_x, curr_y, x, y)
        self.current_wp_index = 0
        self.final_goal_xy = (x, y)
        self.current_state = 'POINT_NAV'

        self.get_logger().info(
            f"New point mission: current=({curr_x:.2f}, {curr_y:.2f}), goal=({x:.2f}, {y:.2f}), segments={len(self.waypoints)}"
        )
        self._navigate_to_current_waypoint()

    def _navigate_to_current_waypoint(self):
        if self.current_wp_index >= len(self.waypoints):
            self.get_logger().info('Point sequence complete, switching to ARUCO search.')
            self.current_state = 'SEARCHING_ARUCO'
            return

        x, y = self.waypoints[self.current_wp_index]
        self.get_logger().info(
            f"Point segment {self.current_wp_index + 1}/{len(self.waypoints)} -> ({x:.2f}, {y:.2f})"
        )
        self.send_nav_goal(x, y, phase='point_segment')

    def _target_age_seconds(self, target: ArucoTarget) -> float:
        now_ns = self.get_clock().now().nanoseconds
        return (now_ns - target.last_seen_ns) / 1e9

    def _select_target(self) -> Optional[ArucoTarget]:
        if not self.targets:
            return None

        rx, ry = self._get_robot_pose()
        fresh = [t for t in self.targets.values() if self._target_age_seconds(t) <= self.target_timeout_sec]
        if not fresh:
            return None
        return min(fresh, key=lambda t: math.hypot(t.x - rx, t.y - ry))

    def tick(self):
        if self.current_goal_handle is not None:
            return

        if self.current_state == 'SEARCHING_ARUCO':
            target = self._select_target()
            if target is None:
                return

            self.get_logger().info(
                f"ArUco target {target.marker_id} found at ({target.x:.2f}, {target.y:.2f}). Sending Nav2 goal..."
            )
            self.current_state = 'ARUCO_NAV'
            self.send_nav_goal(target.x, target.y, phase='aruco_dock')

    def aruco_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            now_ns = self.get_clock().now().nanoseconds

            updated_count = 0

            # Format A: {"markers": [{"id": 4, "x":..., "y":..., "z":...}, ...]}
            if isinstance(data, dict) and 'markers' in data:
                for m in data['markers']:
                    marker_id = int(m['id'])
                    self.targets[marker_id] = ArucoTarget(
                        marker_id=marker_id,
                        x=float(m['x']),
                        y=float(m['y']),
                        z=float(m.get('z', 0.0)),
                        confidence=float(m.get('confidence', 1.0)),
                        last_seen_ns=now_ns,
                    )
                    updated_count += 1

            # Format B: {"4": {"x": 7.2, "y": -8.8, "z": -0.02}, ...}
            elif isinstance(data, dict):
                for marker_key, marker_val in data.items():
                    if not isinstance(marker_val, dict):
                        continue
                    if 'x' not in marker_val or 'y' not in marker_val:
                        continue

                    marker_id = int(marker_key)
                    self.targets[marker_id] = ArucoTarget(
                        marker_id=marker_id,
                        x=float(marker_val['x']),
                        y=float(marker_val['y']),
                        z=float(marker_val.get('z', 0.0)),
                        confidence=float(marker_val.get('confidence', 1.0)),
                        last_seen_ns=now_ns,
                    )
                    updated_count += 1

            if updated_count > 0:
                ids_sorted = sorted(self.targets.keys())
                self.get_logger().info(
                    f"[ARUCO] Updated {updated_count} marker(s). Total tracked={len(self.targets)} IDs={ids_sorted}"
                )
        except Exception as e:
            self.get_logger().warn(f"Invalid aruco payload: {e}")

    def send_nav_goal(self, x: float, y: float, phase: str):
        if not self._nav2_ready:
            self.get_logger().warn('Nav2 is not ready, cannot send goal.')
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0

        self._active_goal_phase = phase
        future = self._action_client.send_goal_async(goal, feedback_callback=self.feedback_callback)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Goal rejected by Nav2.')
            self._active_goal_phase = None
            self.current_goal_handle = None
            self.current_state = 'IDLE'
            self.publish_failure('goal_rejected')
            return

        self.current_goal_handle = handle
        handle.get_result_async().add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):
        status = future.result().status
        phase = self._active_goal_phase

        self.current_goal_handle = None
        self._active_goal_phase = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            if phase == 'point_segment':
                self.get_logger().info(f'Point segment {self.current_wp_index + 1} reached.')
                self.current_wp_index += 1
                self._navigate_to_current_waypoint()
            elif phase == 'aruco_dock':
                self.current_state = 'IDLE'
                self.get_logger().info('ARUCO navigation reached successfully.')
                self.publish_success('aruco_reached')
        else:
            self.current_state = 'IDLE'
            self.get_logger().error(f'Navigation ended with status {status} during phase={phase}')
            self.publish_failure(f'navigation_failed_status_{status}')

    def feedback_callback(self, feedback_msg):
        pos = feedback_msg.feedback.current_pose.pose.position
        self.last_pose = (pos.x, pos.y)

    def publish_success(self, message: str):
        msg = String()
        msg.data = json.dumps({"status": "success", "message": message, "state": self.current_state})
        self.status_pub.publish(msg)

    def publish_failure(self, reason: str):
        msg = String()
        msg.data = json.dumps({"status": "failed", "reason": reason, "state": self.current_state})
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimplePointToArucoNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._console_running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()