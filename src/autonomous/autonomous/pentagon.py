#!/usr/bin/env python3

import json
import math
import queue
import threading
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String


@dataclass
class ArucoTarget:
    marker_id: int
    x: float
    y: float
    z: float
    confidence: float
    last_seen_ns: int


def spiral_search_points(initial_x: float = 0, initial_y: float = 0, spiral_radius: float = 10) -> list:
    """
    Generates points along a spiral path.
    parameters: initial_x, initial_y: starting coordinates of the spiral and spiral_radius: maximum radius of the spiral.
    returns: list of (x, y) coordinates along the spiral.
    """
    angles = []
    for i in range(0, 8):
        angles.append(i * 45)

    a = 0.2
    spiral_arm_gap = 2 * math.pi * a
    full_rotations = int((spiral_radius + (spiral_arm_gap - 1)) / spiral_arm_gap)

    points = []
    for i in range(full_rotations):
        for angle in angles:
            theta = math.radians(angle) + (i * 2 * math.pi)
            r = a * theta
            x = initial_x + r * math.cos(theta)
            y = initial_y + r * math.sin(theta)
            points.append((x, y))

    return points


def pentagon_points(cx: float, cy: float, radius: float = 5.0) -> List[Tuple[float, float]]:
    """
    Returns 5 points of a pentagon around center (cx, cy).
    """
    points = []
    for i in range(5):
        angle = math.radians(72 * i)
        x = cx + radius * math.cos(angle)
        y = cy + radius * math.sin(angle)
        points.append((x, y))
    return points


class SimplePointToArucoNav(Node):
    def __init__(self):
        super().__init__('simple_point_to_aruco_nav')

        # Parameters
        self.declare_parameter('aruco_topic', '/aruco_global_positions')
        self.declare_parameter('point_topic', '/mission/simple_point')
        self.declare_parameter('odom_topic', '/zed/zed_node/odom')
        self.declare_parameter('waypoint_spacing', 3.0)
        self.declare_parameter('target_timeout_sec', 2.0)
        self.declare_parameter('pentagon_radius', 5.0)
        self.declare_parameter('local_spiral_radius', 2.0)
        self.declare_parameter('initial_goal', '')  # e.g. "20 -2 0"

        self.waypoint_spacing = float(self.get_parameter('waypoint_spacing').value)
        self.target_timeout_sec = float(self.get_parameter('target_timeout_sec').value)
        self.pentagon_radius = float(self.get_parameter('pentagon_radius').value)
        self.local_spiral_radius = float(self.get_parameter('local_spiral_radius').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)

        # Nav2
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # State
        self.current_state = 'IDLE'
        self.targets: Dict[int, ArucoTarget] = {}
        self.visited_markers: Set[int] = set()

        self.waypoints: List[Tuple[float, float]] = []          # GPS approach waypoints
        self.pentagon_vertices: List[Tuple[float, float]] = []  # 5 m pentagon points
        self.current_wp_index = 0
        self.current_pentagon_index = 0
        self.spiral_points: List[Tuple[float, float]] = []      # local spiral points
        self.current_spiral_index = 0

        self.current_goal_handle = None
        self._active_goal_phase: Optional[str] = None  # gps_segment | pentagon_vertex | local_spiral | aruco_dock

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

        # ArUco switching
        self._pending_aruco_target: Optional[ArucoTarget] = None
        self._switch_to_aruco_after_cancel = False

        # Search center
        self._search_center: Optional[Tuple[float, float]] = None

        # Subscriptions
        self.create_subscription(String, self.get_parameter('aruco_topic').value, self.aruco_callback, 10)
        self.create_subscription(String, self.get_parameter('point_topic').value, self.point_callback, 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)

        # Publisher for status
        self.status_pub = self.create_publisher(String, '/mission/reached_waypoint', 10)

        # Timers
        self.create_timer(2.0, self.check_nav2_ready)
        self.create_timer(0.5, self.tick)
        self.create_timer(0.2, self._process_console_commands)

        self.get_logger().info('✅ [simple_point_to_aruco_nav] Online.')
        self.get_logger().info(f'Using ZED odom topic: {self.odom_topic}')
        self.get_logger().info('Console commands: "x,y,z" (or "x y z") -> set GPS goal, "s" start, "st" stop, "exit", "help"')

        self._start_console_thread()

        initial_goal = str(self.get_parameter('initial_goal').value).strip()
        if initial_goal:
            parsed = self._parse_goal_text(initial_goal)
            if parsed is not None:
                self.get_logger().info(f"Initial goal parsed: x={parsed[0]:.2f}, y={parsed[1]:.2f}")
                self._start_gps_navigation(parsed[0], parsed[1])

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
            self.get_logger().info(
                'Commands: "x y [yaw]" or "x,y,z" set GPS goal (and auto start), '
                '"s" start pending goal, "st" cancel, "q" quit.'
            )
            return

        if c in ('s', 'start'):
            if self.pending_goal_xyz is None:
                self.get_logger().warn('No pending goal. Enter: x y z (example: 20 -2 0).')
                return
            x, y, _ = self.pending_goal_xyz
            self._start_gps_navigation(x, y)
            return

        if c in ('st', 'stop'):
            self._cancel_all_navigation()
            self.current_goal_handle = None
            self._active_goal_phase = None
            self.waypoints = []
            self.pentagon_vertices = []
            self.spiral_points = []
            self.current_wp_index = 0
            self.current_pentagon_index = 0
            self.current_spiral_index = 0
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
                f"Goal parsed: x={parsed[0]:.2f}, y={parsed[1]:.2f}, yaw={parsed[2]:.2f}. Starting GPS navigation..."
            )
            self._start_gps_navigation(parsed[0], parsed[1])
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
            frac = (i * self.waypoint_spacing) / total_dist
            points.append((start_x + frac * dx, start_y + frac * dy))
        points.append((goal_x, goal_y))
        return points

    def _parse_goal_text(self, text: str) -> Optional[Tuple[float, float, float]]:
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
        self._start_gps_navigation(x, y)

    def _start_gps_navigation(self, x: float, y: float):
        if not self._nav2_ready:
            self.get_logger().warn('Nav2 not ready yet, cannot process GPS goal.')
            return

        if self.current_goal_handle is not None:
            self.get_logger().warn('Already navigating, ignoring new GPS goal.')
            return

        curr_x, curr_y = self._get_robot_pose()
        self.waypoints = self._generate_waypoints(curr_x, curr_y, x, y)
        self.current_wp_index = 0
        self.final_goal_xy = (x, y)
        self._search_center = (x, y)

        self.pentagon_vertices = []
        self.spiral_points = []
        self.current_pentagon_index = 0
        self.current_spiral_index = 0
        self.visited_markers.clear()

        self.current_state = 'GO_TO_GPS'

        self.get_logger().info(
            f"GPS mission: current=({curr_x:.2f}, {curr_y:.2f}), goal=({x:.2f}, {y:.2f}), segments={len(self.waypoints)}"
        )
        self._navigate_to_current_waypoint()

    def _start_pentagon_search(self):
        if self._search_center is None:
            self.get_logger().warn('No search center available.')
            return

        cx, cy = self._search_center
        self.pentagon_vertices = pentagon_points(cx, cy, radius=self.pentagon_radius)
        self.current_pentagon_index = 0
        self.current_state = 'PENTAGON_SEARCH'

        self.get_logger().info(
            f"Starting pentagon search around ({cx:.2f}, {cy:.2f}) with radius {self.pentagon_radius:.1f} m"
        )
        self._go_to_next_pentagon_vertex()

    def _go_to_next_pentagon_vertex(self):
        if self.current_pentagon_index >= len(self.pentagon_vertices):
            self.get_logger().info('Pentagon search complete.')
            self.current_state = 'SEARCH_COMPLETE'
            return

        x, y = self.pentagon_vertices[self.current_pentagon_index]
        self.get_logger().info(
            f"Pentagon vertex {self.current_pentagon_index + 1}/5 -> ({x:.2f}, {y:.2f})"
        )
        self.send_nav_goal(x, y, phase='pentagon_vertex')

    def _start_local_spiral(self, cx: float, cy: float):
        self.spiral_points = spiral_search_points(cx, cy, self.local_spiral_radius)
        self.current_spiral_index = 0
        self.current_state = 'LOCAL_SPIRAL'

        self.get_logger().info(
            f"Starting local spiral at ({cx:.2f}, {cy:.2f}) with radius {self.local_spiral_radius:.1f} m and {len(self.spiral_points)} points"
        )
        self._go_to_next_spiral_point()

    def _go_to_next_spiral_point(self):
        if self.current_spiral_index >= len(self.spiral_points):
            self.get_logger().info('Local spiral done.')
            self.current_pentagon_index += 1
            self._go_to_next_pentagon_vertex()
            return

        x, y = self.spiral_points[self.current_spiral_index]
        self.get_logger().info(
            f"Spiral {self.current_spiral_index + 1}/{len(self.spiral_points)} -> ({x:.2f}, {y:.2f})"
        )
        self.send_nav_goal(x, y, phase='local_spiral')

    def _target_age_seconds(self, target: ArucoTarget) -> float:
        now_ns = self.get_clock().now().nanoseconds
        return (now_ns - target.last_seen_ns) / 1e9

    def _select_unvisited_target(self) -> Optional[ArucoTarget]:
        if not self.targets:
            return None

        rx, ry = self._get_robot_pose()
        fresh = [
            t for t in self.targets.values()
            if t.marker_id not in self.visited_markers and self._target_age_seconds(t) <= self.target_timeout_sec
        ]
        if not fresh:
            return None

        return min(fresh, key=lambda t: math.hypot(t.x - rx, t.y - ry))

    def _interrupt_to_aruco(self, target: ArucoTarget):
        if target.marker_id in self.visited_markers:
            return

        self._pending_aruco_target = target

        if self.current_goal_handle is not None:
            self.get_logger().warn(
                f"Fresh unvisited ArUco {target.marker_id} found — canceling current navigation and switching to ArUco."
            )
            self._switch_to_aruco_after_cancel = True
            if hasattr(self.current_goal_handle, 'cancel_goal_async'):
                self.current_goal_handle.cancel_goal_async()
        else:
            self.get_logger().warn(
                f"Fresh unvisited ArUco {target.marker_id} found — starting ArUco navigation."
            )
            self._switch_to_aruco_after_cancel = False
            self._start_aruco_navigation(target)

    def _cancel_all_navigation(self):
        if self.current_goal_handle is not None and hasattr(self.current_goal_handle, 'cancel_goal_async'):
            self.current_goal_handle.cancel_goal_async()

    def _navigate_to_current_waypoint(self):
        if self.current_wp_index >= len(self.waypoints):
            self.get_logger().info('GPS sequence complete. Starting pentagon search.')
            self._start_pentagon_search()
            return

        x, y = self.waypoints[self.current_wp_index]
        self.get_logger().info(
            f"GPS segment {self.current_wp_index + 1}/{len(self.waypoints)} -> ({x:.2f}, {y:.2f})"
        )
        self.send_nav_goal(x, y, phase='gps_segment')

    def tick(self):
        if self.current_goal_handle is not None:
            return

        if self.current_state in ('PENTAGON_SEARCH', 'LOCAL_SPIRAL', 'SEARCH_COMPLETE'):
            target = self._select_unvisited_target()
            if target is not None:
                self._interrupt_to_aruco(target)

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

                if self.current_state in ('GO_TO_GPS', 'PENTAGON_SEARCH', 'LOCAL_SPIRAL', 'SEARCH_COMPLETE'):
                    target = self._select_unvisited_target()
                    if target is not None:
                        self._interrupt_to_aruco(target)

        except Exception as e:
            self.get_logger().warn(f"Invalid aruco payload: {e}")

    def _start_aruco_navigation(self, target: ArucoTarget):
        if not self._nav2_ready:
            self.get_logger().warn('Nav2 is not ready, cannot start ArUco navigation.')
            return

        self._pending_aruco_target = None
        self._switch_to_aruco_after_cancel = False
        self.current_wp_index = 0
        self.current_state = 'ARUCO_NAV'
        self.send_nav_goal(target.x, target.y, phase='aruco_dock')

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

        # If we canceled current motion because ArUco was found, go to ArUco immediately
        if status == GoalStatus.STATUS_CANCELED and self._switch_to_aruco_after_cancel and self._pending_aruco_target is not None:
            target = self._pending_aruco_target
            self._pending_aruco_target = None
            self._switch_to_aruco_after_cancel = False
            self.get_logger().info('Current goal canceled successfully. Switching to ArUco navigation now.')
            self._start_aruco_navigation(target)
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            if phase == 'gps_segment':
                self.get_logger().info(f'GPS segment {self.current_wp_index + 1} reached.')
                self.current_wp_index += 1
                self._navigate_to_current_waypoint()

            elif phase == 'pentagon_vertex':
                cx, cy = self.pentagon_vertices[self.current_pentagon_index]
                self._start_local_spiral(cx, cy)

            elif phase == 'local_spiral':
                self.get_logger().info(f'Spiral point {self.current_spiral_index + 1} reached.')
                self.current_spiral_index += 1
                self._go_to_next_spiral_point()

            elif phase == 'aruco_dock':
                if self._pending_aruco_target is not None:
                    self.visited_markers.add(self._pending_aruco_target.marker_id)
                self._pending_aruco_target = None
                self.current_state = 'IDLE'
                self.get_logger().info('ARUCO navigation reached successfully.')
                self.publish_success('aruco_reached')

        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(f'Goal canceled during phase={phase}')
            if self.current_state != 'ARUCO_NAV':
                if phase == 'gps_segment':
                    self.current_state = 'GO_TO_GPS'
                elif phase in ('pentagon_vertex', 'local_spiral'):
                    self.current_state = 'PENTAGON_SEARCH'
            self.publish_failure(f'goal_canceled_phase_{phase}')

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
