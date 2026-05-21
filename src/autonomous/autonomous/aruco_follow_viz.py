#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
import cv2
import numpy as np
import math
import threading
import time
import signal
import atexit
from enum import Enum


class SearchState(Enum):
    IDLE = 0
    ROTATING = 1
    NAVIGATING_TO_PENTAGON = 2
    APPROACHING_ARUCO = 3
    MISSION_COMPLETE = 4


class ArucoSearchFollowNode(Node):
    def __init__(self):
        super().__init__('aruco_search_follow_node')

        # --------------- Parameters ---------------
        self.declare_parameter('image_topic', '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('depth_topic', '/zed/zed_node/depth/depth_registered')
        self.declare_parameter('camera_info_topic', '/zed/zed_node/rgb/color/rect/image/camera_info')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('aruco_dict_type', 'DICT_4X4_50')
        self.declare_parameter('marker_size', 0.15)       # marker side length (m)
        self.declare_parameter('pentagon_radius', 5.0)     # search pentagon radius (m)
        self.declare_parameter('approach_distance',1.5)   # stop distance from marker (m)
        self.declare_parameter('rotate_speed', 5.0)        # rad/s during search spin
        self.declare_parameter('rotate_on_time', 0.5)      # seconds of rotation per pulse
        self.declare_parameter('rotate_off_time', 1.0)     # seconds pause between pulses
        self.declare_parameter('rotate_total_time', 10.0)  # total search-spin duration (s)
        self.declare_parameter('detected_aruco_topic', '/detected_aruco')
        self.declare_parameter('test', True)            # detection-only mode
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')

        image_topic = self.get_parameter('image_topic').value
        depth_topic = self.get_parameter('depth_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        aruco_dict_name = self.get_parameter('aruco_dict_type').value
        self.marker_size = self.get_parameter('marker_size').value
        self.pentagon_radius = self.get_parameter('pentagon_radius').value
        self.approach_distance = self.get_parameter('approach_distance').value
        self.rotate_speed = self.get_parameter('rotate_speed').value
        self.rotate_on = self.get_parameter('rotate_on_time').value
        self.rotate_off = self.get_parameter('rotate_off_time').value
        self.rotate_total = self.get_parameter('rotate_total_time').value
        detected_aruco_topic = self.get_parameter('detected_aruco_topic').value
        self.test_mode = self.get_parameter('test').value
        self.base_frame = self.get_parameter('base_frame').value
        self.map_frame = self.get_parameter('map_frame').value

        # --------------- ArUco detector setup ---------------
        dict_map = {
            'DICT_4X4_50': cv2.aruco.DICT_4X4_50,
            'DICT_4X4_100': cv2.aruco.DICT_4X4_100,
            'DICT_4X4_250': cv2.aruco.DICT_4X4_250,
            'DICT_4X4_1000': cv2.aruco.DICT_4X4_1000,
            'DICT_5X5_50': cv2.aruco.DICT_5X5_50,
            'DICT_5X5_100': cv2.aruco.DICT_5X5_100,
            'DICT_5X5_250': cv2.aruco.DICT_5X5_250,
            'DICT_5X5_1000': cv2.aruco.DICT_5X5_1000,
            'DICT_6X6_50': cv2.aruco.DICT_6X6_50,
            'DICT_6X6_100': cv2.aruco.DICT_6X6_100,
            'DICT_6X6_250': cv2.aruco.DICT_6X6_250,
            'DICT_6X6_1000': cv2.aruco.DICT_6X6_1000,
            'DICT_7X7_50': cv2.aruco.DICT_7X7_50,
            'DICT_7X7_100': cv2.aruco.DICT_7X7_100,
            'DICT_7X7_250': cv2.aruco.DICT_7X7_250,
            'DICT_7X7_1000': cv2.aruco.DICT_7X7_1000,
            'DICT_ARUCO_ORIGINAL': cv2.aruco.DICT_ARUCO_ORIGINAL,
        }
        aruco_dict_id = dict_map.get(aruco_dict_name, cv2.aruco.DICT_4X4_50)
        aruco_dict = cv2.aruco.getPredefinedDictionary(aruco_dict_id)
        aruco_params = cv2.aruco.DetectorParameters()
        self.aruco_detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

        self.bridge = CvBridge()

        # --------------- Shared state (thread-safe via GIL) ---------------
        self.state = SearchState.IDLE
        self.aruco_detected = False
        self.aruco_target = None          # (map_x, map_y, yaw) – approach goal
        self.camera_matrix = None
        self.dist_coeffs = None
        self.latest_depth = None

        # QoS to match ZED camera topics (BEST_EFFORT)
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        # --------------- Subscribers (image always needed) ---------------
        self.create_subscription(Image, image_topic, self._image_cb, sensor_qos)

        # --------------- Publishers (detected aruco always needed) ------
        self.detected_aruco_pub = self.create_publisher(Image, detected_aruco_topic, 10)

        if self.test_mode:
            self.get_logger().info('*** TEST MODE – detection-only, no navigation ***')
            return  # nothing else to initialise

        # Navigation event used to signal the search thread
        self._nav_event = threading.Event()
        self._nav_success = False
        self._goal_handle = None

        # --------------- TF ---------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --------------- Remaining subscribers ---------------
        self.create_subscription(Image, depth_topic, self._depth_cb, sensor_qos)
        self.create_subscription(CameraInfo, camera_info_topic, self._caminfo_cb, sensor_qos)

        # --------------- Publishers ---------------
        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        # --------------- Nav2 action client ---------------
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.get_logger().info('Waiting for Nav2 action server…')
        self._action_client.wait_for_server()
        self.get_logger().info('Nav2 action server available!')

        # --------------- Kick off the search logic ---------------
        self._search_thread = threading.Thread(target=self._run_search, daemon=True)
        self._search_thread.start()

    # ------------------------------------------------------------------ #
    #  Callbacks                                                          #
    # ------------------------------------------------------------------ #
    def _image_cb(self, msg):
        """Detect ArUco markers in every incoming frame."""
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'CvBridge error: {e}')
            return

        corners, ids, _ = self.aruco_detector.detectMarkers(cv_img)

        # Always publish the annotated frame
        annotated = cv_img.copy()
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
        try:
            det_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            det_msg.header = msg.header
            self.detected_aruco_pub.publish(det_msg)
        except Exception as e:
            self.get_logger().error(f'Failed to publish detected frame: {e}')

        # In test mode we only detect & publish – nothing else
        if self.test_mode:
            if ids is not None and len(ids) > 0:
                self.get_logger().info(
                    f'[TEST] ArUco detected – IDs: {ids.flatten().tolist()}',
                    throttle_duration_sec=1.0)
            return

        if self.aruco_detected or self.state == SearchState.MISSION_COMPLETE:
            return

        if ids is None or len(ids) == 0:
            return

        self.get_logger().info(
            f'ArUco detected – IDs: {ids.flatten().tolist()}',
            throttle_duration_sec=1.0)

        # Use the first detected marker
        marker_corners = corners[0][0]               # (4, 2)
        center_px = np.mean(marker_corners, axis=0)  # (u, v)
        u, v = int(center_px[0]), int(center_px[1])

        if self.latest_depth is None or self.camera_matrix is None:
            missing = []
            if self.latest_depth is None:
                missing.append(f'depth ({self.get_parameter("depth_topic").value})')
            if self.camera_matrix is None:
                missing.append(f'camera_info ({self.get_parameter("camera_info_topic").value})')
            self.get_logger().warn(
                f'Still waiting for: {", ".join(missing)} – skipping',
                throttle_duration_sec=2.0)
            return

        depth = self._depth_at(u, v)
        if depth is None or depth <= 0.0:
            self.get_logger().warn('Invalid depth at marker centre – skipping')
            return

        # Project pixel to 3-D point in camera optical frame
        fx, fy = self.camera_matrix[0, 0], self.camera_matrix[1, 1]
        cx, cy = self.camera_matrix[0, 2], self.camera_matrix[1, 2]

        # Camera optical frame: +Z forward, +X right, +Y down
        cam_x = (u - cx) * depth / fx
        cam_y = (v - cy) * depth / fy
        cam_z = depth

        # Convert to robot body frame: +X forward, +Y left
        body_x = cam_z
        body_y = -cam_x

        robot_pose = self._get_robot_pose()
        if robot_pose is None:
            self.get_logger().warn('Cannot lookup robot pose – skipping')
            return

        rx, ry, ryaw = robot_pose

        # Transform body-frame point to map frame
        map_x = rx + body_x * math.cos(ryaw) - body_y * math.sin(ryaw)
        map_y = ry + body_x * math.sin(ryaw) + body_y * math.cos(ryaw)

        # Compute approach target – 1 m in front of the marker along the
        # line from robot to marker
        dx = map_x - rx
        dy = map_y - ry
        dist = math.hypot(dx, dy)

        if dist > self.approach_distance:
            ratio = (dist - self.approach_distance) / dist
            tgt_x = rx + dx * ratio
            tgt_y = ry + dy * ratio
        else:
            tgt_x = rx
            tgt_y = ry

        tgt_yaw = math.atan2(dy, dx)

        self.aruco_target = (tgt_x, tgt_y, tgt_yaw)
        self.aruco_detected = True
        self.get_logger().info(
            f'Marker in map: ({map_x:.2f}, {map_y:.2f})  '
            f'Approach target: ({tgt_x:.2f}, {tgt_y:.2f})  '
            f'dist={dist:.2f}m')

    def _depth_cb(self, msg):
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Depth CvBridge error: {e}')

    def _caminfo_cb(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info('Camera intrinsics received')

    # ------------------------------------------------------------------ #
    #  Navigation helpers (callback-driven, thread-safe)                  #
    # ------------------------------------------------------------------ #
    def _send_nav_goal(self, x, y, yaw=0.0):
        """Send a Nav2 goal and block the **calling thread** until done.

        Returns True on success, False on failure / interruption.
        """
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = self.map_frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(f'Sending nav goal → ({x:.2f}, {y:.2f}, yaw={yaw:.2f})')
        self._nav_event.clear()
        self._nav_success = False

        future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self._nav_feedback_cb)
        future.add_done_callback(self._nav_goal_response_cb)

        # Block the search thread until navigation finishes
        while not self._nav_event.is_set():
            # Allow early abort if ArUco found during pentagon travel
            if self.aruco_detected and self.state != SearchState.APPROACHING_ARUCO:
                self.get_logger().info('ArUco spotted during transit – cancelling nav goal')
                if self._goal_handle is not None:
                    self._goal_handle.cancel_goal_async()
                    self._goal_handle = None
                return False
            time.sleep(0.1)

        return self._nav_success

    def _nav_goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Nav goal rejected!')
            self._nav_event.set()
            return
        self.get_logger().info('Nav goal accepted')
        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future):
        status = future.result().status
        if status == 4:   # SUCCEEDED
            self.get_logger().info('Nav goal reached!')
            self._nav_success = True
        elif status == 5:  # CANCELED
            self.get_logger().warn('Nav goal cancelled')
            self._nav_success = False
        elif status == 6:  # ABORTED
            self.get_logger().error('Nav goal aborted')
            self._nav_success = False
        else:
            self.get_logger().info(f'Nav finished with status {status}')
            self._nav_success = False
        self._goal_handle = None
        self._nav_event.set()

    def _nav_feedback_cb(self, feedback_msg):
        pos = feedback_msg.feedback.current_pose.pose.position
        self.get_logger().info(
            f'  nav pos: x={pos.x:.2f} y={pos.y:.2f}',
            throttle_duration_sec=3.0)

    # ------------------------------------------------------------------ #
    #  Low-level helpers                                                  #
    # ------------------------------------------------------------------ #
    def _get_robot_pose(self):
        """Return (x, y, yaw) in map frame or None."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            q = t.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (x, y, yaw)
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}',
                                   throttle_duration_sec=2.0)
            return None

    def _depth_at(self, u, v):
        """Return depth in metres at pixel (u, v), searching a small
        neighbourhood if the centre pixel is NaN / zero."""
        img = self.latest_depth
        if img is None:
            return None
        h, w = img.shape[:2]
        u = max(0, min(u, w - 1))
        v = max(0, min(v, h - 1))

        d = float(img[v, u])
        if not (math.isnan(d) or d <= 0.0):
            return d

        # Search expanding square
        for r in range(1, 15):
            for du in range(-r, r + 1):
                for dv in range(-r, r + 1):
                    nu, nv = u + du, v + dv
                    if 0 <= nu < w and 0 <= nv < h:
                        d = float(img[nv, nu])
                        if not (math.isnan(d) or d <= 0.0):
                            return d
        return None

    def _publish_twist(self, linear_x=0.0, angular_z=0.0):
        t = Twist()
        t.linear.x = linear_x
        t.angular.z = angular_z
        self.cmd_vel_pub.publish(t)

    def _stop(self):
        self._publish_twist()

    def emergency_stop(self):
        """Best-effort shutdown: cancel any active nav goal and send
        zero-velocity commands.  Safe to call multiple times and from
        any context (signal handler, atexit, finally-block)."""
        try:
            self.state = SearchState.MISSION_COMPLETE
            self.get_logger().warn('EMERGENCY STOP – zeroing cmd_vel and aborting mission')
        except Exception:
            pass

        # Cancel any in-flight Nav2 goal
        try:
            if hasattr(self, '_goal_handle') and self._goal_handle is not None:
                self._goal_handle.cancel_goal_async()
                self._goal_handle = None
        except Exception:
            pass

        # Publish several zero-velocity commands to make sure one gets through
        if hasattr(self, 'cmd_vel_pub'):
            for _ in range(5):
                try:
                    self._publish_twist()
                    time.sleep(0.05)
                except Exception:
                    pass

    # ------------------------------------------------------------------ #
    #  Search phases                                                      #
    # ------------------------------------------------------------------ #
    def _rotate_search(self):
        """Rotate in place using 0.5 s ON / 0.5 s OFF pattern for the
        configured total time.  Returns True if ArUco was detected."""
        self.get_logger().info(
            f'Rotation search: {self.rotate_total}s  '
            f'({self.rotate_on}s on / {self.rotate_off}s off)')
        start = time.time()

        while (time.time() - start) < self.rotate_total:
            if self.aruco_detected:
                self._stop()
                return True
            if not rclpy.ok():
                return False

            # Rotate pulse
            t0 = time.time()
            while (time.time() - t0) < self.rotate_on:
                if self.aruco_detected:
                    self._stop()
                    return True
                self._publish_twist(angular_z=self.rotate_speed)
                time.sleep(0.05)

            # Pause – camera sees a still frame (easier to detect)
            self._stop()
            t0 = time.time()
            while (time.time() - t0) < self.rotate_off:
                if self.aruco_detected:
                    return True
                time.sleep(0.05)

        self._stop()
        return self.aruco_detected

    @staticmethod
    def _pentagon_points(cx, cy, radius):
        """Generate the five vertices of a regular pentagon centred at
        (cx, cy) with the given radius."""
        pts = []
        for i in range(5):
            angle = 2.0 * math.pi * i / 5.0
            pts.append((cx + radius * math.cos(angle),
                        cy + radius * math.sin(angle)))
        return pts

    # ------------------------------------------------------------------ #
    #  Main search orchestrator (runs in its own thread)                  #
    # ------------------------------------------------------------------ #
    def _run_search(self):
        self.get_logger().info('=' * 55)
        self.get_logger().info('  ArUco Search & Follow — starting')
        self.get_logger().info('=' * 55)

        # Give subscribers / TF a moment to warm up
        time.sleep(3.0)

        # --- Phase 1: spin at starting position ---
        self.state = SearchState.ROTATING
        self.get_logger().info('[Phase 1] Rotating at start position…')
        if self._rotate_search():
            self._approach_aruco()
            return

        # --- Phase 2: pentagon search pattern ---
        self.get_logger().info('[Phase 2] Pentagon search (radius %.1f m)…'
                               % self.pentagon_radius)

        # Determine pentagon centre = current robot position
        pose = None
        for _ in range(50):
            pose = self._get_robot_pose()
            if pose is not None:
                break
            time.sleep(0.1)

        if pose is None:
            self.get_logger().error(
                'Cannot determine robot pose — using (0, 0)')
            cx, cy = 0.0, 0.0
        else:
            cx, cy = pose[0], pose[1]

        pentagon = self._pentagon_points(cx, cy, self.pentagon_radius)
        self.get_logger().info(
            f'Pentagon centre: ({cx:.2f}, {cy:.2f})  vertices: '
            + ', '.join(f'({p[0]:.1f},{p[1]:.1f})' for p in pentagon))

        for idx, (px, py) in enumerate(pentagon):
            if self.aruco_detected or not rclpy.ok():
                break

            self.state = SearchState.NAVIGATING_TO_PENTAGON
            yaw = math.atan2(py - cy, px - cx)
            self.get_logger().info(
                f'  → Pentagon vertex {idx+1}/5  ({px:.2f}, {py:.2f})')

            reached = self._send_nav_goal(px, py, yaw)

            if self.aruco_detected:
                break

            if reached:
                self.state = SearchState.ROTATING
                self.get_logger().info(
                    f'  Rotating at vertex {idx+1}/5…')
                if self._rotate_search():
                    break

        # --- Either found or exhausted the pattern ---
        if self.aruco_detected:
            self._approach_aruco()
        else:
            self.get_logger().warn(
                'Search pattern complete – ArUco NOT found.')
            self.state = SearchState.MISSION_COMPLETE

    def _approach_aruco(self):
        """Navigate to the approach point 1 m from the detected marker."""
        if self.aruco_target is None:
            self.get_logger().error('No ArUco target set!')
            self.state = SearchState.MISSION_COMPLETE
            return

        self.state = SearchState.APPROACHING_ARUCO
        tx, ty, tyaw = self.aruco_target
        self.get_logger().info(
            f'[Approach] Navigating to ({tx:.2f}, {ty:.2f}, yaw={tyaw:.2f})')

        success = self._send_nav_goal(tx, ty, tyaw)

        if success:
            self.get_logger().info('=' * 55)
            self.get_logger().info(
                '  MISSION COMPLETE – stopped ~1 m from ArUco marker')
            self.get_logger().info('=' * 55)
        else:
            self.get_logger().warn('Could not reach ArUco approach point')

        self.state = SearchState.MISSION_COMPLETE


# ---------------------------------------------------------------------- #
#  Entry point                                                            #
# ---------------------------------------------------------------------- #
def main(args=None):
    rclpy.init(args=args)
    node = ArucoSearchFollowNode()

    # Register atexit as a last-resort safety net
    atexit.register(node.emergency_stop)

    # Signal handlers so Ctrl-C / SIGTERM always zero the wheels
    def _signal_handler(sig, frame):
        node.emergency_stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as e:
        try:
            node.get_logger().fatal(f'Unhandled exception – triggering emergency stop: {e}')
        except Exception:
            pass
    finally:
        node.emergency_stop()
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
