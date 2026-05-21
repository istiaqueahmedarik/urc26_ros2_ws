import cv2
import numpy as np
import cv2.aruco as aruco

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        
        #subscriber for camera_matrix and dist_coeffs
        self.camera_info_topic_name = '/zed/zed_node/rgb/color/rect/camera_info'
        self.camera_info_subscriber = self.create_subscription(
            msg_type=CameraInfo,
            topic=self.camera_info_topic_name,
            callback=self.camera_info_callback,
            qos_profile=qos_profile_sensor_data
        )
        self.get_logger().info(f'Subscribed to {self.camera_info_topic_name}')
        
        #information from camera_info topic
        self.camera_matrix = None
        self.dist_coeffs = None


        #subscriber for image from zed cam
        self.image_topic_name = '/zed/zed_node/rgb/color/rect/image'
        self.image_subscriber = self.create_subscription(
            msg_type=Image,
            topic=self.image_topic_name,
            callback=self.image_callback,
            qos_profile=qos_profile_sensor_data
        )
        self.get_logger().info(f'Subscribed to {self.image_topic_name}')
        

        #required to convert between ROS and OpenCV images
        self.bridge = CvBridge()

        #result
        self.detections = None
    
    def camera_info_callback(self, msg):
        try:
            self.camera_matrix = np.array(msg.k, dtype=np.float32).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d, dtype=np.float32)
            self.get_logger().info('Camera parameters received.')

            self.destroy_subscription(self.camera_info_subscriber)
        except Exception as e:
            self.get_logger().error(f'Error processing camera info: {e}')
    
    def image_callback(self, msg):
        if self.camera_matrix is None or self.dist_coeffs is None:
            self.get_logger().warn('Waiting for camera parameters...', throttle_duration_sec=2.0)

            return
        
        try:
            current_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        
            detections, frame = self.detect_aruco(
                current_frame,
                self.camera_matrix,
                self.dist_coeffs
            )

            self.detections = detections #making result available
            cv2.imshow("Aruco Detection", current_frame)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f'Detection failed: {e}')


    def detect_aruco(self, frame, 
                    camera_matrix,
                    dist_coeffs,
                    aruco_dict_type=cv2.aruco.DICT_4X4_250,
                    marker_length=0.075):
        
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        aruco_dict = cv2.aruco.getPredefinedDictionary(aruco_dict_type)
        parameters = cv2.aruco.DetectorParameters_create() # Use _create() for older 4.x

        # 1. Detection (The part that usually works)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

        detections = []
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            # 2. Manual 3D points for solvePnP (The stable replacement for pose estimation)
            # These are the coordinates of the four corners in the marker's local frame
            obj_points = np.array([
                [-marker_length/2,  marker_length/2, 0],
                [ marker_length/2,  marker_length/2, 0],
                [ marker_length/2, -marker_length/2, 0],
                [-marker_length/2, -marker_length/2, 0]
            ], dtype=np.float32)

            for i in range(len(ids)):
                # 3. Use solvePnP - This is a core OpenCV function and won't Segfault
                success, rvec, tvec = cv2.solvePnP(
                    obj_points, 
                    corners[i], 
                    camera_matrix, 
                    dist_coeffs, 
                    flags=cv2.SOLVEPNP_IPPE_SQUARE
                )

                if success:
                    x, y, z = tvec.flatten()
                    detections.append({
                        "id": int(ids[i][0]),
                        "position": (z, -x, -y),
                        "rvec": rvec,
                        "tvec": tvec
                    })

                    # Draw the axes so you can see it's working
                    cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs, rvec, tvec, 0.05)
        
        return detections, frame


def main():
    rclpy.init()
    aruco_detector_node = ArucoDetector()

    try:
        rclpy.spin(aruco_detector_node)
    except KeyboardInterrupt:
        pass
    finally:
        aruco_detector_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
