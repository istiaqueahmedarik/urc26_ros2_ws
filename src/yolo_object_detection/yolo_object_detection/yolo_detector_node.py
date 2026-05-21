import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge
import cv2
import numpy as np
import torch

class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__('yolo_detector_node')
        
        self.declare_parameter('image_topic', '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('model_path', '/home/orin/ros2_ws/src/yolo_object_detection/best.pt')
        self.declare_parameter('threshold', 0.7)
        
        image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.threshold = self.get_parameter('threshold').get_parameter_value().double_value
        
        self.bridge = CvBridge()
        
        # Load YOLOv5 model using PyTorch Hub
        self.model = torch.hub.load('ultralytics/yolov5', 'custom', path=model_path, force_reload=False)
        
        self.subscription = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            10)
            
        self.mask_publisher_ = self.create_publisher(Image, '/masked_image', 10)
        self.object_publisher_ = self.create_publisher(Bool, '/object', 10)
        
        self.get_logger().info(f'YOLO Detector Node started using model: {model_path}')

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {e}")
            return
            
        results = self.model(cv_image)
        
        best_det = None
        best_conf = 0.0
        
        # YOLOv5 results format: results.xyxy[0] yields a tensor where rows are
        # [xmin, ymin, xmax, ymax, confidence, class]
        detections = results.xyxy[0].cpu().numpy()
        
        for det in detections:
            conf = det[4]
            if conf >= self.threshold and conf > best_conf:
                best_conf = conf
                best_det = det
        
        object_detected = Bool()
        masked_image_msg = msg # default to original image if nothing detected
        
        if best_det is not None:
            object_detected.data = True
            
            annotated_image = cv_image.copy()
            
            # Draw bounding box
            x1, y1, x2, y2 = map(int, best_det[:4])
            cls_id = int(best_det[5])
            label_name = results.names[cls_id] if results.names else str(cls_id)
            label = f"{label_name} {best_conf:.2f}"
            
            cv2.rectangle(annotated_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(annotated_image, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                
            try:
                masked_image_msg = self.bridge.cv2_to_imgmsg(annotated_image, "bgr8")
                masked_image_msg.header = msg.header
            except Exception as e:
                self.get_logger().error(f"Failed to convert mask image: {e}")
        else:
            object_detected.data = False
            
        self.object_publisher_.publish(object_detected)
        self.mask_publisher_.publish(masked_image_msg)

def main(args=None):
    rclpy.init(args=args)
    yolo_detector_node = YoloDetectorNode()
    try:
        rclpy.spin(yolo_detector_node)
    except KeyboardInterrupt:
        pass
    yolo_detector_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

