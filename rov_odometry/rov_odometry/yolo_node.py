#!/usr/bin/env python3
"""
yolo_node.py  –  Gate detection node

Subscribes to:
    /front_camera          (sensor_msgs/Image)

Publishes:
    /yolo/annotated_image  (sensor_msgs/Image)   – drawn boxes, for debugging
    /yolo/gate_detection   (std_msgs/Float32MultiArray)

    gate_detection layout  (6 floats, or empty if no gate seen):
        [0]  cx_norm      horizontal center of gate box,  0.0=left  1.0=right
        [1]  cy_norm      vertical center,                0.0=top   1.0=bottom
        [2]  w_norm       box width  / image width
        [3]  h_norm       box height / image height
        [4]  confidence   YOLO confidence score  
        [5]  class_id     YOLO class index
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
from ultralytics import YOLO
from ament_index_python.packages import get_package_share_directory
import os

GATE_CLASS_ID = 3   # 'Gate' from model.names

model_path = os.path.join(
    get_package_share_directory('rov_odometry'), 'models', 'best.pt'
)


class YoloNode(Node):

    def __init__(self):
        super().__init__('yolo_node')

        self.model  = YOLO(model_path)
        self.bridge = CvBridge()

        self.create_subscription(Image, '/front_camera', self.image_callback, 10)

        self.pub_image = self.create_publisher(Image,             '/yolo/annotated_image', 10)
        self.pub_det   = self.create_publisher(Float32MultiArray, '/yolo/gate_detection',  10)

        self.get_logger().info(
            f'YOLO node started — tracking class {GATE_CLASS_ID} (Gate) '
        )

    def image_callback(self, msg: Image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge failed: {e}')
            return

        img_h, img_w = cv_image.shape[:2]
        results      = self.model(cv_image, verbose=False)

     
        annotated = results[0].plot()
        self.pub_image.publish(
            self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        )

        det_msg = Float32MultiArray()
        boxes   = results[0].boxes

        # ── Filter to Gate detections only ───────────────────────────────────
        if boxes is None or len(boxes) == 0:
            self.pub_det.publish(det_msg)  
            return

        gate_indices = [
            i for i in range(len(boxes))
            if int(boxes.cls[i]) == GATE_CLASS_ID
        ]

        if len(gate_indices) == 0:
            self.pub_det.publish(det_msg)   # empty = no gate
            self.get_logger().debug('Objects detected but no Gate class found')
            return

        #Gate detections highest confidence
        best = max(gate_indices, key=lambda i: float(boxes.conf[i]))

	
        x1, y1, x2, y2 = boxes.xyxy[best].tolist()
        conf     = float(boxes.conf[best])
        class_id = float(int(boxes.cls[best]))

        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        w  = x2 - x1
        h  = y2 - y1

        cx_norm = cx / img_w
        cy_norm = cy / img_h
        w_norm  = w  / img_w
        h_norm  = h  / img_h

        det_msg.data = [cx_norm, cy_norm, w_norm, h_norm, conf, class_id]
        self.pub_det.publish(det_msg)

        self.get_logger().debug(
            f'Gate detected  cx={cx_norm:.3f}  w={w_norm:.3f}  conf={conf:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
