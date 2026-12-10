#!/usr/bin/env python3
import os
import json
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from ultralytics import YOLO


class VisionDetectorNode(Node):
    def __init__(self):
        super().__init__("vision_detector_node")

        pkg_share = get_package_share_directory("yahboomcar_gazebo")
        default_model = os.path.join(pkg_share, "models", "best.pt")

        self.declare_parameter("model_path", default_model)
        self.declare_parameter("conf_threshold", 0.5)
        self.declare_parameter("publish_annotated", True)

        model_path = self.get_parameter("model_path").get_parameter_value().string_value
        self.conf = self.get_parameter("conf_threshold").get_parameter_value().double_value
        self.pub_viz = self.get_parameter("publish_annotated").get_parameter_value().bool_value

        self.get_logger().info(f"Загрузка модели YOLO из: {model_path}")
        self.model = YOLO(model_path)

        self.sub = self.create_subscription(Image, "/image_raw", self.image_callback, 10)
        self.pub_image = self.create_publisher(Image, "/yolo/image_annotated", 10)
        self.pub_det = self.create_publisher(String, "/yolo/detections", 10)

        self.get_logger().info("Узел vision_detector_node запущен. Топики: /yolo/image_annotated, /yolo/detections")

    def image_callback(self, msg: Image):
        # Декодируем Image напрямую через NumPy без конфликтов cv_bridge
        channels = 3 if msg.encoding in ("bgr8", "rgb8") else 1
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, channels))
        if msg.encoding == "rgb8":
            frame = frame[:, :, ::-1]

        results = self.model(frame, conf=self.conf, verbose=False)[0]

        detections = []
        for box in results.boxes:
            cls_id = int(box.cls[0])
            label = self.model.names[cls_id]
            conf = float(box.conf[0])
            x1, y1, x2, y2 = [float(v) for v in box.xyxy[0]]
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            detections.append({
                "label": label,
                "conf": round(conf, 3),
                "bbox": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
                "center": [round(cx, 1), round(cy, 1)],
                "norm_x": round(cx / msg.width, 3)
            })

        det_msg = String()
        det_msg.data = json.dumps({"width": msg.width, "height": msg.height, "objects": detections})
        self.pub_det.publish(det_msg)

        if self.pub_viz:
            annotated = results.plot()
            out_msg = Image()
            out_msg.header = msg.header
            out_msg.height, out_msg.width = annotated.shape[:2]
            out_msg.encoding = "bgr8"
            out_msg.is_bigendian = False
            out_msg.step = annotated.shape[1] * 3
            out_msg.data = annotated.tobytes()
            self.pub_image.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = VisionDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
