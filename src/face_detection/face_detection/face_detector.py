import os
import math
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from detection_interfaces.msg import BBox, BBoxArray


def find_cascade(name):
    """Find the Haar cascade file (pip OpenCV or apt opencv-data)."""
    candidates = []
    if hasattr(cv2, 'data'):
        candidates.append(os.path.join(cv2.data.haarcascades, name))
    candidates += [
        '/usr/share/opencv4/haarcascades/' + name,
        '/usr/share/opencv/haarcascades/' + name,
    ]
    for path in candidates:
        if os.path.isfile(path):
            return path
    raise FileNotFoundError(f'{name} not found. Run: sudo apt install opencv-data')


class FaceDetector(Node):
    def __init__(self):
        super().__init__('face_detector')

        # Detection tuning
        self.declare_parameter('scale_factor', 1.1)
        self.declare_parameter('min_neighbors', 5)
        self.declare_parameter('min_size', 40)
        # Bonus pose estimation (pinhole camera model)
        self.declare_parameter('face_width_m', 0.15)   # average real face width
        self.declare_parameter('hfov_deg', 60.0)       # webcam horizontal field of view

        self.cascade = cv2.CascadeClassifier(
            find_cascade('haarcascade_frontalface_default.xml'))
        self.bridge = CvBridge()

        self.sub = self.create_subscription(Image, '/image_raw', self.on_image, 10)
        self.img_pub = self.create_publisher(Image, '/image_with_detection', 10)
        self.det_pub = self.create_publisher(BBoxArray, '/raw_detection', 10)

        self.get_logger().info('Face detector ready, listening on /image_raw')

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        img_h, img_w = frame.shape[:2]

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.equalizeHist(gray)

        m = int(self.get_parameter('min_size').value)
        faces = self.cascade.detectMultiScale(
            gray,
            scaleFactor=float(self.get_parameter('scale_factor').value),
            minNeighbors=int(self.get_parameter('min_neighbors').value),
            minSize=(m, m))

        # Focal length in pixels from the horizontal field of view
        hfov = math.radians(float(self.get_parameter('hfov_deg').value))
        fx = (img_w / 2.0) / math.tan(hfov / 2.0)
        real_w = float(self.get_parameter('face_width_m').value)

        out = BBoxArray()
        out.header = msg.header

        for (x, y, w, h) in faces:
            x, y, w, h = int(x), int(y), int(w), int(h)

            box = BBox()
            box.x, box.y, box.w, box.h = float(x), float(y), float(w), float(h)

            # Bonus: estimate 3D position (camera optical frame: x right, y down, z forward)
            z = fx * real_w / w
            cx, cy = x + w / 2.0, y + h / 2.0
            box.pose.position.x = (cx - img_w / 2.0) * z / fx
            box.pose.position.y = (cy - img_h / 2.0) * z / fx
            box.pose.position.z = z
            box.pose.orientation.w = 1.0   # orientation not estimated
            out.boxes.append(box)

            # Draw on the image
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(frame, f'face {z:.2f} m', (x, max(y - 8, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        cv2.putText(frame, f'Faces: {len(out.boxes)}', (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        self.det_pub.publish(out)

        annotated = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        annotated.header = msg.header
        self.img_pub.publish(annotated)


def main(args=None):
    rclpy.init(args=args)
    node = FaceDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
