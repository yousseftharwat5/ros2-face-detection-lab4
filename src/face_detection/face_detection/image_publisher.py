import cv2
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class ImagePublisher(Node):
    def __init__(self):
        super().__init__('image_publisher')

        # source: "0" = default webcam, or a path like /home/joe/face.mp4
        self.declare_parameter('source', '0',
                               ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('loop', True)

        src = str(self.get_parameter('source').value)
        fps = float(self.get_parameter('fps').value)
        self.loop = bool(self.get_parameter('loop').value)

        self.is_camera = src.isdigit()
        if self.is_camera:
            # V4L2 + MJPG + 640x480 = fast webcam capture on Ubuntu
            self.cap = cv2.VideoCapture(int(src), cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        else:
            self.cap = cv2.VideoCapture(src)

        if not self.cap.isOpened():
            raise RuntimeError(f'Could not open video source: {src}')

        self.pub = self.create_publisher(Image, '/image_raw', 10)
        self.bridge = CvBridge()
        self.timer = self.create_timer(1.0 / fps, self.publish_frame)
        self.get_logger().info(f'Publishing {src} on /image_raw at {fps} FPS')

    def publish_frame(self):
        ok, frame = self.cap.read()

        if not ok and self.loop and not self.is_camera:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()

        if not ok:
            self.get_logger().warn('No frame received', throttle_duration_sec=2.0)
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self.pub.publish(msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ImagePublisher()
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
