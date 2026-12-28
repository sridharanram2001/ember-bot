
import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class USBCameraNode(Node):

    def __init__(self):
        super().__init__('usb_camera_node')

        # Camera parameters
        self.declare_parameter('camera_id', 1)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 30.0)

        self.camera_id = self.get_parameter(
            'camera_id').value

        self.width = self.get_parameter(
            'width').value

        self.height = self.get_parameter(
            'height').value

        self.fps = self.get_parameter(
            'fps').value

        # Initialize USB camera
        self.cap = cv2.VideoCapture(
            self.camera_id,
            cv2.CAP_V4L2
        )

        if not self.cap.isOpened():
            self.get_logger().error(
                f'Unable to open camera: {self.camera_id}'
            )
            raise RuntimeError('Camera initialization failed')

        # Configure camera
        self.cap.set(
            cv2.CAP_PROP_FOURCC,
            cv2.VideoWriter_fourcc(*'MJPG')
        )

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # Read actual camera settings
        actual_width = int(
            self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        )

        actual_height = int(
            self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        )

        actual_fps = self.cap.get(cv2.CAP_PROP_FPS)

        fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))

        pixel_format = ''.join([
            chr((fourcc >> (8 * i)) & 0xFF)
            for i in range(4)
        ])

        self.get_logger().info(
            f'Camera initialized: {self.camera_id}'
        )

        self.get_logger().info(
            f'Resolution: {actual_width}x{actual_height}'
        )

        self.get_logger().info(
            f'Configured FPS: {self.fps}'
        )

        self.get_logger().info(
            f'Camera-reported FPS: {actual_fps}'
        )

        self.get_logger().info(
            f'Pixel format: {pixel_format}'
        )

        # ROS 2 QoS configuration
        # Reliable matches your current RViz subscription.
        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # Image publisher
        self.publisher = self.create_publisher(
            Image,
            '/camera/image_raw',
            camera_qos
        )

        self.bridge = CvBridge()

        # Camera publishing timer
        self.timer = self.create_timer(
            1.0 / self.fps,
            self.publish_frame
        )

        self.get_logger().info(
            'USB Camera Node started successfully'
        )

        self.get_logger().info(
            'Publishing images on /camera/image_raw'
        )

    def publish_frame(self):

        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().warning(
                'Failed to capture camera frame'
            )
            return

        # Convert OpenCV image to ROS Image
        msg = self.bridge.cv2_to_imgmsg(
            frame,
            encoding='bgr8'
        )

        # Timestamp
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.header.frame_id = 'camera_link'

        # Publish image
        self.publisher.publish(msg)

    def destroy_node(self):

        if self.cap is not None:
            self.cap.release()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = USBCameraNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as e:
        print(f'Camera node error: {e}')

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

