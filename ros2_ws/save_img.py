import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge

class ImageSaver(Node):
    def __init__(self):
        super().__init__('image_saver')
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image,
            '/perception/lane_debug',
            self.listener_callback,
            10
        )

    def listener_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        cv2.imwrite('/home/sbbkurtulus/.gemini/antigravity-ide/brain/b67e2ced-976a-4b64-a5ef-17c525cba0e6/lane_ai.jpg', cv_image)
        self.get_logger().info('Saved lane_ai.jpg!')
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    image_saver = ImageSaver()
    rclpy.spin(image_saver)

if __name__ == '__main__':
    main()
