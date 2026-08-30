import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np

class TestImagePublisher(Node):
    def __init__(self):
        super().__init__('test_publisher')
        self.pub = self.create_publisher(Image, '/camera/rgb', 10)
        self.timer = self.create_timer(1.0, self.publish_image)

    def publish_image(self):
        msg = Image()
        msg.height = 480
        msg.width = 640
        msg.encoding = 'bgr8'
        msg.step = 640 * 3
        # create a real numpy array — blue image
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        img[:] = (255, 0, 0)  # BGR blue
        msg.data = img.tobytes()
        self.pub.publish(msg)
        self.get_logger().info('Published test image')

def main():
    rclpy.init()
    node = TestImagePublisher()
    rclpy.spin(node)

if __name__ == '__main__':
    main()