import numpy as np
import rclpy
import rclpy.node
from sensor_msgs.msg import PointCloud2


class CloudScale(rclpy.node.Node):
    def __init__(self):
        super().__init__("cloud_scale")
        self.declare_parameter("scale", 1e6)
        self.scale = self.get_parameter("scale").value
        self.sub = self.create_subscription(PointCloud2, "in", self.callback, 5)
        self.pub = self.create_publisher(PointCloud2, "out", 5)

    def callback(self, cloud:PointCloud2):
        nums = np.frombuffer(cloud.data, dtype=np.float32)
        nums = nums*self.scale
        cloud.data = nums.tobytes()
        self.pub.publish(cloud)

def main():
    rclpy.init()
    rclpy.spin(CloudScale())
